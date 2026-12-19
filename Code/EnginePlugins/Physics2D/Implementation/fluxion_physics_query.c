/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Questions between steps: the first thing along a ray, what is under a
 * point, where a shape carried along a line stops, what a shape overlaps,
 * and what is in a box. The level answers from its tree; the moving shapes
 * are asked one by one, after a circle round each body has turned most of
 * them away; their bodies are listed in the shapes' order, so that the
 * circles are read in a line. */
#include "fluxion_physics_internal.h"

static fx_physics_query_options defaults(const fx_physics_query_options *options) {
    fx_physics_query_options o;
    if (options) return *options;
    fx_physics_query_options_init(&o);
    return o;
}

/* The bodies of the moving shapes in their order, listed again if a step or a
 * shape has changed it since; NULL, out of memory, and each is looked up. */
static const uint32_t *sweep_bodies(fx_physics_world *w) {
    if (!w->sweep_bodies_stale) return w->sweep_bodies;
    if (!PH_RESERVE(w->sweep_bodies, w->sweep_bodies_capacity, w->sweep_order.count)) return NULL;
    for (uint32_t i = 0; i < w->sweep_order.count; i++) w->sweep_bodies[i] = shape_at(w, w->sweep_order.items[i])->body_index;
    w->sweep_bodies_stale = false;
    return w->sweep_bodies;
}

/* The body of the i-th moving shape. */
static inline const fx_physics_body_data *mover(fx_physics_world *w, const uint32_t *bodies, uint32_t i) {
    return body_at(w, bodies ? bodies[i] : shape_at(w, w->sweep_order.items[i])->body_index);
}

/* ---- Rays ---------------------------------------------------------------------- */

typedef struct local_hit { float fraction; vec2 normal; bool found; } local_hit;

static local_hit ray_against(const geometry *g, xform xf, vec2 origin, vec2 translation, float max_fraction) {
    local_hit miss = { 0, { 0, 0 }, false };
    vec2 p1 = xf_unapply(xf, origin);
    vec2 d = inv_rotate(xf.q, translation);
    switch (g->type) {
    case FX_PHYSICS_CIRCLE: {
        vec2 s = v2_sub(p1, g->circle.center);
        float b = v2_len_sq(s) - g->circle.radius * g->circle.radius;
        float rr = v2_len_sq(d), cc = v2_dot(s, d);
        float sigma = cc * cc - rr * b;
        if (sigma < 0 || rr < PH_EPS) return miss;
        float a = -(cc + ph_sqrt(sigma));
        if (a < 0 || a > max_fraction * rr) return miss;
        float fraction = a / rr;
        local_hit hit = { fraction, rotate(xf.q, v2_norm(v2_mul_add(s, d, fraction))), true };
        return hit;
    }
    case FX_PHYSICS_POLYGON: {
        const polygon *poly = &g->polygon;
        float lower = 0, upper = max_fraction;
        int index = -1;
        for (uint32_t i = 0; i < poly->count; i++) {
            float numerator = v2_dot(poly->normals[i], v2_sub(poly->vertices[i], p1));
            float denominator = v2_dot(poly->normals[i], d);
            if (denominator == 0) {
                if (numerator < 0) return miss;
            } else if (denominator < 0 && numerator < lower * denominator) {
                lower = numerator / denominator;
                index = (int)i;
            } else if (denominator > 0 && numerator < upper * denominator) {
                upper = numerator / denominator;
            }
            if (upper < lower) return miss;
        }
        if (index < 0) return miss;
        local_hit hit = { lower, rotate(xf.q, poly->normals[index]), true };
        return hit;
    }
    default: {
        /* A capsule: the box along its sides and a circle at each end. */
        const capsule *c = &g->capsule;
        polygon core = capsule_core(c);
        vec2 side = v2_scale(core.normals[0], c->radius);
        vec2 corners[4] = { v2_add(c->center1, side), v2_add(c->center2, side), v2_sub(c->center2, side),
                            v2_sub(c->center1, side) };
        geometry parts[3];
        int part_count = 0;
        if (fx_physics_polygon_from_points(corners, 4, &parts[0]) == FX_PHYSICS_OK) part_count = 1;
        parts[part_count++] = fx_physics_circle_geometry(c->center1, c->radius);
        parts[part_count++] = fx_physics_circle_geometry(c->center2, c->radius);
        local_hit best = miss;
        for (int i = 0; i < part_count; i++) {
            local_hit hit = ray_against(&parts[i], xf, origin, translation, best.found ? best.fraction : max_fraction);
            if (hit.found) best = hit;
        }
        return best;
    }
    }
}

typedef struct ray_cast {
    fx_physics_world *w;
    vec2 origin, translation;
    fx_physics_query_options options;
    float fraction;
    bool found;
    fx_physics_hit best;
} ray_cast;

static float ray_consider(void *context, uint32_t index, float max_fraction) {
    ray_cast *r = context;
    const shape_entry *e = shape_at(r->w, index);
    if (e->def.sensor && !r->options.sensors) return -1;
    if (r->options.ignore && r->options.ignore == e->body) return -1;
    if (!filter_collides(r->options.filter, e->def.filter)) return -1;
    xform xf = body_at(r->w, e->body_index)->transform;
    local_hit hit = ray_against(&e->def.geometry, xf, r->origin, r->translation, max_fraction);
    if (!hit.found) return -1;
    r->fraction = hit.fraction;
    r->found = true;
    r->best.shape = ph_handle_of(&r->w->shape_table, index);
    r->best.body = e->body;
    r->best.point = v2_mul_add(r->origin, r->translation, hit.fraction);
    r->best.normal = hit.normal;
    r->best.fraction = hit.fraction;
    return hit.fraction;
}

static bool ray_nears(const fx_physics_body_data *b, vec2 origin, vec2 translation, float max_fraction) {
    vec2 m = v2_sub(origin, b->center);
    float dd = v2_len_sq(translation);
    float t = dd > 0 ? ph_clamp(-v2_dot(m, translation) / dd, 0, max_fraction) : 0;
    return v2_len_sq(v2_mul_add(m, translation, t)) <= b->extent * b->extent;
}

bool fx_physics_cast_ray(fx_physics_world *w, fx_physics_vec2 origin, fx_physics_vec2 translation,
                         const fx_physics_query_options *options, fx_physics_hit *out) {
    ray_cast r;
    memset(&r, 0, sizeof r);
    r.w = w;
    r.origin = origin;
    r.translation = translation;
    r.options = defaults(options);
    r.fraction = 1;
    const uint32_t *bodies = sweep_bodies(w);
    for (uint32_t i = 0; i < w->sweep_order.count; i++) {
        uint32_t index = w->sweep_order.items[i];
        if (!ray_nears(mover(w, bodies, i), origin, translation, r.fraction)) continue;
        ray_consider(&r, index, r.fraction);
    }
    tree_ray_cast(&w->level, origin, translation, r.fraction, ray_consider, &r);
    if (r.found && out) *out = r.best;
    return r.found;
}

/* ---- A point ---------------------------------------------------------------------- */

typedef struct point_probe { fx_physics_world *w; vec2 point; fx_physics_shape found; } point_probe;

static bool contains_point(fx_physics_world *w, uint32_t index, vec2 point) {
    const shape_entry *e = shape_at(w, index);
    return geometry_contains_local(&e->def.geometry, xf_unapply(body_at(w, e->body_index)->transform, point));
}

static bool point_visit(void *context, uint32_t index) {
    point_probe *p = context;
    if (!contains_point(p->w, index, p->point)) return true;
    p->found = ph_handle_of(&p->w->shape_table, index);
    return false;
}

fx_physics_shape fx_physics_overlap_point(fx_physics_world *w, fx_physics_vec2 point) {
    const uint32_t *bodies = sweep_bodies(w);
    for (uint32_t i = 0; i < w->sweep_order.count; i++) {
        uint32_t index = w->sweep_order.items[i];
        const fx_physics_body_data *b = mover(w, bodies, i);
        if (v2_dist_sq(point, b->center) > b->extent * b->extent) continue;
        if (contains_point(w, index, point)) return ph_handle_of(&w->shape_table, index);
    }
    point_probe p = { w, point, 0 };
    aabb box = { point, point };
    tree_query(&w->level, box, point_visit, &p);
    return p.found;
}

/* ---- A shape carried along a line -------------------------------------------------- */

static bool filters_push(const fx_physics_world *w, fx_physics_filter a, fx_physics_filter b) {
    return w->settings.filter_rule == FX_PHYSICS_FILTER_EITHER ? filter_senses(a, b)
                                                               : filter_collides(a, b);
}

typedef struct shape_cast {
    fx_physics_world *w;
    const geometry *geometry;
    xform xf;
    vec2 translation;
    fx_physics_query_options options;
    float tolerance;
    bool found;
    fx_physics_hit best;
} shape_cast;

static void cast_keep(shape_cast *c, uint32_t index, fx_physics_body body, float fraction, xform at, const geometry *other,
                      xform xo, vec2 normal) {
    if (c->found && c->best.fraction <= fraction) return;
    static const seams no_seams;
    manifold m = manifold_of(c->geometry, at, other, xo, c->options.margin + 4 * c->tolerance, no_seams);
    c->found = true;
    c->best.shape = ph_handle_of(&c->w->shape_table, index);
    c->best.body = body;
    c->best.point = m.count > 0 ? m.points[0].point : at.p;
    c->best.normal = normal;
    c->best.fraction = fraction;
}

static bool cast_consider(void *context, uint32_t index) {
    shape_cast *c = context;
    fx_physics_world *w = c->w;
    const shape_entry *e = shape_at(w, index);
    if (e->def.sensor || !filters_push(w, c->options.filter, e->def.filter)) return true;
    if (c->options.ignore && c->options.ignore == e->body) return true;
    xform xo = body_at(w, e->body_index)->transform;
    const geometry *other = &e->def.geometry;
    float margin = c->options.margin;
    separation start = separation_of(c->geometry, c->xf, other, xo);
    if (e->def.one_way) {
        if (v2_dot(c->translation, rotate(xo.q, e->def.one_way_direction)) <= 0 || start.distance < -c->tolerance)
            return true;
    }
    float limit = c->found ? c->best.fraction : 1;
    if (start.distance <= margin + c->tolerance) {
        float into = v2_dot(c->translation, start.normal);
        if (into <= 1e-4f * v2_len(c->translation)) return true;
        cast_keep(c, index, e->body, 0, c->xf, other, xo, v2_neg(start.normal));
        return true;
    }
    float angle = fx_physics_rot_angle(c->xf.q);
    sweep path = { v2(0, 0), c->xf.p, angle, v2_add(c->xf.p, c->translation), angle };
    impact hit = time_of_impact(c->geometry, &path, other, xo, limit, margin, c->tolerance);
    if (hit.kind == IMPACT_HIT) {
        xform at = sweep_at(&path, hit.t);
        separation there = separation_of(c->geometry, at, other, xo);
        cast_keep(c, index, e->body, hit.t, at, other, xo, v2_neg(there.normal));
    }
    return true;
}

bool fx_physics_cast_shape(fx_physics_world *w, const fx_physics_geometry *g, fx_physics_transform xf,
                           fx_physics_vec2 translation, const fx_physics_query_options *options, fx_physics_hit *out) {
    shape_cast c;
    memset(&c, 0, sizeof c);
    c.w = w;
    c.geometry = g;
    c.xf = xf;
    c.translation = translation;
    c.options = defaults(options);
    c.tolerance = 0.25f * w->settings.linear_slop * w->settings.units_per_metre;
    aabb at_start = geometry_aabb(g, xf);
    aabb at_end = { v2_add(at_start.min, translation), v2_add(at_start.max, translation) };
    aabb swept = aabb_grow(aabb_join(at_start, at_end), c.options.margin + c.tolerance);
    const uint32_t *bodies = sweep_bodies(w);
    for (uint32_t i = 0; i < w->sweep_order.count; i++) {
        uint32_t index = w->sweep_order.items[i];
        if (!box_nears(mover(w, bodies, i), swept)) continue;
        cast_consider(&c, index);
    }
    tree_query(&w->level, swept, cast_consider, &c);
    if (c.found && out) *out = c.best;
    return c.found;
}

/* ---- What a shape overlaps ------------------------------------------------------------ */

typedef struct overlap_probe {
    fx_physics_world *w;
    const geometry *geometry;
    xform xf;
    fx_physics_query_options options;
    fx_physics_overlap *found;
    size_t capacity, count;
} overlap_probe;

static bool overlap_consider(void *context, uint32_t index) {
    overlap_probe *p = context;
    if (p->count == p->capacity) return false;
    fx_physics_world *w = p->w;
    const shape_entry *e = shape_at(w, index);
    if (e->def.sensor || !filters_push(w, p->options.filter, e->def.filter)) return true;
    if (p->options.ignore && p->options.ignore == e->body) return true;
    if (e->def.one_way) return true;
    separation s = separation_of(p->geometry, p->xf, &e->def.geometry, body_at(w, e->body_index)->transform);
    if (s.distance >= p->options.margin) return true;
    fx_physics_overlap o = { ph_handle_of(&w->shape_table, index), e->body, v2_neg(s.normal), p->options.margin - s.distance };
    p->found[p->count++] = o;
    return true;
}

size_t fx_physics_overlap_shape(fx_physics_world *w, const fx_physics_geometry *g, fx_physics_transform xf,
                                const fx_physics_query_options *options, fx_physics_overlap *out, size_t capacity) {
    overlap_probe p = { w, g, xf, defaults(options), out, capacity, 0 };
    aabb box = aabb_grow(geometry_aabb(g, xf), p.options.margin);
    const uint32_t *bodies = sweep_bodies(w);
    for (uint32_t i = 0; i < w->sweep_order.count; i++) {
        uint32_t index = w->sweep_order.items[i];
        if (!box_nears(mover(w, bodies, i), box)) continue;
        if (!overlap_consider(&p, index)) break;
    }
    if (p.count < capacity) tree_query(&w->level, box, overlap_consider, &p);
    return p.count;
}

/* ---- What is in a box ------------------------------------------------------------------- */

typedef struct box_probe { fx_physics_world *w; fx_physics_shape_visit_fn visit; void *context; } box_probe;

static bool box_visit(void *context, uint32_t index) {
    box_probe *p = context;
    return p->visit(p->context, ph_handle_of(&p->w->shape_table, index));
}

void fx_physics_overlap_aabb(fx_physics_world *w, fx_physics_aabb box, fx_physics_shape_visit_fn visit, void *context) {
    const uint32_t *bodies = sweep_bodies(w);
    for (uint32_t i = 0; i < w->sweep_order.count; i++) {
        uint32_t index = w->sweep_order.items[i];
        const fx_physics_body_data *b = mover(w, bodies, i);
        if (!box_nears(b, box)) continue;
        if (!aabb_overlaps(geometry_aabb(&shape_at(w, index)->def.geometry, b->transform), box)) continue;
        if (!visit(context, ph_handle_of(&w->shape_table, index))) return;
    }
    box_probe p = { w, visit, context };
    tree_query(&w->level, box, box_visit, &p);
}
