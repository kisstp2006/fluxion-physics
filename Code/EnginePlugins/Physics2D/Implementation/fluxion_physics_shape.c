/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Circles, capsules and convex polygons: their boxes, what they weigh, the
 * hull a polygon is built as, and the defaults a definition starts from. */
#include "fluxion_physics_internal.h"

uint32_t fx_physics_abi_version(void) { return FX_PHYSICS_ABI_VERSION; }

/* ---- Builders --------------------------------------------------------------- */

fx_physics_geometry fx_physics_circle_geometry(fx_physics_vec2 center, float radius) {
    geometry g;
    memset(&g, 0, sizeof g);
    g.type = FX_PHYSICS_CIRCLE;
    g.circle.center = center;
    g.circle.radius = radius;
    return g;
}

fx_physics_geometry fx_physics_capsule_geometry(fx_physics_vec2 center1, fx_physics_vec2 center2, float radius) {
    geometry g;
    memset(&g, 0, sizeof g);
    g.type = FX_PHYSICS_CAPSULE;
    g.capsule.center1 = center1;
    g.capsule.center2 = center2;
    g.capsule.radius = radius;
    return g;
}

fx_physics_geometry fx_physics_offset_box(float half_width, float half_height, fx_physics_vec2 center, float radians) {
    geometry g;
    memset(&g, 0, sizeof g);
    g.type = FX_PHYSICS_POLYGON;
    xform xf = xf_make(center, radians);
    polygon *p = &g.polygon;
    p->count = 4;
    p->vertices[0] = xf_apply(xf, v2(-half_width, -half_height));
    p->vertices[1] = xf_apply(xf, v2(half_width, -half_height));
    p->vertices[2] = xf_apply(xf, v2(half_width, half_height));
    p->vertices[3] = xf_apply(xf, v2(-half_width, half_height));
    p->normals[0] = rotate(xf.q, v2(0, -1));
    p->normals[1] = rotate(xf.q, v2(1, 0));
    p->normals[2] = rotate(xf.q, v2(0, 1));
    p->normals[3] = rotate(xf.q, v2(-1, 0));
    return g;
}

fx_physics_geometry fx_physics_box(float half_width, float half_height) {
    return fx_physics_offset_box(half_width, half_height, v2(0, 0), 0);
}

#define MAX_HULL_INPUT 64

static bool lex_less(vec2 a, vec2 b) { return a.x < b.x || (a.x == b.x && a.y < b.y); }

/* Andrew's monotone chain. */
fx_physics_status fx_physics_polygon_from_points(const fx_physics_vec2 *points, size_t count, fx_physics_geometry *out) {
    if (count > MAX_HULL_INPUT) return FX_PHYSICS_TOO_MANY_VERTICES;
    if (count < 3) return FX_PHYSICS_DEGENERATE;
    vec2 in[MAX_HULL_INPUT], hull[2 * MAX_HULL_INPUT];
    for (size_t i = 0; i < count; i++) {
        vec2 p = points[i];
        size_t j = i;
        for (; j > 0 && lex_less(p, in[j - 1]); j--) in[j] = in[j - 1];
        in[j] = p;
    }
    size_t n = 0;
    for (size_t i = 0; i < count; i++) {
        vec2 p = in[i];
        while (n >= 2 && cross(v2_sub(hull[n - 1], hull[n - 2]), v2_sub(p, hull[n - 2])) <= 0) n--;
        hull[n++] = p;
    }
    size_t lower_len = n + 1;
    for (size_t i = count - 1; i > 0; i--) {
        vec2 p = in[i - 1];
        while (n >= lower_len && cross(v2_sub(hull[n - 1], hull[n - 2]), v2_sub(p, hull[n - 2])) <= 0) n--;
        hull[n++] = p;
    }
    n--;
    if (n < 3) return FX_PHYSICS_DEGENERATE;
    if (n > FX_PHYSICS_MAX_POLYGON_VERTICES) return FX_PHYSICS_TOO_MANY_VERTICES;
    geometry g;
    memset(&g, 0, sizeof g);
    g.type = FX_PHYSICS_POLYGON;
    g.polygon.count = (uint32_t)n;
    for (size_t k = 0; k < n; k++) g.polygon.vertices[k] = hull[k];
    for (size_t k = 0; k < n; k++) {
        vec2 edge = v2_sub(g.polygon.vertices[ph_next(k, n)], g.polygon.vertices[k]);
        float len_sq = v2_len_sq(edge);
        if (len_sq < 1e-12f) return FX_PHYSICS_DEGENERATE;
        g.polygon.normals[k] = v2_scale(cross_vs(edge, 1), 1 / ph_sqrt(len_sq));
    }
    *out = g;
    return FX_PHYSICS_OK;
}

PH_FN polygon capsule_core(const capsule *c) {
    vec2 along = v2_sub(c->center2, c->center1);
    float len = v2_len(along);
    vec2 normal = len > PH_EPS ? cross_vs(v2_scale(along, 1 / len), 1) : v2(0, 1);
    polygon p;
    p.count = 2;
    p.vertices[0] = c->center1;
    p.vertices[1] = c->center2;
    p.normals[0] = normal;
    p.normals[1] = v2_neg(normal);
    return p;
}

PH_FN vec2 nearest_on_segment(vec2 p, vec2 a, vec2 b) {
    vec2 e = v2_sub(b, a);
    float len_sq = v2_len_sq(e);
    if (len_sq <= 0) return a;
    return v2_mul_add(a, e, ph_clamp(v2_dot(v2_sub(p, a), e) / len_sq, 0, 1));
}

/* ---- Boxes and mass ----------------------------------------------------------- */

fx_physics_aabb fx_physics_geometry_aabb(const fx_physics_geometry *g, fx_physics_transform xf) { return geometry_aabb(g, xf); }

PH_FN aabb geometry_aabb(const geometry *g, xform xf) {
    switch (g->type) {
    case FX_PHYSICS_CIRCLE: return aabb_center_box(xf_apply(xf, g->circle.center), v2_splat(g->circle.radius));
    case FX_PHYSICS_CAPSULE: {
        vec2 a = xf_apply(xf, g->capsule.center1), b = xf_apply(xf, g->capsule.center2);
        float r = g->capsule.radius;
        aabb box = { { fx_math_minf(a.x, b.x) - r, fx_math_minf(a.y, b.y) - r }, { fx_math_maxf(a.x, b.x) + r, fx_math_maxf(a.y, b.y) + r } };
        return box;
    }
    default: {
        /* One number at a time, as aabb_join. */
        const polygon *p = &g->polygon;
        vec2 first = xf_apply(xf, p->vertices[0]);
        float lo_x = first.x, lo_y = first.y, hi_x = first.x, hi_y = first.y;
        for (uint32_t i = 1; i < p->count; i++) {
            vec2 w = xf_apply(xf, p->vertices[i]);
            lo_x = fx_math_minf(lo_x, w.x), lo_y = fx_math_minf(lo_y, w.y);
            hi_x = fx_math_maxf(hi_x, w.x), hi_y = fx_math_maxf(hi_y, w.y);
        }
        aabb box = { { lo_x, lo_y }, { hi_x, hi_y } };
        return box;
    }
    }
}

static mass_data polygon_mass(const polygon *p, float density) {
    uint32_t n = p->count;
    vec2 s = v2(0, 0);
    for (uint32_t i = 0; i < n; i++) s = v2_add(s, p->vertices[i]);
    s = v2_scale(s, 1 / (float)n);
    float area = 0, inertia = 0;
    vec2 center = v2(0, 0);
    const float third = 1.0f / 3.0f;
    for (uint32_t i = 0; i < n; i++) {
        vec2 e1 = v2_sub(p->vertices[i], s);
        vec2 e2 = v2_sub(p->vertices[ph_next(i, n)], s);
        float d = cross(e1, e2);
        float tri_area = 0.5f * d;
        area += tri_area;
        center = v2_add(center, v2_scale(v2_add(e1, e2), tri_area * third));
        float intx2 = e1.x * e1.x + e2.x * e1.x + e2.x * e2.x;
        float inty2 = e1.y * e1.y + e2.y * e1.y + e2.y * e2.y;
        inertia += (0.25f * third * d) * (intx2 + inty2);
    }
    float mass = density * area;
    center = v2_scale(center, 1 / area);
    vec2 centroid = v2_add(center, s);
    mass_data md = { mass, centroid, density * inertia + mass * (v2_len_sq(centroid) - v2_len_sq(center)) };
    return md;
}

fx_physics_mass_data fx_physics_geometry_mass(const fx_physics_geometry *g, float density) {
    switch (g->type) {
    case FX_PHYSICS_CIRCLE: {
        float r2 = g->circle.radius * g->circle.radius;
        float mass = density * PH_PI * r2;
        mass_data md = { mass, g->circle.center, mass * (0.5f * r2 + v2_len_sq(g->circle.center)) };
        return md;
    }
    case FX_PHYSICS_CAPSULE: {
        const capsule *c = &g->capsule;
        float rr = c->radius * c->radius;
        float length = v2_len(v2_sub(c->center2, c->center1));
        float circle_mass = density * PH_PI * rr;
        float box_mass = density * 2 * c->radius * length;
        float mass = circle_mass + box_mass;
        vec2 center = v2_lerp(c->center1, c->center2, 0.5f);
        float lc = 4 * c->radius / 9.42477798461914062500f; /* 3 pi as an f32 */
        float h = 0.5f * length;
        float circle_inertia = circle_mass * (0.5f * rr + h * h + 2 * h * lc);
        float box_inertia = box_mass * (4 * rr + length * length) / 12;
        mass_data md = { mass, center, circle_inertia + box_inertia + mass * v2_len_sq(center) };
        return md;
    }
    default: return polygon_mass(&g->polygon, density);
    }
}

PH_FN vec2 geometry_centroid(const geometry *g) {
    switch (g->type) {
    case FX_PHYSICS_CIRCLE: return g->circle.center;
    case FX_PHYSICS_CAPSULE: return v2_lerp(g->capsule.center1, g->capsule.center2, 0.5f);
    default: return polygon_mass(&g->polygon, 1).center;
    }
}

PH_FN bool geometry_contains_local(const geometry *g, vec2 p) {
    switch (g->type) {
    case FX_PHYSICS_CIRCLE: return v2_dist_sq(p, g->circle.center) <= g->circle.radius * g->circle.radius;
    case FX_PHYSICS_CAPSULE: {
        const capsule *c = &g->capsule;
        return v2_dist_sq(nearest_on_segment(p, c->center1, c->center2), p) <= c->radius * c->radius;
    }
    default:
        for (uint32_t i = 0; i < g->polygon.count; i++)
            if (v2_dot(g->polygon.normals[i], v2_sub(p, g->polygon.vertices[i])) > 0) return false;
        return true;
    }
}

PH_FN float geometry_reach(const geometry *g, vec2 from) {
    switch (g->type) {
    case FX_PHYSICS_CIRCLE: return v2_dist(g->circle.center, from) + g->circle.radius;
    case FX_PHYSICS_CAPSULE:
        return ph_max(v2_dist(g->capsule.center1, from), v2_dist(g->capsule.center2, from)) + g->capsule.radius;
    default: {
        float far = 0;
        for (uint32_t i = 0; i < g->polygon.count; i++) far = ph_max(far, v2_dist(g->polygon.vertices[i], from));
        return far;
    }
    }
}

PH_FN float geometry_min_extent(const geometry *g) {
    switch (g->type) {
    case FX_PHYSICS_CIRCLE: return g->circle.radius;
    case FX_PHYSICS_CAPSULE: return g->capsule.radius;
    default: {
        vec2 middle = polygon_mass(&g->polygon, 1).center;
        float least = PH_HUGE;
        for (uint32_t i = 0; i < g->polygon.count; i++)
            least = ph_min(least, v2_dot(g->polygon.normals[i], v2_sub(g->polygon.vertices[i], middle)));
        return least;
    }
    }
}

PH_FN float geometry_round(const geometry *g) {
    switch (g->type) {
    case FX_PHYSICS_CIRCLE: return g->circle.radius;
    case FX_PHYSICS_CAPSULE: return g->capsule.radius;
    default: return 0;
    }
}

PH_FN float mix_of(uint32_t mix, float a, float b) {
    switch (mix) {
    case FX_PHYSICS_MIX_MINIMUM: return ph_min(a, b);
    case FX_PHYSICS_MIX_MAXIMUM: return ph_max(a, b);
    case FX_PHYSICS_MIX_SUM_CLAMPED: return ph_clamp(a + b, 0, 1);
    default: return ph_sqrt(a * b);
    }
}

/* ---- Filters and defaults ------------------------------------------------------ */

bool fx_physics_filter_should_collide(fx_physics_filter a, fx_physics_filter b) { return filter_collides(a, b); }
bool fx_physics_filter_should_sense(fx_physics_filter a, fx_physics_filter b) { return filter_senses(a, b); }

void fx_physics_shape_def_init(fx_physics_shape_def *def, fx_physics_geometry geometry) {
    memset(def, 0, sizeof *def);
    def->geometry = geometry;
    def->material.friction = 0.6f;
    def->material.density = 1;
    def->filter.category = 1;
    def->filter.mask = 0xFFFFFFFFu;
    def->one_way_direction = v2(0, 1);
}

void fx_physics_settings_init(fx_physics_settings *s) {
    memset(s, 0, sizeof *s);
    s->enable_sleep = true;
    s->enable_continuous = true;
    s->units_per_metre = 1;
    s->substeps = 4;
    s->linear_slop = 0.005f;
    s->restitution_threshold = 1;
    s->max_push_speed = 3;
    s->contact_hertz = 30;
    s->contact_damping_ratio = 10;
    s->joint_hertz = 60;
    s->joint_damping_ratio = 2;
    s->max_speed = 400;
    s->sleep_threshold = 0.05f;
    s->time_to_sleep = 0.5f;
    s->hit_event_threshold = 1;
    s->filter_rule = FX_PHYSICS_FILTER_BOTH;
    s->friction_mix = FX_PHYSICS_MIX_GEOMETRIC_MEAN;
    s->restitution_mix = FX_PHYSICS_MIX_MAXIMUM;
}

void fx_physics_body_def_init(fx_physics_body_def *def) {
    memset(def, 0, sizeof *def);
    def->type = FX_PHYSICS_DYNAMIC;
    def->gravity_scale = 1;
    def->allow_sleep = true;
}

void fx_physics_query_options_init(fx_physics_query_options *o) {
    memset(o, 0, sizeof *o);
    o->filter.category = 1;
    o->filter.mask = 0xFFFFFFFFu;
}
