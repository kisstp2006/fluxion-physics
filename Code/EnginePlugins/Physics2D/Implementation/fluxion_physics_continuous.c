/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Where a fast body first touched something, and whether it matters.
 *
 * Conservative advancement: step along the path by the gap over the fastest
 * the gap can close, until the gap is the target. A capsule is its core
 * segment less its radius. */
#include "fluxion_physics_internal.h"

PH_FN xform sweep_at(const sweep *s, float t) {
    xform o;
    o.q = rot_make(s->a0 + t * (s->a1 - s->a0));
    vec2 c = v2_lerp(s->c0, s->c1, t);
    o.p = v2_sub(c, rotate(o.q, s->local_center));
    return o;
}

static vec2 nearest_on_loop(const vec2 *corners, uint32_t count, vec2 p) {
    vec2 best = corners[0];
    float best_sq = PH_HUGE;
    for (uint32_t i = 0; i < count; i++) {
        vec2 q = nearest_on_segment(p, corners[i], corners[ph_next(i, count)]);
        float d_sq = v2_dist_sq(q, p);
        if (d_sq < best_sq) {
            best_sq = d_sq;
            best = q;
        }
    }
    return best;
}

static separation circles_gap(const circle *a, xform xa, const circle *b, xform xb) {
    vec2 d = v2_sub(xf_apply(xb, b->center), xf_apply(xa, a->center));
    float len = v2_len(d);
    separation s = { len - a->radius - b->radius, len > PH_EPS ? v2_scale(d, 1 / len) : v2(0, 1) };
    return s;
}

static separation polygon_circle_gap(const polygon *poly, xform xa, const circle *ci, xform xb) {
    vec2 c = xf_unapply(xa, xf_apply(xb, ci->center));
    float outside = -PH_HUGE;
    uint32_t face = 0;
    for (uint32_t i = 0; i < poly->count; i++) {
        float s = v2_dot(poly->normals[i], v2_sub(c, poly->vertices[i]));
        if (s > outside) {
            outside = s;
            face = i;
        }
    }
    separation out;
    if (outside <= 0) {
        out.distance = outside - ci->radius;
        out.normal = rotate(xa.q, poly->normals[face]);
        return out;
    }
    vec2 d = v2_sub(c, nearest_on_loop(poly->vertices, poly->count, c));
    float len = v2_len(d);
    out.distance = len - ci->radius;
    out.normal = rotate(xa.q, v2_scale(d, 1 / len));
    return out;
}

static separation polygons_gap(const polygon *a, xform xa, const polygon *b, xform xb) {
    xform xf = xf_inv_mul(xa, xb);
    vec2 vb[FX_PHYSICS_MAX_POLYGON_VERTICES], nb[FX_PHYSICS_MAX_POLYGON_VERTICES];
    for (uint32_t j = 0; j < b->count; j++) {
        vb[j] = xf_apply(xf, b->vertices[j]);
        nb[j] = rotate(xf.q, b->normals[j]);
    }
    float best = -PH_HUGE;
    vec2 axis = v2(0, 1);
    for (uint32_t i = 0; i < a->count; i++) {
        float s = PH_HUGE;
        for (uint32_t j = 0; j < b->count; j++) s = ph_min(s, v2_dot(a->normals[i], v2_sub(vb[j], a->vertices[i])));
        if (s > best) {
            best = s;
            axis = a->normals[i];
        }
    }
    for (uint32_t j = 0; j < b->count; j++) {
        float s = PH_HUGE;
        for (uint32_t i = 0; i < a->count; i++) s = ph_min(s, v2_dot(nb[j], v2_sub(a->vertices[i], vb[j])));
        if (s > best) {
            best = s;
            axis = v2_neg(nb[j]);
        }
    }
    separation out;
    if (best <= 0) {
        out.distance = best;
        out.normal = rotate(xa.q, axis);
        return out;
    }
    float nearest_sq = PH_HUGE;
    vec2 from = v2(0, 0), to = v2(0, 0);
    for (uint32_t j = 0; j < b->count; j++) {
        vec2 q = nearest_on_loop(a->vertices, a->count, vb[j]);
        float d_sq = v2_dist_sq(q, vb[j]);
        if (d_sq < nearest_sq) {
            nearest_sq = d_sq;
            from = q;
            to = vb[j];
        }
    }
    for (uint32_t i = 0; i < a->count; i++) {
        vec2 q = nearest_on_loop(vb, b->count, a->vertices[i]);
        float d_sq = v2_dist_sq(q, a->vertices[i]);
        if (d_sq < nearest_sq) {
            nearest_sq = d_sq;
            from = a->vertices[i];
            to = q;
        }
    }
    float len = ph_sqrt(nearest_sq);
    out.distance = len;
    out.normal = rotate(xa.q, v2_scale(v2_sub(to, from), 1 / len));
    return out;
}

PH_FN separation separation_of(const geometry *a, xform xa, const geometry *b, xform xb) {
    if (a->type == FX_PHYSICS_CAPSULE) {
        geometry inner;
        inner.type = FX_PHYSICS_POLYGON;
        inner.polygon = capsule_core(&a->capsule);
        separation s = separation_of(&inner, xa, b, xb);
        s.distance -= a->capsule.radius;
        return s;
    }
    if (b->type == FX_PHYSICS_CAPSULE) {
        geometry inner;
        inner.type = FX_PHYSICS_POLYGON;
        inner.polygon = capsule_core(&b->capsule);
        separation s = separation_of(a, xa, &inner, xb);
        s.distance -= b->capsule.radius;
        return s;
    }
    if (a->type == FX_PHYSICS_CIRCLE) {
        if (b->type == FX_PHYSICS_CIRCLE) return circles_gap(&a->circle, xa, &b->circle, xb);
        separation s = polygon_circle_gap(&b->polygon, xb, &a->circle, xa);
        s.normal = v2_neg(s.normal);
        return s;
    }
    if (b->type == FX_PHYSICS_CIRCLE) return polygon_circle_gap(&a->polygon, xa, &b->circle, xb);
    return polygons_gap(&a->polygon, xa, &b->polygon, xb);
}

float fx_physics_separation(const fx_physics_geometry *a, fx_physics_transform xa, const fx_physics_geometry *b,
                            fx_physics_transform xb, fx_physics_vec2 *normal) {
    separation s = separation_of(a, xa, b, xb);
    if (normal) *normal = s.normal;
    return s.distance;
}

#define MAX_ITERATIONS 20

PH_FN impact time_of_impact(const geometry *a, const sweep *path, const geometry *b, xform xb, float t_max, float target,
                      float tolerance) {
    vec2 travel = v2_sub(path->c1, path->c0);
    float turn = ph_abs(path->a1 - path->a0) * geometry_reach(a, path->local_center);
    float t = 0;
    impact out = { IMPACT_MISS, 0 };
    for (int i = 0; i < MAX_ITERATIONS; i++) {
        separation s = separation_of(a, sweep_at(path, t), b, xb);
        if (s.distance < target + tolerance) {
            out.kind = i == 0 ? IMPACT_TOUCHING : IMPACT_HIT;
            out.t = t;
            return out;
        }
        float closing = v2_dot(travel, s.normal) + turn;
        if (closing <= 0) return out;
        t += (s.distance - target) / closing;
        if (t >= t_max) return out;
    }
    out.kind = IMPACT_HIT;
    out.t = t;
    return out;
}

static float gap_at(const geometry *a, const sweep *path, const geometry *b, xform xb, float t) {
    return separation_of(a, sweep_at(path, t), b, xb).distance;
}

/* Whether, somewhere between `from` and the end of the path, the shape goes
 * deeper than `depth` into the other: a golden-section search for the
 * deepest point. */
PH_FN bool sinks_past(const geometry *a, const sweep *path, const geometry *b, xform xb, float from, float depth) {
    float floor_ = -depth;
    if (gap_at(a, path, b, xb, 1) < floor_) return true;
    const float keep = 0.618034f;
    float lo = from, hi = 1;
    float m1 = hi - keep * (hi - lo), m2 = lo + keep * (hi - lo);
    float g1 = gap_at(a, path, b, xb, m1), g2 = gap_at(a, path, b, xb, m2);
    for (int i = 0; i < 16; i++) {
        if (ph_min(g1, g2) < floor_) return true;
        if (g1 < g2) {
            hi = m2;
            m2 = m1;
            g2 = g1;
            m1 = hi - keep * (hi - lo);
            g1 = gap_at(a, path, b, xb, m1);
        } else {
            lo = m1;
            m1 = m2;
            g1 = g2;
            m2 = lo + keep * (hi - lo);
            g2 = gap_at(a, path, b, xb, m2);
        }
    }
    return ph_min(g1, g2) < floor_;
}

PH_FN geometry geometry_core(const geometry *g) {
    return fx_physics_circle_geometry(geometry_centroid(g), 0.25f * geometry_min_extent(g));
}
