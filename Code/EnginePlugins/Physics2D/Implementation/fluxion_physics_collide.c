/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Where two shapes touch, and how deep: a manifold of one or two points.
 *
 * Polygons pair as Box2D v3 pairs them - the face that separates them most,
 * the other's most opposed edge clipped against it - and a capsule pairs as
 * its core segment with the radius added. The level's seams: an edge another
 * tile covers (`hidden`) is not a face to be pushed out of while a shape is
 * shallower than `depth` past it. */
#include "fluxion_physics_internal.h"

static const manifold none_manifold;

static inline bool is_hidden(hidden_edges h, uint32_t edge) { return (h & (1u << edge)) != 0; }

static manifold one_point(vec2 normal, vec2 point, float separation, uint16_t id) {
    manifold m = none_manifold;
    m.normal = normal;
    m.count = 1;
    m.points[0].point = point;
    m.points[0].separation = separation;
    m.points[0].id = id;
    return m;
}

static manifold circles(const circle *a, xform xa, const circle *b, xform xb, float margin) {
    vec2 pa = xf_apply(xa, a->center), pb = xf_apply(xb, b->center);
    vec2 d = v2_sub(pb, pa);
    float dist_sq = v2_len_sq(d);
    float r = a->radius + b->radius;
    if (dist_sq > (r + margin) * (r + margin)) return none_manifold;
    float dist = ph_sqrt(dist_sq);
    vec2 normal = dist > PH_EPS ? v2_scale(d, 1 / dist) : v2(0, 1);
    vec2 surface_a = v2_mul_add(pa, normal, a->radius);
    vec2 surface_b = v2_mul_add(pb, normal, -b->radius);
    return one_point(normal, v2_lerp(surface_a, surface_b, 0.5f), dist - r, 0);
}

static manifold face_point(vec2 c_world, vec2 normal, float radius, float distance, uint16_t id) {
    return one_point(normal, v2_mul_add(c_world, normal, -0.5f * (radius + distance)), distance - radius, id);
}

static manifold vertex_point(xform xa, vec2 c_world, vec2 v_local, float radius, float reach, uint16_t id) {
    vec2 v = xf_apply(xa, v_local);
    vec2 d = v2_sub(c_world, v);
    float dist_sq = v2_len_sq(d);
    if (dist_sq > reach * reach) return none_manifold;
    float dist = ph_sqrt(dist_sq);
    vec2 normal = dist > PH_EPS ? v2_scale(d, 1 / dist) : v2(0, 1);
    return one_point(normal, v2_lerp(v, v2_mul_add(c_world, normal, -radius), 0.5f), dist - radius, id);
}

static manifold corner_point(const polygon *poly, xform xa, vec2 c_world, vec2 c, uint32_t k, float radius, float reach,
                             seams s) {
    vec2 corner = poly->vertices[k];
    uint32_t before = ph_prev(k, poly->count);
    bool hide_before = is_hidden(s.a, before), hide_after = is_hidden(s.a, k);
    bool plain = (!hide_before && !hide_after) || radius - v2_dist(c, corner) > s.depth;
    if (plain) return vertex_point(xa, c_world, corner, radius, reach, (uint16_t)(0x100 | k));
    if (hide_before && hide_after) return none_manifold;
    uint32_t face = hide_before ? k : before;
    vec2 n = poly->normals[face];
    float sep = v2_dot(n, v2_sub(c, corner));
    if (sep > reach) return none_manifold;
    return face_point(c_world, rotate(xa.q, n), radius, sep, (uint16_t)face);
}

static manifold polygon_circle(const polygon *poly, xform xa, const circle *ci, xform xb, float margin, seams s) {
    hidden_edges hidden = s.a;
    vec2 c_world = xf_apply(xb, ci->center);
    vec2 c = xf_unapply(xa, c_world);
    float radius = ci->radius, reach = radius + margin;
    uint32_t best = 0;
    float separation = -PH_HUGE;
    for (uint32_t i = 0; i < poly->count; i++) {
        float sep = v2_dot(poly->normals[i], v2_sub(c, poly->vertices[i]));
        if (sep > reach) return none_manifold;
        if (sep > separation) {
            separation = sep;
            best = i;
        }
    }
    if (separation < PH_EPS) {
        uint32_t face = best;
        if (is_hidden(hidden, best) && radius - separation <= s.depth) {
            float open = -PH_HUGE;
            bool found = false;
            for (uint32_t i = 0; i < poly->count; i++) {
                if (is_hidden(hidden, i)) continue;
                float sep = v2_dot(poly->normals[i], v2_sub(c, poly->vertices[i]));
                if (sep > open) {
                    open = sep;
                    face = i;
                    found = true;
                }
            }
            if (!found || radius - open > s.depth) return none_manifold;
            separation = open;
        }
        return face_point(c_world, rotate(xa.q, poly->normals[face]), radius, separation, (uint16_t)face);
    }
    vec2 v1 = poly->vertices[best], v2_ = poly->vertices[ph_next(best, poly->count)];
    float along1 = v2_dot(v2_sub(c, v1), v2_sub(v2_, v1));
    float along2 = v2_dot(v2_sub(c, v2_), v2_sub(v1, v2_));
    if (along1 <= 0) return corner_point(poly, xa, c_world, c, best, radius, reach, s);
    if (along2 <= 0) return corner_point(poly, xa, c_world, c, ph_next(best, poly->count), radius, reach, s);
    vec2 n_local = poly->normals[best];
    float sep = v2_dot(v2_sub(c, v2_scale(v2_add(v1, v2_), 0.5f)), n_local);
    if (sep > reach) return none_manifold;
    if (is_hidden(hidden, best) && radius - sep <= s.depth) return none_manifold;
    return face_point(c_world, rotate(xa.q, n_local), radius, sep, (uint16_t)best);
}

static manifold capsule_circle(const capsule *cap, xform xa, const circle *ci, xform xb, float margin) {
    vec2 p1 = xf_apply(xa, cap->center1), p2 = xf_apply(xa, cap->center2);
    vec2 c = xf_apply(xb, ci->center);
    vec2 nearest = nearest_on_segment(c, p1, p2);
    vec2 d = v2_sub(c, nearest);
    float dist_sq = v2_len_sq(d);
    float r = cap->radius + ci->radius;
    if (dist_sq > (r + margin) * (r + margin)) return none_manifold;
    float dist = ph_sqrt(dist_sq);
    vec2 normal;
    if (dist > PH_EPS) {
        normal = v2_scale(d, 1 / dist);
    } else {
        polygon core = capsule_core(cap);
        normal = rotate(xa.q, core.normals[0]);
    }
    vec2 point = v2_lerp(v2_mul_add(nearest, normal, cap->radius), v2_mul_add(c, normal, -ci->radius), 0.5f);
    return one_point(normal, point, dist - r, 0);
}

/* ---- Polygons ------------------------------------------------------------------ */

/* index_a:3, index_b:3, type_a:1 (face), type_b:1 (face), flipped:1 */
static inline uint16_t feature(uint32_t index_a, uint32_t index_b, bool face_a, bool face_b, bool flipped) {
    return (uint16_t)(index_a | index_b << 3 | (uint32_t)face_a << 6 | (uint32_t)face_b << 7 | (uint32_t)flipped << 8);
}

typedef struct clip_vertex { vec2 v; uint16_t feature; } clip_vertex;
typedef struct edge_sep { uint32_t edge; float separation; bool found; } edge_sep;

static edge_sep max_separation(const polygon *p1, xform xf1, const polygon *p2, xform xf2) {
    xform xf = xf_inv_mul(xf2, xf1);
    edge_sep best = { 0, -PH_HUGE, true };
    for (uint32_t i = 0; i < p1->count; i++) {
        vec2 n = rotate(xf.q, p1->normals[i]);
        vec2 v1 = xf_apply(xf, p1->vertices[i]);
        float si = PH_HUGE;
        for (uint32_t j = 0; j < p2->count; j++) si = ph_min(si, v2_dot(n, v2_sub(p2->vertices[j], v1)));
        if (si > best.separation) {
            best.separation = si;
            best.edge = i;
        }
    }
    return best;
}

static uint32_t incident_index(const polygon *p1, xform xf1, uint32_t edge1, const polygon *p2, xform xf2) {
    vec2 normal1 = inv_rotate(xf2.q, rotate(xf1.q, p1->normals[edge1]));
    uint32_t index = 0;
    float min_dot = PH_HUGE;
    for (uint32_t i = 0; i < p2->count; i++) {
        float d = v2_dot(normal1, p2->normals[i]);
        if (d < min_dot) {
            min_dot = d;
            index = i;
        }
    }
    return index;
}

static edge_sep max_visible_separation(const polygon *p1, xform xf1, hidden_edges h1, const polygon *p2, xform xf2,
                                       hidden_edges h2) {
    xform xf = xf_inv_mul(xf2, xf1);
    edge_sep best = { 0, -PH_HUGE, false };
    for (uint32_t i = 0; i < p1->count; i++) {
        if (is_hidden(h1, i)) continue;
        vec2 n = rotate(xf.q, p1->normals[i]);
        vec2 v1 = xf_apply(xf, p1->vertices[i]);
        float si = PH_HUGE;
        for (uint32_t j = 0; j < p2->count; j++) si = ph_min(si, v2_dot(n, v2_sub(p2->vertices[j], v1)));
        if (si <= best.separation) continue;
        if (is_hidden(h2, incident_index(p1, xf1, i, p2, xf2))) continue;
        best.separation = si;
        best.edge = i;
        best.found = true;
    }
    return best;
}

static void incident_edge(clip_vertex out[2], const polygon *p1, xform xf1, uint32_t edge1, const polygon *p2, xform xf2,
                          bool flipped) {
    uint32_t first = incident_index(p1, xf1, edge1, p2, xf2);
    uint32_t second = ph_next(first, p2->count);
    out[0].v = xf_apply(xf2, p2->vertices[first]);
    out[0].feature = feature(edge1, first, true, false, flipped);
    out[1].v = xf_apply(xf2, p2->vertices[second]);
    out[1].feature = feature(edge1, second, true, false, flipped);
}

static uint32_t clip_segment(clip_vertex out[2], const clip_vertex in[2], vec2 normal, float offset, uint32_t vertex_a) {
    uint32_t count = 0;
    float d0 = v2_dot(normal, in[0].v) - offset;
    float d1 = v2_dot(normal, in[1].v) - offset;
    if (d0 <= 0) out[count++] = in[0];
    if (d1 <= 0) out[count++] = in[1];
    if (d0 * d1 < 0) {
        float t = d0 / (d0 - d1);
        out[count].v = v2_lerp(in[0].v, in[1].v, t);
        out[count].feature = feature(vertex_a, (in[0].feature >> 3) & 7, false, true, (in[0].feature >> 8) & 1);
        count++;
    }
    return count;
}

typedef struct nearest { vec2 point1, point2; float fraction1, fraction2, distance_sq; } nearest;

/* The nearest points of two segments (Ericson, 5.1.9). */
static nearest segments_nearest(vec2 p1, vec2 q1, vec2 p2, vec2 q2) {
    vec2 d1 = v2_sub(q1, p1), d2 = v2_sub(q2, p2), r = v2_sub(p1, p2);
    float dd1 = v2_len_sq(d1), dd2 = v2_len_sq(d2);
    float rd1 = v2_dot(r, d1), rd2 = v2_dot(r, d2);
    float f1 = 0, f2 = 0;
    if (dd1 < PH_EPS && dd2 < PH_EPS) {
    } else if (dd1 < PH_EPS) {
        f2 = ph_clamp(rd2 / dd2, 0, 1);
    } else if (dd2 < PH_EPS) {
        f1 = ph_clamp(-rd1 / dd1, 0, 1);
    } else {
        float d12 = v2_dot(d1, d2);
        float denominator = dd1 * dd2 - d12 * d12;
        f1 = denominator != 0 ? ph_clamp((d12 * rd2 - rd1 * dd2) / denominator, 0, 1) : 0;
        f2 = (d12 * f1 + rd2) / dd2;
        if (f2 < 0) {
            f2 = 0;
            f1 = ph_clamp(-rd1 / dd1, 0, 1);
        } else if (f2 > 1) {
            f2 = 1;
            f1 = ph_clamp((d12 - rd1) / dd1, 0, 1);
        }
    }
    nearest n;
    n.point1 = v2_mul_add(p1, d1, f1);
    n.point2 = v2_mul_add(p2, d2, f2);
    n.fraction1 = f1;
    n.fraction2 = f2;
    n.distance_sq = v2_dist_sq(n.point1, n.point2);
    return n;
}

PH_FN manifold collide_rounded(const polygon *a, float ra, xform xa, const polygon *b, float rb, xform xb, float margin, seams s) {
    float radius = ra + rb;
    edge_sep from_a = max_separation(a, xa, b, xb);
    if (from_a.separation > margin + radius) return none_manifold;
    edge_sep from_b = max_separation(b, xb, a, xa);
    if (from_b.separation > margin + radius) return none_manifold;
    const float tolerance = 0.0005f;
    bool flip = from_b.separation > 0.98f * from_a.separation + tolerance;
    uint32_t edge1 = flip ? from_b.edge : from_a.edge;
    if ((s.a | s.b) != 0) {
        bool allowed = flip ? !is_hidden(s.b, edge1) && !is_hidden(s.a, incident_index(b, xb, edge1, a, xa))
                            : !is_hidden(s.a, edge1) && !is_hidden(s.b, incident_index(a, xa, edge1, b, xb));
        bool shallow = ph_max(from_a.separation, from_b.separation) - radius >= -s.depth;
        if (!allowed && shallow) {
            edge_sep open_a = max_visible_separation(a, xa, s.a, b, xb, s.b);
            edge_sep open_b = max_visible_separation(b, xb, s.b, a, xa, s.a);
            float deep = radius - s.depth;
            bool ok_a = open_a.found && open_a.separation >= deep;
            bool ok_b = open_b.found && open_b.separation >= deep;
            if (!ok_a && !ok_b) return none_manifold;
            flip = !ok_a ? true : !ok_b ? false : open_b.separation > 0.98f * open_a.separation + tolerance;
            edge1 = flip ? open_b.edge : open_a.edge;
        }
    }
    const polygon *poly1 = flip ? b : a, *poly2 = flip ? a : b;
    xform xf1 = flip ? xb : xa, xf2 = flip ? xa : xb;
    float r1 = flip ? rb : ra, r2 = flip ? ra : rb;
    clip_vertex incident[2];
    incident_edge(incident, poly1, xf1, edge1, poly2, xf2, flip);
    uint32_t iv1 = edge1, iv2 = ph_next(edge1, poly1->count);
    vec2 v11_local = poly1->vertices[iv1], v12_local = poly1->vertices[iv2];
    vec2 tangent = rotate(xf1.q, v2_norm(v2_sub(v12_local, v11_local)));
    vec2 normal = cross_vs(tangent, 1);
    vec2 v11 = xf_apply(xf1, v11_local), v12 = xf_apply(xf1, v12_local);

    if (radius > 0 && ph_max(from_a.separation, from_b.separation) > 0) {
        nearest n = segments_nearest(v11, v12, incident[0].v, incident[1].v);
        bool at_end1 = n.fraction1 == 0 || n.fraction1 == 1;
        bool at_end2 = n.fraction2 == 0 || n.fraction2 == 1;
        hidden_edges hidden1 = flip ? s.b : s.a, hidden2 = flip ? s.a : s.b;
        uint32_t corner1 = n.fraction1 == 0 ? iv1 : iv2;
        uint32_t corner2 = n.fraction2 == 0 ? (incident[0].feature >> 3) & 7u : (incident[1].feature >> 3) & 7u;
        bool covered = is_hidden(hidden1, corner1) || is_hidden(hidden1, ph_prev(corner1, poly1->count)) ||
                       is_hidden(hidden2, corner2) || is_hidden(hidden2, ph_prev(corner2, poly2->count));
        float dist = ph_sqrt(n.distance_sq);
        vec2 way = dist > PH_EPS ? v2_scale(v2_sub(n.point2, n.point1), 1 / dist) : normal;
        bool along_face = v2_dot(way, normal) > 0.9999f;
        if (at_end1 && at_end2 && !covered && !along_face) {
            if (dist > margin + radius) return none_manifold;
            vec2 surface1 = v2_mul_add(n.point1, way, r1);
            vec2 surface2 = v2_mul_add(n.point2, way, -r2);
            return one_point(flip ? v2_neg(way) : way, v2_lerp(surface1, surface2, 0.5f), dist - radius,
                             feature(corner1, corner2, false, false, flip));
        }
    }

    float front_offset = v2_dot(normal, v11);
    float side_offset1 = -v2_dot(tangent, v11);
    float side_offset2 = v2_dot(tangent, v12);
    clip_vertex first[2], second[2];
    if (clip_segment(first, incident, v2_neg(tangent), side_offset1, iv1) < 2) return none_manifold;
    if (clip_segment(second, first, tangent, side_offset2, iv2) < 2) return none_manifold;
    manifold m = none_manifold;
    m.normal = flip ? v2_neg(normal) : normal;
    for (int i = 0; i < 2; i++) {
        float core_separation = v2_dot(normal, second[i].v) - front_offset;
        float separation = core_separation - radius;
        if (separation <= margin) {
            m.points[m.count].point = v2_mul_add(second[i].v, normal, 0.5f * (r1 - r2 - core_separation));
            m.points[m.count].separation = separation;
            m.points[m.count].id = second[i].feature;
            m.count++;
        }
    }
    return m;
}

static manifold turned(manifold m) {
    m.normal = v2_neg(m.normal);
    return m;
}

static seams swapped(seams s) {
    seams o = { s.b, s.a, s.depth };
    return o;
}

PH_FN manifold manifold_of(const geometry *a, xform xa, const geometry *b, xform xb, float margin, seams s) {
    static const seams no_seams;
    switch (a->type) {
    case FX_PHYSICS_CIRCLE:
        switch (b->type) {
        case FX_PHYSICS_CIRCLE: return circles(&a->circle, xa, &b->circle, xb, margin);
        case FX_PHYSICS_POLYGON: return turned(polygon_circle(&b->polygon, xb, &a->circle, xa, margin, swapped(s)));
        default: return turned(capsule_circle(&b->capsule, xb, &a->circle, xa, margin));
        }
    case FX_PHYSICS_POLYGON:
        switch (b->type) {
        case FX_PHYSICS_CIRCLE: return polygon_circle(&a->polygon, xa, &b->circle, xb, margin, s);
        case FX_PHYSICS_POLYGON: return collide_rounded(&a->polygon, 0, xa, &b->polygon, 0, xb, margin, s);
        default: {
            polygon core = capsule_core(&b->capsule);
            return collide_rounded(&a->polygon, 0, xa, &core, b->capsule.radius, xb, margin, s);
        }
        }
    default:
        switch (b->type) {
        case FX_PHYSICS_CIRCLE: return capsule_circle(&a->capsule, xa, &b->circle, xb, margin);
        case FX_PHYSICS_POLYGON: {
            polygon core = capsule_core(&a->capsule);
            return turned(collide_rounded(&b->polygon, 0, xb, &core, a->capsule.radius, xa, margin, swapped(s)));
        }
        default: {
            polygon core_a = capsule_core(&a->capsule), core_b = capsule_core(&b->capsule);
            return collide_rounded(&core_a, a->capsule.radius, xa, &core_b, b->capsule.radius, xb, margin, no_seams);
        }
        }
    }
}

fx_physics_manifold fx_physics_collide(const fx_physics_geometry *a, fx_physics_transform xa, const fx_physics_geometry *b,
                                       fx_physics_transform xb, float margin) {
    static const seams no_seams;
    return manifold_of(a, xa, b, xb, margin, no_seams);
}
