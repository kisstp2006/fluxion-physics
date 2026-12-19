/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* A contact as the solver sees it: prepared once a step, warm started from
 * what it pushed with last step, solved soft and then relaxed each substep,
 * and given its bounce at the end. Two points that would fight are solved
 * together as one 2x2 block. And the colours that let contacts sharing no
 * body be solved at once. */
#include "fluxion_physics_internal.h"

#define MAX_CONDITION 1000.0f

PH_FN void contact_prepare(constraint *c, const contact_seed *seed, const manifold *m, const fx_physics_body_data *a,
                     const fx_physics_body_data *b, softness soft, softness static_soft) {
    vec2 normal = m->normal, tangent = cross_vs(normal, 1);
    c->key = seed->key;
    c->body_a = seed->body_a;
    c->body_b = seed->body_b;
    c->normal = normal;
    c->tangent = tangent;
    c->friction = seed->friction;
    c->restitution = seed->restitution;
    c->inv_mass_a = a->inv_mass;
    c->inv_mass_b = b->inv_mass;
    c->inv_inertia_a = a->inv_inertia;
    c->inv_inertia_b = b->inv_inertia;
    c->soft = a->inv_mass == 0 || b->inv_mass == 0 ? static_soft : soft;
    c->count = m->count;
    for (uint32_t i = 0; i < m->count; i++) {
        const fx_physics_manifold_point *mp = &m->points[i];
        point_constraint *p = &c->points[i];
        vec2 ra = v2_sub(mp->point, a->center), rb = v2_sub(mp->point, b->center);
        float rna = cross(ra, normal), rnb = cross(rb, normal);
        float k_normal = c->inv_mass_a + c->inv_mass_b + c->inv_inertia_a * rna * rna + c->inv_inertia_b * rnb * rnb;
        float rta = cross(ra, tangent), rtb = cross(rb, tangent);
        float k_tangent = c->inv_mass_a + c->inv_mass_b + c->inv_inertia_a * rta * rta + c->inv_inertia_b * rtb * rtb;
        vec2 dv = v2_sub(v2_sub(v2_add(b->linear_velocity, cross_sv(b->angular_velocity, rb)), a->linear_velocity),
                         cross_sv(a->angular_velocity, ra));
        p->ra = ra;
        p->rb = rb;
        p->local_a = xf_unapply(a->transform, mp->point);
        p->local_b = xf_unapply(b->transform, mp->point);
        p->separation = mp->separation;
        p->normal_mass = k_normal > 0 ? 1 / k_normal : 0;
        p->tangent_mass = k_tangent > 0 ? 1 / k_tangent : 0;
        p->approach = v2_dot(dv, normal);
        p->normal_impulse = 0;
        p->tangent_impulse = 0;
        p->max_normal_impulse = 0;
        p->id = mp->id;
        if (seed->warm) {
            for (int w = 0; w < 2; w++) {
                if (seed->impulses[w].id == mp->id) {
                    p->normal_impulse = seed->impulses[w].normal;
                    p->tangent_impulse = seed->impulses[w].tangent;
                    break;
                }
            }
        }
    }
    memset(&c->k, 0, sizeof c->k);
    if (c->count == 2) {
        float ma = c->inv_mass_a, mb = c->inv_mass_b, ia = c->inv_inertia_a, ib = c->inv_inertia_b;
        float rn1a = cross(c->points[0].ra, normal), rn1b = cross(c->points[0].rb, normal);
        float rn2a = cross(c->points[1].ra, normal), rn2b = cross(c->points[1].rb, normal);
        float k11 = ma + mb + ia * rn1a * rn1a + ib * rn1b * rn1b;
        float k22 = ma + mb + ia * rn2a * rn2a + ib * rn2b * rn2b;
        float k12 = ma + mb + ia * rn1a * rn2a + ib * rn1b * rn2b;
        float det = k11 * k22 - k12 * k12;
        if (k11 * k11 < MAX_CONDITION * det) {
            float inv = 1 / det;
            block k = { k11, k12, k22, inv * k22, -inv * k12, inv * k11 };
            c->k = k;
        } else {
            c->count = 1;
        }
    }
    c->tangent_speed = seed->tangent_speed;
    c->rolling_resistance = seed->rolling;
    float ii = c->inv_inertia_a + c->inv_inertia_b;
    c->rolling_mass = ii > 0 ? 1 / ii : 0;
    c->rolling_impulse = seed->rolling > 0 && seed->warm ? seed->rolling_impulse : 0;
}

static inline float along(const velocities *v, vec2 n, vec2 ra, vec2 rb) {
    return v2_dot(v2_sub(v2_sub(v2_add(v->vb, cross_sv(v->wb, rb)), v->va), cross_sv(v->wa, ra)), n);
}

static inline void contact_push(velocities *v, const constraint *c, vec2 imp, vec2 ra, vec2 rb) {
    v->va = v2_mul_add(v->va, imp, -c->inv_mass_a);
    v->wa -= c->inv_inertia_a * cross(ra, imp);
    v->vb = v2_mul_add(v->vb, imp, c->inv_mass_b);
    v->wb += c->inv_inertia_b * cross(rb, imp);
}


PH_FN PH_INLINE void contact_warm_start(const constraint *c, fx_physics_body_data *a, fx_physics_body_data *b) {
    velocities v = velocities_of(a, b);
    for (uint32_t i = 0; i < c->count; i++) {
        const point_constraint *p = &c->points[i];
        contact_push(&v, c, v2_add(v2_scale(c->normal, p->normal_impulse), v2_scale(c->tangent, p->tangent_impulse)), p->ra, p->rb);
    }
    if (c->rolling_resistance > 0) {
        v.wa -= c->inv_inertia_a * c->rolling_impulse;
        v.wb += c->inv_inertia_b * c->rolling_impulse;
    }
    velocities_store(&v, a, b, c->inv_mass_a != 0, c->inv_mass_b != 0);
}

static inline float separation_now(const constraint *c, const point_constraint *p, const fx_physics_body_data *a,
                                   const fx_physics_body_data *b) {
    vec2 pa = xf_apply(a->transform, p->local_a), pb = xf_apply(b->transform, p->local_b);
    return p->separation + v2_dot(v2_sub(pb, pa), c->normal);
}

typedef struct target { float bias, mass_scale, impulse_scale; } target;

static inline target target_of(const constraint *c, float s, contact_step step, bool relax) {
    target t = { 0, 1, 0 };
    if (s > 0) {
        t.bias = s * step.inv_h;
        return t;
    }
    if (relax) return t;
    t.bias = ph_max(c->soft.bias_rate * ph_min(0, s + step.slop), -step.max_push);
    t.mass_scale = c->soft.mass_scale;
    t.impulse_scale = c->soft.impulse_scale;
    return t;
}

/* Both points of a block at once: the 2x2 LCP's four cases, in order. */
PH_INLINE static void solve_pair(constraint *c, velocities *v, const fx_physics_body_data *a, const fx_physics_body_data *b,
                       contact_step step) {
    point_constraint *p1 = &c->points[0], *p2 = &c->points[1];
    block k = c->k;
    float a1 = p1->normal_impulse, a2 = p2->normal_impulse;
    target t1 = target_of(c, separation_now(c, p1, a, b), step, true);
    target t2 = target_of(c, separation_now(c, p2, a, b), step, true);
    float b1 = along(v, c->normal, p1->ra, p1->rb) + t1.bias - (k.k11 * a1 + k.k12 * a2);
    float b2 = along(v, c->normal, p2->ra, p2->rb) + t2.bias - (k.k12 * a1 + k.k22 * a2);
    float x1 = -(k.m11 * b1 + k.m12 * b2);
    float x2 = -(k.m12 * b1 + k.m22 * b2);
    if (!(x1 >= 0 && x2 >= 0)) {
        x1 = -p1->normal_mass * b1;
        x2 = 0;
        if (!(x1 >= 0 && k.k12 * x1 + b2 >= 0)) {
            x1 = 0;
            x2 = -p2->normal_mass * b2;
            if (!(x2 >= 0 && k.k12 * x2 + b1 >= 0)) {
                x1 = 0;
                x2 = 0;
                if (!(b1 >= 0 && b2 >= 0)) return;
            }
        }
    }
    p1->normal_impulse = x1;
    p2->normal_impulse = x2;
    p1->max_normal_impulse = ph_max(p1->max_normal_impulse, x1 - a1);
    p2->max_normal_impulse = ph_max(p2->max_normal_impulse, x2 - a2);
    vec2 push1 = v2_scale(c->normal, x1 - a1), push2 = v2_scale(c->normal, x2 - a2);
    contact_push(v, c, push1, p1->ra, p1->rb);
    contact_push(v, c, push2, p2->ra, p2->rb);
}

PH_FN PH_INLINE void contact_solve(constraint *c, fx_physics_body_data *a, fx_physics_body_data *b, contact_step step, bool relax) {
    velocities v = velocities_of(a, b);
    if (relax && c->count == 2) {
        solve_pair(c, &v, a, b, step);
    } else {
        for (uint32_t i = 0; i < c->count; i++) {
            point_constraint *p = &c->points[i];
            target t = target_of(c, separation_now(c, p, a, b), step, relax);
            float vn = along(&v, c->normal, p->ra, p->rb);
            float lambda = -p->normal_mass * t.mass_scale * (vn + t.bias) - t.impulse_scale * p->normal_impulse;
            float new_impulse = ph_max(p->normal_impulse + lambda, 0);
            lambda = new_impulse - p->normal_impulse;
            p->normal_impulse = new_impulse;
            p->max_normal_impulse = ph_max(p->max_normal_impulse, lambda);
            contact_push(&v, c, v2_scale(c->normal, lambda), p->ra, p->rb);
        }
    }
    for (uint32_t i = 0; i < c->count; i++) {
        point_constraint *p = &c->points[i];
        float vt = along(&v, c->tangent, p->ra, p->rb);
        if (c->tangent_speed != 0) vt += c->tangent_speed;
        float lambda = p->tangent_mass * -vt;
        float max_friction = c->friction * p->normal_impulse;
        float new_impulse = ph_clamp(p->tangent_impulse + lambda, -max_friction, max_friction);
        lambda = new_impulse - p->tangent_impulse;
        p->tangent_impulse = new_impulse;
        contact_push(&v, c, v2_scale(c->tangent, lambda), p->ra, p->rb);
    }
    if (c->rolling_resistance > 0) {
        float total = 0;
        for (uint32_t i = 0; i < c->count; i++) total += c->points[i].normal_impulse;
        float most = c->rolling_resistance * total;
        float old = c->rolling_impulse;
        c->rolling_impulse = ph_clamp(old - c->rolling_mass * (v.wb - v.wa), -most, most);
        float lambda = c->rolling_impulse - old;
        v.wa -= c->inv_inertia_a * lambda;
        v.wb += c->inv_inertia_b * lambda;
    }
    velocities_store(&v, a, b, c->inv_mass_a != 0, c->inv_mass_b != 0);
}

PH_FN PH_INLINE void contact_restitute(constraint *c, fx_physics_body_data *a, fx_physics_body_data *b, float threshold) {
    if (c->restitution == 0) return;
    velocities v = velocities_of(a, b);
    for (uint32_t i = 0; i < c->count; i++) {
        point_constraint *p = &c->points[i];
        if (p->approach > -threshold || p->max_normal_impulse == 0) continue;
        float vn = along(&v, c->normal, p->ra, p->rb);
        float lambda = -p->normal_mass * (vn + c->restitution * p->approach);
        float new_impulse = ph_max(p->normal_impulse + lambda, 0);
        lambda = new_impulse - p->normal_impulse;
        p->normal_impulse = new_impulse;
        contact_push(&v, c, v2_scale(c->normal, lambda), p->ra, p->rb);
    }
    velocities_store(&v, a, b, c->inv_mass_a != 0, c->inv_mass_b != 0);
}

/* ---- Colours ---------------------------------------------------------------- */

PH_FN bool colour(colouring *c, const void *items, uint32_t count, size_t stride, size_t at_a, size_t at_b, size_t at_ma,
            size_t at_mb, uint32_t body_slots) {
    if (!PH_RESERVE(c->used, c->used_capacity, body_slots) || !PH_RESERVE(c->slot, c->slot_capacity, count)) return false;
    memset(c->used, 0, sizeof *c->used * body_slots);
    uint32_t counts[PH_MAX_COLOURS + 1] = { 0 };
    const uint8_t *item = items;
    for (uint32_t i = 0; i < count; i++, item += stride) {
        uint32_t a, b;
        float ma, mb;
        memcpy(&a, item + at_a, 4);
        memcpy(&b, item + at_b, 4);
        memcpy(&ma, item + at_ma, 4);
        memcpy(&mb, item + at_mb, 4);
        uint32_t mask = 0;
        if (ma != 0) mask |= c->used[a];
        if (mb != 0) mask |= c->used[b];
        uint32_t free_bit = (uint32_t)__builtin_ctz(~mask | 0x80000000u);
        uint32_t chosen = free_bit < PH_MAX_COLOURS ? free_bit : PH_OVERFLOW;
        c->slot[i] = chosen;
        counts[chosen]++;
        if (chosen != PH_OVERFLOW) {
            uint32_t bit = 1u << chosen;
            if (ma != 0) c->used[a] |= bit;
            if (mb != 0) c->used[b] |= bit;
        }
    }
    c->offsets[0] = 0;
    for (int i = 0; i <= PH_MAX_COLOURS; i++) c->offsets[i + 1] = c->offsets[i] + counts[i];
    uint32_t cursor[PH_MAX_COLOURS + 1];
    memcpy(cursor, c->offsets, sizeof cursor);
    for (uint32_t i = 0; i < count; i++) c->slot[i] = cursor[c->slot[i]]++;
    return true;
}

PH_FN void colouring_free(colouring *c) {
    free(c->used);
    free(c->slot);
    memset(c, 0, sizeof *c);
}
