/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Joints: distance (rod, rope, spring), revolute (hinge), prismatic (slider),
 * weld, mouse and wheel. Each is prepared once a step and before each relax
 * pass, warm started, and solved soft - every rigid part a stiff damped
 * spring (`step->stiffness`), so a chain under a heavy weight does not gain
 * energy and fly apart. */
#include "fluxion_physics_internal.h"

static inline vec2 relative(const velocities *v, vec2 ra, vec2 rb) {
    return v2_sub(v2_sub(v2_add(v->vb, cross_sv(v->wb, rb)), v->va), cross_sv(v->wa, ra));
}
static inline void push(velocities *v, masses m, vec2 p, vec2 ra, vec2 rb) {
    v->va = v2_mul_add(v->va, p, -m.ma);
    v->wa -= m.ia * cross(ra, p);
    v->vb = v2_mul_add(v->vb, p, m.mb);
    v->wb += m.ib * cross(rb, p);
}
static inline void push_with(velocities *v, masses m, vec2 p, float la, float lb) {
    v->va = v2_mul_add(v->va, p, -m.ma);
    v->wa -= m.ia * la;
    v->vb = v2_mul_add(v->vb, p, m.mb);
    v->wb += m.ib * lb;
}
static inline void turn(velocities *v, masses m, float impulse) {
    v->wa -= m.ia * impulse;
    v->wb += m.ib * impulse;
}

static inline float rigid(const joint_step *s, float mass, float cdot, float c, float total) {
    return soft_impulse(s->stiffness, mass, cdot, c, total);
}
static inline float limit_impulse(const joint_step *s, float mass, float cdot, float c, float total) {
    if (c > 0) return -mass * (cdot + c * s->inv_dt);
    return rigid(s, mass, cdot, c, total);
}

static sym22 sym_point(masses m, vec2 ra, vec2 rb) {
    sym22 o = { m.ma + m.mb + m.ia * ra.y * ra.y + m.ib * rb.y * rb.y, -m.ia * ra.x * ra.y - m.ib * rb.x * rb.y,
                m.ma + m.mb + m.ia * ra.x * ra.x + m.ib * rb.x * rb.x };
    return o;
}
static vec2 sym_solve(sym22 s, vec2 b) {
    float det = s.a11 * s.a22 - s.a12 * s.a12;
    if (det == 0) return v2(0, 0);
    float inv = 1 / det;
    return v2(inv * (s.a22 * b.x - s.a12 * b.y), inv * (s.a11 * b.y - s.a12 * b.x));
}
static vec2 rigid_point(const joint_step *s, sym22 matrix, vec2 cdot, vec2 c, vec2 total) {
    softness k = s->stiffness;
    return v2_sub(v2_scale(sym_solve(matrix, v2_add(cdot, v2_scale(c, k.bias_rate))), -k.mass_scale),
                  v2_scale(total, k.impulse_scale));
}
static float axial_mass(masses m, float la, float lb) {
    float k = m.ma + m.mb + m.ia * la * la + m.ib * lb * lb;
    return k > 0 ? 1 / k : 0;
}
static vec2 arm(const fx_physics_body_data *b, vec2 local_anchor) {
    return rotate(b->transform.q, v2_sub(local_anchor, b->local_center));
}
static float clamped_add(float *total, float impulse, float lower, float upper) {
    float old = *total;
    *total = ph_clamp(old + impulse, lower, upper);
    return *total - old;
}
static inline softness spring_soft(bool on, fx_physics_spring s, float h) {
    softness none = { 0, 0, 0 };
    return on ? soft_of(s.hertz, s.damping_ratio, h) : none;
}

void fx_physics_joint_def_init(fx_physics_joint_def *def, fx_physics_joint_type type) {
    memset(def, 0, sizeof *def);
    def->type = type;
    def->max_length = PH_INF;
    if (type == FX_PHYSICS_JOINT_MOUSE) {
        def->has_spring = true;
        def->spring.hertz = 5;
        def->spring.damping_ratio = 0.7f;
    } else if (type == FX_PHYSICS_JOINT_WHEEL) {
        def->has_spring = true;
        def->spring.hertz = 4;
        def->spring.damping_ratio = 0.7f;
    }
}

PH_FN void joint_init(joint *j, const fx_physics_joint_def *d, const fx_physics_body_data *a, const fx_physics_body_data *b) {
    memset(j, 0, sizeof *j);
    j->type = d->type;
    j->body_a = d->body_a;
    j->body_b = d->type == FX_PHYSICS_JOINT_MOUSE ? d->body_a : d->body_b;
    j->collide_connected = d->type == FX_PHYSICS_JOINT_MOUSE ? true : d->collide_connected;
    j->user_data = d->user_data;
    j->has_spring = d->has_spring;
    j->has_angular_spring = d->has_angular_spring;
    j->has_limit = d->has_limit;
    j->has_motor = d->has_motor;
    j->has_max_force = d->has_max_force;
    j->spring = d->spring;
    j->angular_spring = d->angular_spring;
    j->lower = d->lower;
    j->upper = d->upper;
    j->motor_speed = d->motor_speed;
    j->max_motor = d->max_motor;
    j->max_force = d->max_force;
    j->min_length = d->min_length;
    j->max_length = d->max_length;
    switch (d->type) {
    case FX_PHYSICS_JOINT_DISTANCE:
        j->local_anchor_a = xf_unapply(a->transform, d->anchor_a);
        j->local_anchor_b = xf_unapply(b->transform, d->anchor_b);
        j->length = d->has_length ? d->length : v2_dist(d->anchor_a, d->anchor_b);
        break;
    case FX_PHYSICS_JOINT_MOUSE:
        j->has_spring = true;
        j->target = d->anchor_a;
        j->local_anchor_b = xf_unapply(a->transform, d->anchor_a);
        break;
    default:
        j->local_anchor_a = xf_unapply(a->transform, d->anchor_a);
        j->local_anchor_b = xf_unapply(b->transform, d->anchor_a);
        j->reference_angle = b->angle - a->angle;
        if (d->type == FX_PHYSICS_JOINT_PRISMATIC || d->type == FX_PHYSICS_JOINT_WHEEL)
            j->local_axis_a = inv_rotate(a->transform.q, v2_norm(d->axis));
        break;
    }
}

PH_FN masses joint_masses(const joint *j, const fx_physics_body_data *a, const fx_physics_body_data *b) {
    masses m = { 0, b->inv_mass, 0, b->inv_inertia };
    if (j->type == FX_PHYSICS_JOINT_MOUSE) return m;
    m.ma = a->inv_mass;
    m.ia = a->inv_inertia;
    return m;
}

PH_FN bool joint_driven(const joint *j, const fx_physics_body_data *b, float slop) {
    switch (j->type) {
    case FX_PHYSICS_JOINT_REVOLUTE:
    case FX_PHYSICS_JOINT_PRISMATIC:
    case FX_PHYSICS_JOINT_WHEEL: return j->has_motor && j->motor_speed != 0;
    case FX_PHYSICS_JOINT_MOUSE: return v2_dist_sq(xf_apply(b->transform, j->local_anchor_b), j->target) > slop * slop;
    default: return false;
    }
}

/* ---- Prepare ------------------------------------------------------------------ */

static void prepare_axes(joint *j, const fx_physics_body_data *a, const fx_physics_body_data *b, vec2 *d, vec2 *rb) {
    vec2 ra = arm(a, j->local_anchor_a);
    *rb = arm(b, j->local_anchor_b);
    *d = v2_sub(v2_add(b->center, *rb), v2_add(a->center, ra));
    j->axis = rotate(a->transform.q, j->local_axis_a);
    j->perp = cross_sv(1, j->axis);
    vec2 da = v2_add(*d, ra);
    j->a1 = cross(da, j->axis);
    j->a2 = cross(*rb, j->axis);
    j->s1 = cross(da, j->perp);
    j->s2 = cross(*rb, j->perp);
}

PH_FN void joint_prepare(joint *j, const fx_physics_body_data *a, const fx_physics_body_data *b, const joint_step *step) {
    masses m = j->m;
    switch (j->type) {
    case FX_PHYSICS_JOINT_DISTANCE: {
        j->ra = arm(a, j->local_anchor_a);
        j->rb = arm(b, j->local_anchor_b);
        vec2 d = v2_sub(v2_add(b->center, j->rb), v2_add(a->center, j->ra));
        j->current = v2_len(d);
        j->axis = j->current > step->slop ? v2_scale(d, 1 / j->current) : v2(0, 0);
        j->axial_mass = axial_mass(m, cross(j->ra, j->axis), cross(j->rb, j->axis));
        j->soft = spring_soft(j->has_spring, j->spring, step->dt);
        if (!j->has_spring || j->min_length <= 0) j->lower_impulse = 0;
        if (!j->has_spring || !__builtin_isfinite(j->max_length)) j->upper_impulse = 0;
        break;
    }
    case FX_PHYSICS_JOINT_REVOLUTE:
    case FX_PHYSICS_JOINT_WELD:
        j->ra = arm(a, j->local_anchor_a);
        j->rb = arm(b, j->local_anchor_b);
        j->matrix = sym_point(m, j->ra, j->rb);
        j->separation = v2_sub(v2_add(b->center, j->rb), v2_add(a->center, j->ra));
        j->angle_error = b->angle - a->angle - j->reference_angle;
        j->axial_mass = m.ia + m.ib > 0 ? 1 / (m.ia + m.ib) : 0;
        if (j->type == FX_PHYSICS_JOINT_WELD) {
            j->soft = spring_soft(j->has_spring, j->spring, step->dt);
            j->angular_soft = spring_soft(j->has_angular_spring, j->angular_spring, step->dt);
            break;
        }
        j->soft = spring_soft(j->has_spring, j->spring, step->dt);
        if (!j->has_limit) j->lower_impulse = j->upper_impulse = 0;
        if (!j->has_motor) j->motor_impulse = 0;
        if (!j->has_spring) j->spring_impulse = 0;
        break;
    case FX_PHYSICS_JOINT_PRISMATIC: {
        vec2 d, rb;
        prepare_axes(j, a, b, &d, &rb);
        j->axial_mass = axial_mass(m, j->a1, j->a2);
        float k22 = m.ia + m.ib;
        sym22 k = { m.ma + m.mb + m.ia * j->s1 * j->s1 + m.ib * j->s2 * j->s2, m.ia * j->s1 + m.ib * j->s2,
                    k22 == 0 ? 1 : k22 };
        j->matrix = k;
        j->translation = v2_dot(j->axis, d);
        j->perp_error = v2_dot(j->perp, d);
        j->angle_error = b->angle - a->angle - j->reference_angle;
        j->soft = spring_soft(j->has_spring, j->spring, step->dt);
        if (!j->has_limit) j->lower_impulse = j->upper_impulse = 0;
        if (!j->has_motor) j->motor_impulse = 0;
        if (!j->has_spring) j->spring_impulse = 0;
        break;
    }
    case FX_PHYSICS_JOINT_MOUSE: {
        static const fx_physics_spring spin_damping = { 0.5f, 0.1f };
        j->rb = arm(b, j->local_anchor_b);
        j->matrix = sym_point(m, v2(0, 0), j->rb);
        j->separation = v2_sub(v2_add(b->center, j->rb), j->target);
        j->soft = soft_of(j->spring.hertz, j->spring.damping_ratio, step->dt);
        j->angular_soft = soft_of(spin_damping.hertz, spin_damping.damping_ratio, step->dt);
        j->angular_mass = m.ib > 0 ? 1 / m.ib : 0;
        float force = j->has_max_force ? j->max_force : 1000 * b->mass * step->units_per_metre;
        j->max_impulse = force * step->dt;
        break;
    }
    default: { /* wheel */
        vec2 d, rb;
        prepare_axes(j, a, b, &d, &rb);
        j->axial_mass = axial_mass(m, j->a1, j->a2);
        j->perp_mass = axial_mass(m, j->s1, j->s2);
        j->motor_mass = m.ia + m.ib > 0 ? 1 / (m.ia + m.ib) : 0;
        j->translation = v2_dot(j->axis, d);
        j->perp_error = v2_dot(j->perp, d);
        j->soft = spring_soft(j->has_spring, j->spring, step->dt);
        if (!j->has_limit) j->lower_impulse = j->upper_impulse = 0;
        if (!j->has_motor) j->motor_impulse = 0;
        break;
    }
    }
}

/* ---- Warm start, solve, store ---------------------------------------------------- */


static inline float axial_total(const joint *j) {
    return j->motor_impulse + j->spring_impulse + j->lower_impulse - j->upper_impulse;
}

PH_FN PH_INLINE void joint_warm_start(const joint *j, fx_physics_body_data *a, fx_physics_body_data *b) {
    velocities v = velocities_of(a, b);
    masses m = j->m;
    switch (j->type) {
    case FX_PHYSICS_JOINT_DISTANCE: {
        float total = j->scalar_impulse + j->lower_impulse - j->upper_impulse;
        push(&v, m, v2_scale(j->axis, total), j->ra, j->rb);
        break;
    }
    case FX_PHYSICS_JOINT_REVOLUTE:
        push(&v, m, j->point_impulse, j->ra, j->rb);
        turn(&v, m, axial_total(j));
        break;
    case FX_PHYSICS_JOINT_PRISMATIC: {
        float axial = axial_total(j);
        vec2 p = v2_add(v2_scale(j->perp, j->point_impulse.x), v2_scale(j->axis, axial));
        float la = j->point_impulse.x * j->s1 + j->point_impulse.y + axial * j->a1;
        float lb = j->point_impulse.x * j->s2 + j->point_impulse.y + axial * j->a2;
        push_with(&v, m, p, la, lb);
        break;
    }
    case FX_PHYSICS_JOINT_WELD:
        push(&v, m, j->point_impulse, j->ra, j->rb);
        turn(&v, m, j->scalar_impulse);
        break;
    case FX_PHYSICS_JOINT_MOUSE:
        v.vb = v2_mul_add(v.vb, j->point_impulse, m.mb);
        v.wb += m.ib * (cross(j->rb, j->point_impulse) + j->scalar_impulse);
        break;
    default: { /* wheel */
        float axial = j->spring_impulse + j->lower_impulse - j->upper_impulse;
        vec2 p = v2_add(v2_scale(j->perp, j->perp_impulse), v2_scale(j->axis, axial));
        float la = j->perp_impulse * j->s1 + axial * j->a1 + j->motor_impulse;
        float lb = j->perp_impulse * j->s2 + axial * j->a2 + j->motor_impulse;
        push_with(&v, m, p, la, lb);
        break;
    }
    }
    velocities_store(&v, a, b, j->m.ma != 0, j->m.mb != 0);
}

static inline float axial_speed(const joint *j, const velocities *v) {
    return v2_dot(j->axis, v2_sub(v->vb, v->va)) + j->a2 * v->wb - j->a1 * v->wa;
}
static inline void push_axial(const joint *j, masses m, velocities *v, float impulse) {
    push_with(v, m, v2_scale(j->axis, impulse), impulse * j->a1, impulse * j->a2);
}

/* A slider's or a wheel's limit along its axis. */
static void solve_axial_limit(joint *j, masses m, velocities *v, const joint_step *step) {
    float lower = ph_min(j->lower, j->upper), upper = ph_max(j->lower, j->upper);
    float out = limit_impulse(step, j->axial_mass, axial_speed(j, v), j->translation - lower, j->lower_impulse);
    push_axial(j, m, v, clamped_add(&j->lower_impulse, out, 0, PH_INF));
    float in = limit_impulse(step, j->axial_mass, -axial_speed(j, v), upper - j->translation, j->upper_impulse);
    push_axial(j, m, v, -clamped_add(&j->upper_impulse, in, 0, PH_INF));
}

static void solve_distance(joint *j, masses m, velocities *v, const joint_step *step) {
    if (!j->has_spring) {
        float cdot = v2_dot(j->axis, relative(v, j->ra, j->rb));
        float imp = rigid(step, j->axial_mass, cdot, j->current - j->length, j->scalar_impulse);
        j->scalar_impulse += imp;
        push(v, m, v2_scale(j->axis, imp), j->ra, j->rb);
        return;
    }
    {
        float cdot = v2_dot(j->axis, relative(v, j->ra, j->rb));
        float imp = soft_impulse(j->soft, j->axial_mass, cdot, j->current - j->length, j->scalar_impulse);
        j->scalar_impulse += imp;
        push(v, m, v2_scale(j->axis, imp), j->ra, j->rb);
    }
    if (j->min_length > 0) {
        float cdot = v2_dot(j->axis, relative(v, j->ra, j->rb));
        float wanted = limit_impulse(step, j->axial_mass, cdot, j->current - j->min_length, j->lower_impulse);
        float imp = clamped_add(&j->lower_impulse, wanted, 0, PH_INF);
        push(v, m, v2_scale(j->axis, imp), j->ra, j->rb);
    }
    if (__builtin_isfinite(j->max_length)) {
        float cdot = -v2_dot(j->axis, relative(v, j->ra, j->rb));
        float wanted = limit_impulse(step, j->axial_mass, cdot, j->max_length - j->current, j->upper_impulse);
        float imp = clamped_add(&j->upper_impulse, wanted, 0, PH_INF);
        push(v, m, v2_scale(j->axis, -imp), j->ra, j->rb);
    }
}

static void solve_revolute(joint *j, masses m, velocities *v, const joint_step *step) {
    if (j->axial_mass > 0) {
        if (j->has_spring) {
            float imp = soft_impulse(j->soft, j->axial_mass, v->wb - v->wa, j->angle_error, j->spring_impulse);
            j->spring_impulse += imp;
            turn(v, m, imp);
        }
        if (j->has_motor) {
            float most = j->max_motor * step->dt;
            float wanted = -j->axial_mass * (v->wb - v->wa - j->motor_speed);
            turn(v, m, clamped_add(&j->motor_impulse, wanted, -most, most));
        }
        if (j->has_limit) {
            float lower = ph_min(j->lower, j->upper), upper = ph_max(j->lower, j->upper);
            float up = limit_impulse(step, j->axial_mass, v->wb - v->wa, j->angle_error - lower, j->lower_impulse);
            turn(v, m, clamped_add(&j->lower_impulse, up, 0, PH_INF));
            float down = limit_impulse(step, j->axial_mass, v->wa - v->wb, upper - j->angle_error, j->upper_impulse);
            turn(v, m, -clamped_add(&j->upper_impulse, down, 0, PH_INF));
        }
    }
    vec2 cdot = relative(v, j->ra, j->rb);
    vec2 imp = rigid_point(step, j->matrix, cdot, j->separation, j->point_impulse);
    j->point_impulse = v2_add(j->point_impulse, imp);
    push(v, m, imp, j->ra, j->rb);
}

static void solve_prismatic(joint *j, masses m, velocities *v, const joint_step *step) {
    if (j->has_spring) {
        float imp = soft_impulse(j->soft, j->axial_mass, axial_speed(j, v), j->translation, j->spring_impulse);
        j->spring_impulse += imp;
        push_axial(j, m, v, imp);
    }
    if (j->has_motor) {
        float most = j->max_motor * step->dt;
        float wanted = -j->axial_mass * (axial_speed(j, v) - j->motor_speed);
        push_axial(j, m, v, clamped_add(&j->motor_impulse, wanted, -most, most));
    }
    if (j->has_limit) solve_axial_limit(j, m, v, step);
    softness s = step->stiffness;
    vec2 cdot = v2(v2_dot(j->perp, v2_sub(v->vb, v->va)) + j->s2 * v->wb - j->s1 * v->wa, v->wb - v->wa);
    vec2 bias = v2(s.bias_rate * j->perp_error, s.bias_rate * j->angle_error);
    vec2 imp = v2_sub(v2_scale(sym_solve(j->matrix, v2_add(cdot, bias)), -s.mass_scale), v2_scale(j->point_impulse, s.impulse_scale));
    j->point_impulse = v2_add(j->point_impulse, imp);
    push_with(v, m, v2_scale(j->perp, imp.x), imp.x * j->s1 + imp.y, imp.x * j->s2 + imp.y);
}

static void solve_weld(joint *j, masses m, velocities *v, const joint_step *step) {
    if (j->axial_mass > 0) {
        float cdot = v->wb - v->wa;
        float imp = j->has_angular_spring
                        ? soft_impulse(j->angular_soft, j->axial_mass, cdot, j->angle_error, j->scalar_impulse)
                        : rigid(step, j->axial_mass, cdot, j->angle_error, j->scalar_impulse);
        j->scalar_impulse += imp;
        turn(v, m, imp);
    }
    vec2 cdot = relative(v, j->ra, j->rb);
    vec2 imp;
    if (j->has_spring) {
        softness s = j->soft;
        vec2 x = sym_solve(j->matrix, v2_add(cdot, v2_scale(j->separation, s.bias_rate)));
        imp = v2_sub(v2_scale(x, -s.mass_scale), v2_scale(j->point_impulse, s.impulse_scale));
    } else {
        imp = rigid_point(step, j->matrix, cdot, j->separation, j->point_impulse);
    }
    j->point_impulse = v2_add(j->point_impulse, imp);
    push(v, m, imp, j->ra, j->rb);
}

static void solve_mouse(joint *j, masses m, velocities *v) {
    {
        softness s = j->angular_soft;
        float imp = -s.mass_scale * j->angular_mass * v->wb - s.impulse_scale * j->scalar_impulse;
        j->scalar_impulse += imp;
        v->wb += m.ib * imp;
    }
    softness s = j->soft;
    vec2 cdot = v2_add(v->vb, cross_sv(v->wb, j->rb));
    vec2 x = sym_solve(j->matrix, v2_add(cdot, v2_scale(j->separation, s.bias_rate)));
    vec2 wanted = v2_sub(v2_scale(x, -s.mass_scale), v2_scale(j->point_impulse, s.impulse_scale));
    vec2 old = j->point_impulse;
    j->point_impulse = fx_math_vec2_clamp_len(v2_add(old, wanted), j->max_impulse);
    vec2 imp = v2_sub(j->point_impulse, old);
    v->vb = v2_mul_add(v->vb, imp, m.mb);
    v->wb += m.ib * cross(j->rb, imp);
}

static void solve_wheel(joint *j, masses m, velocities *v, const joint_step *step) {
    {
        float imp = j->has_spring
                        ? soft_impulse(j->soft, j->axial_mass, axial_speed(j, v), j->translation, j->spring_impulse)
                        : rigid(step, j->axial_mass, axial_speed(j, v), j->translation, j->spring_impulse);
        j->spring_impulse += imp;
        push_axial(j, m, v, imp);
    }
    if (j->has_motor && j->motor_mass > 0) {
        float most = j->max_motor * step->dt;
        float wanted = -j->motor_mass * (v->wb - v->wa - j->motor_speed);
        turn(v, m, clamped_add(&j->motor_impulse, wanted, -most, most));
    }
    if (j->has_limit) solve_axial_limit(j, m, v, step);
    float cdot = v2_dot(j->perp, v2_sub(v->vb, v->va)) + j->s2 * v->wb - j->s1 * v->wa;
    float imp = rigid(step, j->perp_mass, cdot, j->perp_error, j->perp_impulse);
    j->perp_impulse += imp;
    push_with(v, m, v2_scale(j->perp, imp), imp * j->s1, imp * j->s2);
}

PH_FN PH_INLINE void joint_solve(joint *j, fx_physics_body_data *a, fx_physics_body_data *b, const joint_step *step) {
    velocities v = velocities_of(a, b);
    masses m = j->m;
    switch (j->type) {
    case FX_PHYSICS_JOINT_DISTANCE: solve_distance(j, m, &v, step); break;
    case FX_PHYSICS_JOINT_REVOLUTE: solve_revolute(j, m, &v, step); break;
    case FX_PHYSICS_JOINT_PRISMATIC: solve_prismatic(j, m, &v, step); break;
    case FX_PHYSICS_JOINT_WELD: solve_weld(j, m, &v, step); break;
    case FX_PHYSICS_JOINT_MOUSE: solve_mouse(j, m, &v); break;
    default: solve_wheel(j, m, &v, step); break;
    }
    velocities_store(&v, a, b, j->m.ma != 0, j->m.mb != 0);
}

PH_FN void joint_reaction(const joint *j, float inv_dt, vec2 *force, float *torque) {
    switch (j->type) {
    case FX_PHYSICS_JOINT_DISTANCE:
        *force = v2_scale(j->axis, (j->scalar_impulse + j->lower_impulse - j->upper_impulse) * inv_dt);
        *torque = 0;
        break;
    case FX_PHYSICS_JOINT_REVOLUTE:
        *force = v2_scale(j->point_impulse, inv_dt);
        *torque = axial_total(j) * inv_dt;
        break;
    case FX_PHYSICS_JOINT_PRISMATIC:
        *force = v2_scale(v2_add(v2_scale(j->perp, j->point_impulse.x), v2_scale(j->axis, axial_total(j))), inv_dt);
        *torque = j->point_impulse.y * inv_dt;
        break;
    case FX_PHYSICS_JOINT_WELD:
    case FX_PHYSICS_JOINT_MOUSE:
        *force = v2_scale(j->point_impulse, inv_dt);
        *torque = j->scalar_impulse * inv_dt;
        break;
    default: {
        float axial = j->spring_impulse + j->lower_impulse - j->upper_impulse;
        *force = v2_scale(v2_add(v2_scale(j->perp, j->perp_impulse), v2_scale(j->axis, axial)), inv_dt);
        *torque = j->motor_impulse * inv_dt;
        break;
    }
    }
}
