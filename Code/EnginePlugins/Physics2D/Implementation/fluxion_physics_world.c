/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* The world's contents: bodies, the shapes on them, joints and collision
 * exceptions; a body's mass from its shapes; and what a step left behind. */
#include "fluxion_physics_internal.h"

fx_physics_status fx_physics_world_create(const fx_physics_settings *settings, fx_physics_world **out) {
    fx_physics_world *w = calloc(1, sizeof *w);
    if (!w) return FX_PHYSICS_OUT_OF_MEMORY;
    if (settings) w->settings = *settings;
    else fx_physics_settings_init(&w->settings);
    w->gravity = w->settings.has_gravity ? w->settings.gravity : v2(0, 9.81f * w->settings.units_per_metre);
    w->body_table.first_free = w->shape_table.first_free = w->joint_table.first_free = FX_ID_END;
    w->level.root = w->level.free = PH_NULL_NODE;
    *out = w;
    return FX_PHYSICS_OK;
}

void fx_physics_world_destroy(fx_physics_world *w) {
    if (!w) return;
    free(w->body_table.meta);
    ph_free_lines(w->bodies);
    free(w->starts);
    free(w->shape_table.meta);
    ph_free_lines(w->shapes);
    free(w->joint_table.meta);
    ph_free_lines(w->joints);
    free(w->sweep_order.items);
    free(w->sweep_boxes);
    free(w->sweep_bodies);
    tree_free(&w->level);
    count_map_free(&w->no_collide);
    count_map_free(&w->exceptions);
    free(w->movers.items);
    free(w->moved_level.items);
    free(w->aabbs);
    free(w->pairs);
    free(w->manifolds);
    free(w->seeds);
    free(w->constraints);
    colouring_free(&w->contact_colours);
    free(w->refs);
    free(w->sorted_refs);
    colouring_free(&w->joint_colours);
    free(w->island_parent);
    free(w->island_rest);
    free(w->links);
    contact_map_free(&w->contacts);
    contact_map_free(&w->previous);
    contact_map_free(&w->one_way_off);
    contact_map_free(&w->one_way_before);
    free(w->begin_events);
    free(w->end_events);
    free(w->hit_events);
    free(w);
}

const fx_physics_settings *fx_physics_world_settings(const fx_physics_world *w) { return &w->settings; }
void fx_physics_world_set_settings(fx_physics_world *w, const fx_physics_settings *settings) {
    fx_physics_vec2 gravity = w->settings.gravity;
    bool has_gravity = w->settings.has_gravity;
    w->settings = *settings;
    w->settings.gravity = gravity;
    w->settings.has_gravity = has_gravity;
}
fx_physics_vec2 fx_physics_world_gravity(const fx_physics_world *w) { return w->gravity; }
void fx_physics_world_set_gravity(fx_physics_world *w, fx_physics_vec2 gravity) { w->gravity = gravity; }
size_t fx_physics_body_count(const fx_physics_world *w) { return w->body_table.live; }
size_t fx_physics_shape_count(const fx_physics_world *w) { return w->shape_table.live; }
size_t fx_physics_joint_count(const fx_physics_world *w) { return w->joint_table.live; }
size_t fx_physics_touching_count(const fx_physics_world *w) { return w->previous.count; }
uint64_t fx_physics_step_count(const fx_physics_world *w) { return w->step_count; }

size_t fx_physics_colour_count(const fx_physics_world *w) {
    size_t n = 0;
    for (size_t c = 0; c < PH_MAX_COLOURS; c++)
        if (w->contact_colours.offsets[c + 1] > w->contact_colours.offsets[c]) n = c + 1;
    return n;
}

size_t fx_physics_awake_count(const fx_physics_world *w) {
    size_t n = 0;
    for (uint32_t i = 0; i < w->body_table.count; i++)
        if (ph_slot_live(&w->body_table, i) && w->bodies[i].type == FX_PHYSICS_DYNAMIC && w->bodies[i].awake) n++;
    return n;
}

/* ---- Bodies ------------------------------------------------------------------- */

PH_FN void body_wake(fx_physics_body_data *b) {
    if (b->type != FX_PHYSICS_DYNAMIC) return;
    b->awake = true;
    b->sleep_time = 0;
}

PH_FN void body_sync_transform(fx_physics_body_data *b) {
    b->transform.q = rot_make(b->angle);
    b->transform.p = v2_sub(b->center, rotate(b->transform.q, b->local_center));
}

fx_physics_status fx_physics_body_create(fx_physics_world *w, const fx_physics_body_def *def, fx_physics_body *out) {
    fx_physics_body_def defaults;
    if (!def) {
        fx_physics_body_def_init(&defaults);
        def = &defaults;
    }
    uint64_t h;
    if (!ph_table_add(&w->body_table, (void **)&w->bodies, &w->bodies_capacity, sizeof *w->bodies, &h))
        return FX_PHYSICS_OUT_OF_MEMORY;
    if (def->type != FX_PHYSICS_STATIC) w->movers_dirty = true;
    fx_physics_body_data *b = &w->bodies[ph_index(h)];
    memset(b, 0, sizeof *b);
    bool still = def->type == FX_PHYSICS_STATIC;
    b->type = (uint8_t)def->type;
    b->transform = xf_make(def->position, def->angle);
    b->angle = def->angle;
    b->center = def->position;
    b->linear_velocity = still ? v2(0, 0) : def->linear_velocity;
    b->angular_velocity = still ? 0 : def->angular_velocity;
    b->linear_damping = def->linear_damping;
    b->angular_damping = def->angular_damping;
    b->gravity_scale = def->gravity_scale;
    b->fixed_rotation = def->fixed_rotation;
    b->allow_sleep = def->allow_sleep;
    b->bullet = def->bullet;
    b->user_data = def->user_data;
    b->awake = true;
    *out = h;
    return FX_PHYSICS_OK;
}

fx_physics_body_data *fx_physics_body_get(fx_physics_world *w, fx_physics_body body) { return body_of(w, body); }

bool fx_physics_body_next(const fx_physics_world *w, size_t *cursor, fx_physics_body *out) {
    return ph_table_next(&w->body_table, cursor, out);
}

void fx_physics_body_set_transform(fx_physics_body_data *b, fx_physics_vec2 position, float radians) {
    b->transform = xf_make(position, radians);
    b->angle = radians;
    b->center = xf_apply(b->transform, b->local_center);
    b->teleported = true;
    body_wake(b);
}

void fx_physics_body_wake(fx_physics_body_data *b) { body_wake(b); }

void fx_physics_body_apply_force(fx_physics_body_data *b, fx_physics_vec2 force) {
    if (b->type != FX_PHYSICS_DYNAMIC) return;
    b->force = v2_add(b->force, force);
}

void fx_physics_body_apply_force_at(fx_physics_body_data *b, fx_physics_vec2 force, fx_physics_vec2 world_point) {
    if (b->type != FX_PHYSICS_DYNAMIC) return;
    b->force = v2_add(b->force, force);
    b->torque += cross(v2_sub(world_point, b->center), force);
}

void fx_physics_body_apply_torque(fx_physics_body_data *b, float torque) {
    if (b->type != FX_PHYSICS_DYNAMIC) return;
    b->torque += torque;
}

void fx_physics_body_apply_impulse(fx_physics_body_data *b, fx_physics_vec2 impulse, fx_physics_vec2 world_point) {
    if (b->type != FX_PHYSICS_DYNAMIC) return;
    b->linear_velocity = v2_mul_add(b->linear_velocity, impulse, b->inv_mass);
    b->angular_velocity += b->inv_inertia * cross(v2_sub(world_point, b->center), impulse);
}

void fx_physics_body_apply_angular_impulse(fx_physics_body_data *b, float impulse) {
    if (b->type != FX_PHYSICS_DYNAMIC) return;
    b->angular_velocity += b->inv_inertia * impulse;
}

fx_physics_vec2 fx_physics_body_velocity_at(const fx_physics_body_data *b, fx_physics_vec2 world_point) {
    return v2_add(b->linear_velocity, cross_sv(b->angular_velocity, v2_sub(world_point, b->center)));
}

float fx_physics_body_kinetic_energy(const fx_physics_body_data *b) {
    return 0.5f * (b->mass * v2_len_sq(b->linear_velocity) + b->inertia * b->angular_velocity * b->angular_velocity);
}

static void extents_of(fx_physics_world *w, fx_physics_body_data *b) {
    float reach = 0, thinnest = 0;
    bool any = false;
    for (shape_entry *e = shape_of(w, b->first_shape); e; e = shape_of(w, e->next)) {
        reach = ph_max(reach, geometry_reach(&e->def.geometry, b->local_center));
        float thin = geometry_min_extent(&e->def.geometry);
        thinnest = any ? ph_min(thinnest, thin) : thin;
        any = true;
    }
    b->extent = reach;
    b->min_extent = thinnest;
}

/* A body's mass, centre and inertia from its shapes. */
static void measure(fx_physics_world *w, fx_physics_body body) {
    fx_physics_body_data *b = body_of(w, body);
    if (!b) return;
    b->mass = b->inv_mass = b->inertia = b->inv_inertia = 0;
    b->local_center = v2(0, 0);
    if (b->type != FX_PHYSICS_DYNAMIC) {
        b->center = b->transform.p;
        if (b->type == FX_PHYSICS_KINEMATIC) extents_of(w, b);
        return;
    }
    vec2 local_center = v2(0, 0);
    float inertia = 0;
    for (shape_entry *e = shape_of(w, b->first_shape); e; e = shape_of(w, e->next)) {
        mass_data md = fx_physics_geometry_mass(&e->def.geometry, e->def.material.density);
        if (md.mass <= 0) continue;
        b->mass += md.mass;
        local_center = v2_mul_add(local_center, md.center, md.mass);
        inertia += md.inertia;
    }
    if (b->mass > 0) {
        b->inv_mass = 1 / b->mass;
        local_center = v2_scale(local_center, b->inv_mass);
    } else {
        b->mass = 1;
        b->inv_mass = 1;
    }
    if (inertia > 0 && !b->fixed_rotation) {
        inertia -= b->mass * v2_len_sq(local_center);
        if (inertia > 0) {
            b->inertia = inertia;
            b->inv_inertia = 1 / inertia;
        }
    }
    vec2 old_center = b->center;
    b->local_center = local_center;
    b->center = xf_apply(b->transform, local_center);
    b->linear_velocity = v2_add(b->linear_velocity, cross_sv(b->angular_velocity, v2_sub(b->center, old_center)));
    extents_of(w, b);
    body_wake(b);
}

void fx_physics_body_update_mass(fx_physics_world *w, fx_physics_body body) {
    measure(w, body);
    fx_physics_body_data *b = body_of(w, body);
    if (b && b->type == FX_PHYSICS_STATIC) b->teleported = true;
}

/* ---- Shapes --------------------------------------------------------------------- */

static bool enrol(fx_physics_world *w, uint32_t index, shape_entry *e, const fx_physics_body_data *owner) {
    if (owner->type == FX_PHYSICS_STATIC) {
        aabb box = geometry_aabb(&e->def.geometry, owner->transform);
        forget_cover_near(w, box);
        return tree_insert(&w->level, box, index, &e->proxy);
    }
    w->sweep_bodies_stale = true;
    return u32_push(&w->sweep_order, index);
}

static void unenrol(fx_physics_world *w, uint32_t index, const shape_entry *e) {
    if (e->proxy != PH_NULL_NODE) {
        aabb box = w->level.nodes[e->proxy].box;
        tree_remove(&w->level, e->proxy);
        forget_cover_near(w, box);
        return;
    }
    u32_list *order = &w->sweep_order;
    w->sweep_bodies_stale = true;
    for (uint32_t i = 0; i < order->count; i++) {
        if (order->items[i] != index) continue;
        memmove(order->items + i, order->items + i + 1, sizeof *order->items * (order->count - i - 1));
        order->count--;
        return;
    }
}

fx_physics_status fx_physics_shape_add(fx_physics_world *w, fx_physics_body body, const fx_physics_shape_def *def,
                                       fx_physics_shape *out) {
    if (!body_of(w, body)) return FX_PHYSICS_NO_SUCH_BODY;
    uint64_t h;
    if (!ph_table_add(&w->shape_table, (void **)&w->shapes, &w->shapes_capacity, sizeof *w->shapes, &h))
        return FX_PHYSICS_OUT_OF_MEMORY;
    fx_physics_body_data *owner = body_of(w, body);
    shape_entry *e = &w->shapes[ph_index(h)];
    memset(e, 0, sizeof *e);
    e->def = *def;
    e->body = body;
    e->body_index = ph_index(body);
    e->next = owner->first_shape;
    e->proxy = PH_NULL_NODE;
    if (!enrol(w, ph_index(h), e, owner)) {
        ph_table_remove(&w->shape_table, h);
        return FX_PHYSICS_OUT_OF_MEMORY;
    }
    owner->first_shape = h;
    owner->shape_count++;
    measure(w, body);
    if (out) *out = h;
    return FX_PHYSICS_OK;
}

void fx_physics_shape_remove(fx_physics_world *w, fx_physics_shape shape) {
    shape_entry *e = shape_of(w, shape);
    if (!e) return;
    fx_physics_body owner_handle = e->body;
    fx_physics_shape after = e->next;
    fx_physics_body_data *owner = body_of(w, owner_handle);
    if (owner) {
        if (owner->first_shape == shape) {
            owner->first_shape = after;
        } else {
            for (shape_entry *link = shape_of(w, owner->first_shape); link; link = shape_of(w, link->next)) {
                if (link->next == shape) {
                    link->next = after;
                    break;
                }
            }
        }
        owner->shape_count--;
    }
    unenrol(w, ph_index(shape), e);
    ph_table_remove(&w->shape_table, shape);
    measure(w, owner_handle);
}

fx_physics_shape_def *fx_physics_shape_get(fx_physics_world *w, fx_physics_shape shape) {
    shape_entry *e = shape_of(w, shape);
    return e ? &e->def : NULL;
}

fx_physics_body fx_physics_shape_body(const fx_physics_world *w, fx_physics_shape shape) {
    return ph_alive(&w->shape_table, shape) ? w->shapes[ph_index(shape)].body : 0;
}

fx_physics_shape fx_physics_shape_next_on_body(const fx_physics_world *w, fx_physics_shape shape) {
    return ph_alive(&w->shape_table, shape) ? w->shapes[ph_index(shape)].next : 0;
}

bool fx_physics_shape_next(const fx_physics_world *w, size_t *cursor, fx_physics_shape *out) {
    return ph_table_next(&w->shape_table, cursor, out);
}

/* ---- Joints ---------------------------------------------------------------------- */

fx_physics_status fx_physics_joint_create(fx_physics_world *w, const fx_physics_joint_def *def, fx_physics_joint *out) {
    if (def->type > FX_PHYSICS_JOINT_WHEEL) return FX_PHYSICS_INVALID_ARGUMENT;
    bool mouse = def->type == FX_PHYSICS_JOINT_MOUSE;
    fx_physics_body ha = def->body_a, hb = mouse ? def->body_a : def->body_b;
    if (!body_of(w, ha) || !body_of(w, hb)) return FX_PHYSICS_NO_SUCH_BODY;
    if (!mouse && ha == hb) return FX_PHYSICS_SAME_BODY;
    joint made;
    joint_init(&made, def, body_of(w, ha), body_of(w, hb));
    if (!made.collide_connected && !count_map_add(&w->no_collide, body_pair_key(ph_index(ha), ph_index(hb))))
        return FX_PHYSICS_OUT_OF_MEMORY;
    uint64_t h;
    if (!ph_table_add(&w->joint_table, (void **)&w->joints, &w->joints_capacity, sizeof *w->joints, &h)) {
        if (!made.collide_connected) count_map_drop(&w->no_collide, body_pair_key(ph_index(ha), ph_index(hb)));
        return FX_PHYSICS_OUT_OF_MEMORY;
    }
    w->joints[ph_index(h)] = made;
    body_wake(body_at(w, ph_index(ha)));
    body_wake(body_at(w, ph_index(hb)));
    if (out) *out = h;
    return FX_PHYSICS_OK;
}

static joint *joint_of(const fx_physics_world *w, fx_physics_joint h) {
    return ph_alive(&w->joint_table, h) ? &w->joints[ph_index(h)] : NULL;
}

void fx_physics_joint_destroy(fx_physics_world *w, fx_physics_joint h) {
    joint *j = joint_of(w, h);
    if (!j) return;
    joint gone = *j;
    ph_table_remove(&w->joint_table, h);
    if (!gone.collide_connected) count_map_drop(&w->no_collide, body_pair_key(ph_index(gone.body_a), ph_index(gone.body_b)));
    body_wake(body_at(w, ph_index(gone.body_a)));
    body_wake(body_at(w, ph_index(gone.body_b)));
}

bool fx_physics_joint_next(const fx_physics_world *w, size_t *cursor, fx_physics_joint *out) {
    return ph_table_next(&w->joint_table, cursor, out);
}

bool fx_physics_joint_exists(const fx_physics_world *w, fx_physics_joint h) { return joint_of(w, h) != NULL; }

fx_physics_joint_type fx_physics_joint_get_type(const fx_physics_world *w, fx_physics_joint h) {
    joint *j = joint_of(w, h);
    return j ? (fx_physics_joint_type)j->type : FX_PHYSICS_JOINT_DISTANCE;
}

void fx_physics_joint_bodies(const fx_physics_world *w, fx_physics_joint h, fx_physics_body *a, fx_physics_body *b) {
    joint *j = joint_of(w, h);
    if (a) *a = j ? j->body_a : 0;
    if (b) *b = j ? j->body_b : 0;
}

uint64_t fx_physics_joint_user_data(const fx_physics_world *w, fx_physics_joint h) {
    joint *j = joint_of(w, h);
    return j ? j->user_data : 0;
}

void fx_physics_joint_anchors(fx_physics_world *w, fx_physics_joint h, fx_physics_vec2 *a, fx_physics_vec2 *b) {
    joint *j = joint_of(w, h);
    if (!j) return;
    vec2 on_b = xf_apply(body_at(w, ph_index(j->body_b))->transform, j->local_anchor_b);
    vec2 on_a = j->type == FX_PHYSICS_JOINT_MOUSE ? j->target
                                                  : xf_apply(body_at(w, ph_index(j->body_a))->transform, j->local_anchor_a);
    if (a) *a = on_a;
    if (b) *b = on_b;
}

bool fx_physics_joint_reaction(const fx_physics_world *w, fx_physics_joint h, fx_physics_vec2 *force, float *torque) {
    joint *j = joint_of(w, h);
    if (!j) return false;
    vec2 f;
    float t;
    joint_reaction(j, w->inv_h, &f, &t);
    if (force) *force = f;
    if (torque) *torque = t;
    return true;
}

static joint *touch_joint(fx_physics_world *w, fx_physics_joint h) {
    joint *j = joint_of(w, h);
    if (!j) return NULL;
    body_wake(body_at(w, ph_index(j->body_a)));
    body_wake(body_at(w, ph_index(j->body_b)));
    return j;
}

void fx_physics_joint_set_target(fx_physics_world *w, fx_physics_joint h, fx_physics_vec2 target) {
    joint *j = touch_joint(w, h);
    if (j) j->target = target;
}

void fx_physics_joint_set_motor(fx_physics_world *w, fx_physics_joint h, bool on, float speed, float max_motor) {
    joint *j = touch_joint(w, h);
    if (!j) return;
    j->has_motor = on;
    j->motor_speed = speed;
    j->max_motor = max_motor;
}

void fx_physics_joint_set_spring(fx_physics_world *w, fx_physics_joint h, bool on, fx_physics_spring spring) {
    joint *j = touch_joint(w, h);
    if (!j) return;
    j->has_spring = on || j->type == FX_PHYSICS_JOINT_MOUSE;
    j->spring = spring;
}

void fx_physics_joint_set_limit(fx_physics_world *w, fx_physics_joint h, bool on, float lower, float upper) {
    joint *j = touch_joint(w, h);
    if (!j) return;
    j->has_limit = on;
    j->lower = lower;
    j->upper = upper;
}

void fx_physics_joint_set_length(fx_physics_world *w, fx_physics_joint h, float length) {
    joint *j = touch_joint(w, h);
    if (j) j->length = length;
}

/* ---- Exceptions ------------------------------------------------------------------- */

fx_physics_status fx_physics_collision_exception_add(fx_physics_world *w, fx_physics_body a, fx_physics_body b) {
    if (!body_of(w, a) || !body_of(w, b)) return FX_PHYSICS_NO_SUCH_BODY;
    if (a == b) return FX_PHYSICS_SAME_BODY;
    if (!count_map_add(&w->exceptions, body_pair_key(ph_index(a), ph_index(b)))) return FX_PHYSICS_OUT_OF_MEMORY;
    body_wake(body_at(w, ph_index(a)));
    body_wake(body_at(w, ph_index(b)));
    return FX_PHYSICS_OK;
}

void fx_physics_collision_exception_remove(fx_physics_world *w, fx_physics_body a, fx_physics_body b) {
    if (!body_of(w, a) || !body_of(w, b)) return;
    uint64_t key = body_pair_key(ph_index(a), ph_index(b));
    if (!count_map_has(&w->exceptions, key)) return;
    count_map_drop(&w->exceptions, key);
    body_wake(body_at(w, ph_index(a)));
    body_wake(body_at(w, ph_index(b)));
}

bool fx_physics_collision_exception_has(const fx_physics_world *w, fx_physics_body a, fx_physics_body b) {
    if (!ph_alive(&w->body_table, a) || !ph_alive(&w->body_table, b)) return false;
    return count_map_has(&w->exceptions, body_pair_key(ph_index(a), ph_index(b)));
}

void fx_physics_body_destroy(fx_physics_world *w, fx_physics_body body) {
    fx_physics_body_data *doomed = body_of(w, body);
    if (!doomed) return;
    if (doomed->type != FX_PHYSICS_STATIC) w->movers_dirty = true;
    for (uint32_t i = 0; i < w->joint_table.count; i++) {
        if (!ph_slot_live(&w->joint_table, i)) continue;
        joint *j = &w->joints[i];
        if (j->body_a == body || j->body_b == body) fx_physics_joint_destroy(w, ph_handle_of(&w->joint_table, i));
    }
    uint32_t index = ph_index(body);
    for (uint32_t i = 0; w->exceptions.count && i < w->exceptions.capacity;) {
        uint64_t key = w->exceptions.keys[i];
        if (key != UINT64_MAX && ((uint32_t)(key >> 32) == index || (uint32_t)key == index)) {
            count_map_erase(&w->exceptions, key); /* what shifts into slot i is looked at next */
            continue;
        }
        i++;
    }
    fx_physics_shape next = doomed->first_shape;
    for (shape_entry *e = shape_of(w, next); e; e = shape_of(w, next)) {
        fx_physics_shape after = e->next;
        unenrol(w, ph_index(next), e);
        ph_table_remove(&w->shape_table, next);
        next = after;
    }
    ph_table_remove(&w->body_table, body);
}

/* ---- What a step reports ------------------------------------------------------------ */

const fx_physics_contact_event *fx_physics_begin_events(const fx_physics_world *w, size_t *count) {
    *count = w->begin_count;
    return w->begin_events;
}

const fx_physics_contact_event *fx_physics_end_events(const fx_physics_world *w, size_t *count) {
    *count = w->end_count;
    return w->end_events;
}

const fx_physics_hit_event *fx_physics_hit_events(const fx_physics_world *w, size_t *count) {
    *count = w->hit_count;
    return w->hit_events;
}
