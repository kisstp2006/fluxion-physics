/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* One step: which pairs are near (a sweep of the moving shapes, the level's
 * tree for the rest), where they touch, contacts and joints solved soft over
 * substeps and coloured across the cores, fast bodies swept back to where
 * they first touched, events, and islands put to sleep.
 *
 * Each phase that runs on many cores writes only what its own item owns -
 * a body, a pair's manifold, a contact of one colour - so the numbers are the
 * same on one core or on all of them. */
#include "fluxion_physics_internal.h"
#include "fluxion_jobs.h"

#define GRAIN_BODIES 512
#define GRAIN_PAIRS 256
#define GRAIN_CONTACTS 256
#define GRAIN_JOINTS 256

typedef struct step_ctx {
    fx_physics_world *w;
    float dt, h, inv_h;
    contact_step contact;
    softness contact_soft, static_soft;
    joint_step joint, joint_relax;
    float max_speed, max_turn, speculative, toi_target, toi_tolerance, graze, seam_depth;
} step_ctx;

static void run(struct fx_jobs_jobs *jobs, size_t count, size_t grain, fx_jobs_range_fn fn, void *context) {
    if (count == 0) return;
    if (!jobs || count <= grain || fx_jobs_worker_count(jobs) == 0) fn(context, 0, count);
    else fx_jobs_for_each(jobs, count, grain, fn, context);
}

/* ---- Bodies -------------------------------------------------------------------- */

static void begin_step(void *context, size_t begin, size_t end) {
    const step_ctx *ctx = context;
    fx_physics_world *w = ctx->w;
    for (size_t i = begin; i < end; i++) {
        fx_physics_body_data *b = body_at(w, w->movers.items[i]);
        if (b->type != FX_PHYSICS_DYNAMIC) continue;
        bool pushed = b->linear_velocity.x != 0 || b->linear_velocity.y != 0 || b->angular_velocity != 0 ||
                      b->force.x != 0 || b->force.y != 0 || b->torque != 0;
        if (!b->awake && (pushed || !b->allow_sleep || !w->settings.enable_sleep)) body_wake(b);
        w->starts[w->movers.items[i]].center = b->center;
        w->starts[w->movers.items[i]].angle = b->angle;
    }
}

static void integrate_velocities(void *context, size_t begin, size_t end) {
    const step_ctx *ctx = context;
    fx_physics_world *w = ctx->w;
    float h = ctx->h;
    for (size_t i = begin; i < end; i++) {
        fx_physics_body_data *b = body_at(w, w->movers.items[i]);
        if (b->type != FX_PHYSICS_DYNAMIC || !b->awake) continue;
        vec2 acceleration = v2_mul_add(v2_scale(w->gravity, b->gravity_scale), b->force, b->inv_mass);
        b->linear_velocity = v2_mul_add(b->linear_velocity, acceleration, h);
        b->angular_velocity += h * b->inv_inertia * b->torque;
        b->linear_velocity = v2_scale(b->linear_velocity, 1 / (1 + h * b->linear_damping));
        b->angular_velocity *= 1 / (1 + h * b->angular_damping);
        float turn = h * b->angular_velocity;
        if (ph_abs(turn) > ctx->max_turn) b->angular_velocity *= ctx->max_turn / ph_abs(turn);
        float speed_sq = v2_len_sq(b->linear_velocity);
        if (speed_sq > ctx->max_speed * ctx->max_speed)
            b->linear_velocity = v2_scale(b->linear_velocity, ctx->max_speed / ph_sqrt(speed_sq));
    }
}

static void integrate_positions(void *context, size_t begin, size_t end) {
    const step_ctx *ctx = context;
    fx_physics_world *w = ctx->w;
    for (size_t i = begin; i < end; i++) {
        fx_physics_body_data *b = body_at(w, w->movers.items[i]);
        b->teleported = false;
        if (!b->awake) continue;
        b->center = v2_mul_add(b->center, b->linear_velocity, ctx->h);
        b->angle += ctx->h * b->angular_velocity;
        body_sync_transform(b);
    }
}

static void clear_forces(void *context, size_t begin, size_t end) {
    const step_ctx *ctx = context;
    for (size_t i = begin; i < end; i++) {
        fx_physics_body_data *b = body_at(ctx->w, ctx->w->movers.items[i]);
        b->force = v2(0, 0);
        b->torque = 0;
    }
}

static void update_aabbs(void *context, size_t begin, size_t end) {
    const step_ctx *ctx = context;
    fx_physics_world *w = ctx->w;
    for (size_t i = begin; i < end; i++) {
        uint32_t index = w->sweep_order.items[i];
        const shape_entry *e = shape_at(w, index);
        const fx_physics_body_data *b = body_at(w, e->body_index);
        if (!b->awake) continue;
        aabb box = geometry_aabb(&e->def.geometry, b->transform);
        w->aabbs[index] = b->stopped_short ? aabb_grow(box, ctx->speculative) : box;
    }
}

static bool refresh_movers(fx_physics_world *w) {
    if (!w->movers_dirty) return true;
    w->movers.count = 0;
    for (uint32_t i = 0; i < w->body_table.count; i++)
        if (ph_slot_live(&w->body_table, i) && w->bodies[i].type != FX_PHYSICS_STATIC && !u32_push(&w->movers, i))
            return false;
    w->movers_dirty = false;
    return true;
}

static void wake_driven_joints(fx_physics_world *w) {
    float slop = world_slop(w);
    for (uint32_t i = 0; i < w->joint_table.count; i++) {
        if (!ph_slot_live(&w->joint_table, i)) continue;
        const joint *j = &w->joints[i];
        fx_physics_body_data *a = body_at(w, ph_index(j->body_a)), *b = body_at(w, ph_index(j->body_b));
        if (a->awake && b->awake) continue;
        if (!joint_driven(j, b, slop)) continue;
        body_wake(a);
        body_wake(b);
    }
}

/* ---- Which pairs may touch ------------------------------------------------------------ */

/* A sensor and something that is not dynamic: watched even when neither moves. */
static bool watched(const shape_entry *ea, const shape_entry *eb, const fx_physics_body_data *ba,
                    const fx_physics_body_data *bb) {
    if (!ea->def.sensor && !eb->def.sensor) return false;
    return ba->type != FX_PHYSICS_DYNAMIC || bb->type != FX_PHYSICS_DYNAMIC;
}

PH_FN bool may_touch(fx_physics_world *w, const shape_entry *ea, const shape_entry *eb, const fx_physics_body_data *ba,
               const fx_physics_body_data *bb) {
    if (ea->body_index == eb->body_index) return false;
    bool sensing = ea->def.sensor || eb->def.sensor;
    if (ba->type != FX_PHYSICS_DYNAMIC && bb->type != FX_PHYSICS_DYNAMIC && !sensing) return false;
    bool either = sensing || w->settings.filter_rule == FX_PHYSICS_FILTER_EITHER;
    bool filtered = either ? filter_senses(ea->def.filter, eb->def.filter)
                           : filter_collides(ea->def.filter, eb->def.filter);
    if (!filtered) return false;
    if (w->no_collide.count != 0 || w->exceptions.count != 0) {
        uint64_t key = body_pair_key(ea->body_index, eb->body_index);
        if (count_map_has(&w->no_collide, key) || count_map_has(&w->exceptions, key)) return false;
    }
    return true;
}

static bool accept_pair(fx_physics_world *w, uint32_t a, uint32_t b) {
    const shape_entry *ea = shape_at(w, a), *eb = shape_at(w, b);
    const fx_physics_body_data *ba = body_at(w, ea->body_index), *bb = body_at(w, eb->body_index);
    if (!body_is_active(ba) && !body_is_active(bb) && !watched(ea, eb, ba, bb)) return false;
    return may_touch(w, ea, eb, ba, bb);
}

static bool push_pair(fx_physics_world *w, uint32_t a, uint32_t b) {
    if (w->pair_count == w->pairs_capacity && !PH_RESERVE(w->pairs, w->pairs_capacity, (size_t)w->pair_count + 1))
        return false;
    pair p = { a < b ? a : b, a < b ? b : a };
    w->pairs[w->pair_count++] = p;
    return true;
}

/* A pair the sweep found, kept if it may touch; false only out of memory. */
static bool sweep_pair(void *context, uint32_t a, uint32_t b) {
    fx_physics_world *w = context;
    return !accept_pair(w, a, b) || push_pair(w, a, b);
}

static bool sweep_pairs(fx_physics_world *w) {
    uint32_t n = w->sweep_order.count;
    if (!PH_RESERVE(w->sweep_boxes, w->sweep_boxes_capacity, n)) return false;
    for (uint32_t i = 0; i < n; i++) w->sweep_boxes[i] = w->aabbs[w->sweep_order.items[i]];
    w->sweep_bodies_stale = true;
    return sweep_sort_pairs(w->sweep_order.items, w->sweep_boxes, n, sweep_pair, w);
}

/* ---- The level's seams ------------------------------------------------------------- */

#define NEAR_MAX 64

typedef struct near_set {
    fx_physics_world *w;
    uint32_t self_index;
    fx_physics_filter filter;
    uint32_t shapes[NEAR_MAX];
    uint32_t count;
} near_set;

static bool near_visit(void *context, uint32_t index) {
    near_set *n = context;
    if (index == n->self_index) return true;
    const shape_entry *e = shape_at(n->w, index);
    if (e->def.sensor || e->def.geometry.type != FX_PHYSICS_POLYGON) return true;
    fx_physics_filter f = e->def.filter;
    if (f.category != n->filter.category || f.mask != n->filter.mask || f.group != n->filter.group) return true;
    n->shapes[n->count++] = index;
    return n->count < NEAR_MAX;
}

/* The stretch of a -> b inside a polygon, as fractions along it. */
static bool stretch_inside(const polygon *poly, vec2 a, vec2 b, float out[2]) {
    vec2 d = v2_sub(b, a);
    float lo = 0, hi = 1;
    for (uint32_t i = 0; i < poly->count; i++) {
        float room = v2_dot(poly->normals[i], v2_sub(poly->vertices[i], a));
        float rate = v2_dot(poly->normals[i], d);
        if (rate == 0) {
            if (room < 0) return false;
        } else if (rate > 0) {
            hi = ph_min(hi, room / rate);
        } else {
            lo = ph_max(lo, room / rate);
        }
        if (lo > hi) return false;
    }
    out[0] = lo;
    out[1] = hi;
    return true;
}

static bool near_covers(const near_set *n, vec2 a, vec2 b) {
    float stretches[NEAR_MAX][2];
    uint32_t count = 0;
    for (uint32_t i = 0; i < n->count; i++) {
        const shape_entry *e = shape_at(n->w, n->shapes[i]);
        xform xf = body_at(n->w, e->body_index)->transform;
        float s[2];
        if (!stretch_inside(&e->def.geometry.polygon, xf_unapply(xf, a), xf_unapply(xf, b), s)) continue;
        uint32_t j = count++;
        for (; j > 0 && s[0] < stretches[j - 1][0]; j--) {
            stretches[j][0] = stretches[j - 1][0];
            stretches[j][1] = stretches[j - 1][1];
        }
        stretches[j][0] = s[0];
        stretches[j][1] = s[1];
    }
    const float hair = 1e-3f;
    float reached = 0;
    for (uint32_t i = 0; i < count; i++) {
        if (stretches[i][0] > reached + hair) return false;
        reached = ph_max(reached, stretches[i][1]);
    }
    return reached >= 1 - hair;
}

/* Which of a level polygon's edges its neighbours cover: a seam, not a face
 * to be pushed out of. */
static void cover_edges(fx_physics_world *w, uint32_t index) {
    shape_entry *e = shape_at(w, index);
    e->hidden_known = true;
    e->hidden = 0;
    if (e->def.sensor || e->def.geometry.type != FX_PHYSICS_POLYGON) return;
    const polygon *poly = &e->def.geometry.polygon;
    xform xf = body_at(w, e->body_index)->transform;
    float reach = world_slop(w);
    near_set n;
    n.w = w;
    n.self_index = index;
    n.filter = e->def.filter;
    n.count = 0;
    tree_query(&w->level, aabb_grow(geometry_aabb(&e->def.geometry, xf), 2 * reach), near_visit, &n);
    if (n.count == 0) return;
    for (uint32_t i = 0; i < poly->count; i++) {
        vec2 v0 = xf_apply(xf, poly->vertices[i]);
        vec2 v1 = xf_apply(xf, poly->vertices[ph_next(i, poly->count)]);
        vec2 out = v2_scale(rotate(xf.q, poly->normals[i]), reach);
        vec2 along_ = v2_sub(v1, v0);
        float length = v2_len(along_);
        vec2 in = length > 2 * reach ? v2_scale(along_, reach / length) : v2_scale(along_, 0.5f);
        if (near_covers(&n, v2_add(v2_add(v0, in), out), v2_add(v2_sub(v1, in), out))) e->hidden |= (hidden_edges)(1u << i);
    }
}

static bool forget_visit(void *context, uint32_t index) {
    shape_at(context, index)->hidden_known = false;
    return true;
}

PH_FN void forget_cover_near(fx_physics_world *w, aabb box) {
    tree_query(&w->level, aabb_grow(box, 2 * world_slop(w)), forget_visit, w);
}

static bool refit_moved_level(fx_physics_world *w) {
    for (uint32_t i = 0; i < w->body_table.count; i++) {
        if (!ph_slot_live(&w->body_table, i)) continue;
        fx_physics_body_data *b = &w->bodies[i];
        if (b->type != FX_PHYSICS_STATIC || !b->teleported) continue;
        if (!u32_push(&w->moved_level, i)) return false;
        for (shape_entry *e = shape_of(w, b->first_shape); e; e = shape_of(w, e->next)) {
            aabb box = geometry_aabb(&e->def.geometry, b->transform);
            forget_cover_near(w, w->level.nodes[e->proxy].box);
            if (!tree_move(&w->level, e->proxy, box)) return false;
            forget_cover_near(w, box);
        }
    }
    return true;
}

typedef struct level_visitor { fx_physics_world *w; uint32_t shape; bool failed; } level_visitor;

static bool level_visit(void *context, uint32_t level_shape) {
    level_visitor *v = context;
    if (!accept_pair(v->w, v->shape, level_shape)) return true;
    if (!shape_at(v->w, level_shape)->hidden_known) cover_edges(v->w, level_shape);
    if (!push_pair(v->w, v->shape, level_shape)) {
        v->failed = true;
        return false;
    }
    return true;
}

static bool find_level_pairs(fx_physics_world *w) {
    if (w->level.root == PH_NULL_NODE) return true;
    level_visitor v = { w, 0, false };
    for (uint32_t i = 0; i < w->sweep_order.count; i++) {
        uint32_t index = w->sweep_order.items[i];
        const fx_physics_body_data *b = body_at(w, shape_at(w, index)->body_index);
        bool asks = b->type == FX_PHYSICS_DYNAMIC ? b->awake : b->type == FX_PHYSICS_KINEMATIC;
        if (!asks) continue;
        v.shape = index;
        tree_query(&w->level, w->aabbs[index], level_visit, &v);
        if (v.failed) return false;
    }
    return true;
}

static void narrow_phase(void *context, size_t begin, size_t end) {
    const step_ctx *ctx = context;
    fx_physics_world *w = ctx->w;
    for (size_t i = begin; i < end; i++) {
        const shape_entry *ea = shape_at(w, w->pairs[i].a), *eb = shape_at(w, w->pairs[i].b);
        const fx_physics_body_data *ba = body_at(w, ea->body_index), *bb = body_at(w, eb->body_index);
        float margin = ba->stopped_short || bb->stopped_short ? ctx->speculative : 0;
        seams s = { ea->hidden, eb->hidden, ctx->seam_depth };
        w->manifolds[i] = manifold_of(&ea->def.geometry, ba->transform, &eb->def.geometry, bb->transform, margin, s);
    }
}

/* ---- Contacts ----------------------------------------------------------------------- */

static bool holds_one_way(const manifold *m, const shape_entry *ea, const shape_entry *eb, const fx_physics_body_data *ba,
                          const fx_physics_body_data *bb) {
    const float eps = 1e-5f;
    if (ea->def.one_way && v2_dot(m->normal, rotate(ba->transform.q, ea->def.one_way_direction)) > -eps) return false;
    if (eb->def.one_way && v2_dot(v2_neg(m->normal), rotate(bb->transform.q, eb->def.one_way_direction)) > -eps)
        return false;
    return true;
}

static bool any_asleep(fx_physics_world *w) {
    for (uint32_t i = 0; i < w->movers.count; i++)
        if (!body_at(w, w->movers.items[i])->awake) return true;
    return false;
}

/* A sleeping pair still touching: carried over rather than lost. */
static bool keeps_sleeping(fx_physics_world *w, const pair_key *key, const stored *s) {
    const fx_physics_body_data *ba = body_of(w, s->body_a), *bb = body_of(w, s->body_b);
    if (!ba || !bb) return false;
    if (body_is_active(ba) || body_is_active(bb)) return false;
    if (ba->teleported || bb->teleported) return false;
    const shape_entry *ea = shape_of(w, key->a), *eb = shape_of(w, key->b);
    if (!ea || !eb) return false;
    return may_touch(w, ea, eb, ba, bb);
}

static bool push_link(fx_physics_world *w, uint32_t a, uint32_t b) {
    if (w->link_count == w->links_capacity && !PH_RESERVE(w->links, w->links_capacity, (size_t)w->link_count + 1))
        return false;
    link l = { a, b, body_at(w, a)->type, body_at(w, b)->type };
    w->links[w->link_count++] = l;
    return true;
}

static bool gather_contacts(fx_physics_world *w) {
    contact_map_clear(&w->contacts);
    contact_map_clear(&w->one_way_off);
    w->link_count = 0;
    w->seed_count = 0;
    for (uint32_t i = 0; i < w->pair_count; i++) {
        const manifold *m = &w->manifolds[i];
        if (m->count == 0) continue;
        pair p = w->pairs[i];
        const shape_entry *ea = shape_at(w, p.a), *eb = shape_at(w, p.b);
        pair_key key = { ph_handle_of(&w->shape_table, p.a), ph_handle_of(&w->shape_table, p.b) };
        bool sensor = ea->def.sensor || eb->def.sensor;
        const fx_physics_body_data *ba = body_at(w, ea->body_index), *bb = body_at(w, eb->body_index);
        stored st;
        memset(&st, 0, sizeof st);
        st.body_a = ea->body;
        st.body_b = eb->body;
        st.sensor = sensor;
        if (!sensor && (ea->def.one_way || eb->def.one_way)) {
            bool held = contact_map_has(&w->previous, key) ||
                        (!contact_map_has(&w->one_way_before, key) && holds_one_way(m, ea, eb, ba, bb));
            if (!held) {
                if (!contact_map_put(&w->one_way_off, key, &st)) return false;
                continue;
            }
        }
        if (!contact_map_put(&w->contacts, key, &st)) return false;
        if (sensor) continue;
        if (!push_link(w, ea->body_index, eb->body_index)) return false;
        if (w->seed_count == w->seeds_capacity && !PH_RESERVE(w->seeds, w->seeds_capacity, (size_t)w->seed_count + 1))
            return false;
        contact_seed *s = &w->seeds[w->seed_count++];
        const stored *last = contact_map_get(&w->previous, key);
        const fx_physics_material *ma = &ea->def.material, *mb = &eb->def.material;
        s->key = key;
        s->pair = i;
        s->body_a = ea->body_index;
        s->body_b = eb->body_index;
        s->inv_mass_a = ba->inv_mass;
        s->inv_mass_b = bb->inv_mass;
        s->friction = mix_of(w->settings.friction_mix, ma->friction, mb->friction);
        s->restitution = mix_of(w->settings.restitution_mix, ma->restitution, mb->restitution);
        float rolling = ph_max(ma->rolling_resistance, mb->rolling_resistance);
        s->rolling = rolling > 0 ? rolling * ph_max(geometry_round(&ea->def.geometry), geometry_round(&eb->def.geometry)) : 0;
        s->tangent_speed = ma->tangent_speed + mb->tangent_speed;
        s->warm = last != NULL;
        if (last) {
            s->impulses[0] = last->impulses[0];
            s->impulses[1] = last->impulses[1];
            s->rolling_impulse = last->rolling;
        }
    }
    if (!any_asleep(w)) return true;
    for (uint32_t i = 0; i < w->one_way_before.capacity; i++) {
        const pair_key *key = &w->one_way_before.keys[i];
        if (key->a == 0) continue;
        if (!keeps_sleeping(w, key, &w->one_way_before.values[i])) continue;
        if (contact_map_has(&w->one_way_off, *key)) continue;
        if (!contact_map_put(&w->one_way_off, *key, &w->one_way_before.values[i])) return false;
    }
    for (uint32_t i = 0; i < w->previous.capacity; i++) {
        const pair_key *key = &w->previous.keys[i];
        if (key->a == 0) continue;
        const stored *s = &w->previous.values[i];
        if (!keeps_sleeping(w, key, s)) continue;
        if (contact_map_has(&w->contacts, *key)) continue;
        if (!contact_map_put(&w->contacts, *key, s)) return false;
        if (s->sensor) continue;
        if (!push_link(w, ph_index(s->body_a), ph_index(s->body_b))) return false;
    }
    return true;
}

static void prepare_contacts(void *context, size_t begin, size_t end) {
    const step_ctx *ctx = context;
    fx_physics_world *w = ctx->w;
    for (size_t i = begin; i < end; i++) {
        const contact_seed *s = &w->seeds[i];
        contact_prepare(&w->constraints[w->contact_colours.slot[i]], s, &w->manifolds[s->pair], body_at(w, s->body_a),
                        body_at(w, s->body_b), ctx->contact_soft, ctx->static_soft);
    }
}

/* ---- Joints --------------------------------------------------------------------------- */

static bool gather_joints(fx_physics_world *w) {
    w->ref_count = 0;
    for (uint32_t i = 0; i < w->joint_table.count; i++) {
        if (!ph_slot_live(&w->joint_table, i)) continue;
        joint *j = &w->joints[i];
        uint32_t ia = ph_index(j->body_a), ib = ph_index(j->body_b);
        const fx_physics_body_data *a = body_at(w, ia), *b = body_at(w, ib);
        j->m = joint_masses(j, a, b);
        if (j->m.ma == 0 && j->m.mb == 0) continue;
        if (!body_is_active(a) && !body_is_active(b)) continue;
        if (w->ref_count == w->refs_capacity && !PH_RESERVE(w->refs, w->refs_capacity, (size_t)w->ref_count + 1))
            return false;
        joint_ref r = { i, ia, ib, j->m.ma, j->m.mb };
        w->refs[w->ref_count++] = r;
    }
    return true;
}

static void prepare_joints(void *context, size_t begin, size_t end) {
    const step_ctx *ctx = context;
    fx_physics_world *w = ctx->w;
    for (size_t i = begin; i < end; i++) {
        const joint_ref *r = &w->sorted_refs[i];
        joint_prepare(&w->joints[r->joint], body_at(w, r->body_a), body_at(w, r->body_b), &ctx->joint);
    }
}

/* ---- Solving, a colour at a time ----------------------------------------------------- */

typedef enum pass { PASS_WARM, PASS_SOLVE, PASS_RELAX, PASS_RESTITUTE } pass;

typedef struct colour_run {
    const step_ctx *ctx;
    uint32_t first;
} colour_run;

/* Part of a colour, one pass. Inlined with `what` a constant into a runner
 * of its own per pass, so the loop never asks which pass it is. */
PH_INLINE static inline void contacts(const colour_run *r, size_t begin, size_t end, pass what) {
    fx_physics_world *w = r->ctx->w;
    float threshold = w->settings.restitution_threshold * w->settings.units_per_metre;
    for (size_t i = r->first + begin; i < r->first + end; i++) {
        constraint *c = &w->constraints[i];
        fx_physics_body_data *a = body_at(w, c->body_a), *b = body_at(w, c->body_b);
        if (what == PASS_WARM) contact_warm_start(c, a, b);
        else if (what == PASS_RESTITUTE) contact_restitute(c, a, b, threshold);
        else contact_solve(c, a, b, r->ctx->contact, what == PASS_RELAX);
    }
}

PH_INLINE static inline void joints(const colour_run *r, size_t begin, size_t end, pass what) {
    fx_physics_world *w = r->ctx->w;
    const joint_step *js = what == PASS_RELAX ? &r->ctx->joint_relax : &r->ctx->joint;
    for (size_t i = r->first + begin; i < r->first + end; i++) {
        const joint_ref *ref = &w->sorted_refs[i];
        joint *j = &w->joints[ref->joint];
        fx_physics_body_data *a = body_at(w, ref->body_a), *b = body_at(w, ref->body_b);
        if (what == PASS_WARM) joint_warm_start(j, a, b);
        else joint_solve(j, a, b, js);
    }
}

#define RUNNER(name, of, what)     static void name(void *r, size_t begin, size_t end) { of(r, begin, end, what); }
RUNNER(contacts_warm, contacts, PASS_WARM)
RUNNER(contacts_solve, contacts, PASS_SOLVE)
RUNNER(contacts_relax, contacts, PASS_RELAX)
RUNNER(contacts_restitute, contacts, PASS_RESTITUTE)
RUNNER(joints_warm, joints, PASS_WARM)
RUNNER(joints_solve, joints, PASS_SOLVE)
RUNNER(joints_relax, joints, PASS_RELAX)
#undef RUNNER

static void by_colour(struct fx_jobs_jobs *jobs, const step_ctx *ctx, const colouring *colours, fx_jobs_range_fn fn,
                      size_t grain) {
    for (int c = 0; c <= PH_MAX_COLOURS; c++) {
        colour_run r = { ctx, colours->offsets[c] };
        size_t count = colours->offsets[c + 1] - colours->offsets[c];
        if (c == PH_OVERFLOW) {
            if (count) fn(&r, 0, count);
        } else {
            run(jobs, count, grain, fn, &r);
        }
    }
}

static void all_joints_then_contacts(fx_physics_world *w, struct fx_jobs_jobs *jobs, const step_ctx *ctx,
                                     fx_jobs_range_fn joints_fn, fx_jobs_range_fn contacts_fn) {
    by_colour(jobs, ctx, &w->joint_colours, joints_fn, GRAIN_JOINTS);
    by_colour(jobs, ctx, &w->contact_colours, contacts_fn, GRAIN_CONTACTS);
}

/* ---- Fast bodies ------------------------------------------------------------------------ */

typedef struct sweeper {
    fx_physics_world *w;
    const step_ctx *ctx;
    const fx_physics_body_data *body;
    sweep path;
    const shape_entry *entry;
    fx_physics_shape entry_handle;
    float fraction;
    bool has_into;
    vec2 into;
} sweeper;

static bool let_through(const sweeper *s, fx_physics_shape other) {
    fx_physics_shape mine = s->entry_handle;
    pair_key key = ph_index(mine) < ph_index(other) ? (pair_key){ mine, other } : (pair_key){ other, mine };
    return contact_map_has(&s->w->one_way_off, key);
}

static bool holds_at(const sweeper *s, float t, const shape_entry *other, const fx_physics_body_data *other_body) {
    const float eps = 1e-5f;
    xform here = sweep_at(&s->path, t);
    vec2 normal = separation_of(&s->entry->def.geometry, here, &other->def.geometry, other_body->transform).normal;
    if (other->def.one_way &&
        v2_dot(v2_neg(normal), rotate(other_body->transform.q, other->def.one_way_direction)) > -eps)
        return false;
    if (s->entry->def.one_way && v2_dot(normal, rotate(here.q, s->entry->def.one_way_direction)) > -eps) return false;
    return true;
}

static void pressed_in(sweeper *s, const geometry *inner, const geometry *og, xform xo, float t) {
    s->fraction = t;
    s->into = separation_of(inner, sweep_at(&s->path, t), og, xo).normal;
    s->has_into = true;
}

static bool counts(const sweeper *s, const geometry *g, const geometry *og, xform xo, float t) {
    geometry core = geometry_core(g);
    if (time_of_impact(&core, &s->path, og, xo, 1, s->ctx->toi_target, s->ctx->toi_tolerance).kind != IMPACT_MISS)
        return true;
    return sinks_past(g, &s->path, og, xo, t, s->ctx->graze);
}

static void consider(sweeper *s, const shape_entry *other, fx_physics_shape other_handle) {
    if (other->def.sensor) return;
    fx_physics_world *w = s->w;
    const step_ctx *ctx = s->ctx;
    const fx_physics_body_data *other_body = body_at(w, other->body_index);
    if (!may_touch(w, s->entry, other, s->body, other_body)) return;
    bool one_way = s->entry->def.one_way || other->def.one_way;
    if (one_way && let_through(s, other_handle)) return;
    const geometry *g = &s->entry->def.geometry, *og = &other->def.geometry;
    xform xo = other_body->transform;
    impact hit = time_of_impact(g, &s->path, og, xo, s->fraction, ctx->toi_target, ctx->toi_tolerance);
    if (hit.kind == IMPACT_HIT) {
        if (counts(s, g, og, xo, hit.t) && (!one_way || holds_at(s, hit.t, other, other_body))) {
            s->fraction = hit.t;
            s->has_into = false;
        }
        return;
    }
    if (hit.kind == IMPACT_MISS) return;
    /* Touching at the start: what matters is the core going further in. */
    geometry core = geometry_core(g);
    impact deeper = time_of_impact(&core, &s->path, og, xo, s->fraction, ctx->toi_target, ctx->toi_tolerance);
    if (deeper.kind == IMPACT_HIT) {
        pressed_in(s, &core, og, xo, deeper.t);
    } else if (deeper.kind == IMPACT_TOUCHING) {
        geometry centre = fx_physics_circle_geometry(geometry_centroid(g), 0);
        impact middle = time_of_impact(&centre, &s->path, og, xo, s->fraction, 0, ctx->toi_tolerance);
        if (middle.kind == IMPACT_HIT) pressed_in(s, &centre, og, xo, middle.t);
    }
}

static bool sweep_visit_level(void *context, uint32_t level_shape) {
    sweeper *s = context;
    consider(s, shape_at(s->w, level_shape), ph_handle_of(&s->w->shape_table, level_shape));
    return true;
}

static void sweep_body(fx_physics_world *w, uint32_t index, fx_physics_body_data *b, const step_ctx *ctx) {
    vec2 center0 = w->starts[index].center;
    float angle0 = w->starts[index].angle;
    float moved = v2_dist(b->center, center0) + ph_abs(b->angle - angle0) * b->extent;
    if (moved <= 0.5f * b->min_extent) return;
    sweeper s;
    memset(&s, 0, sizeof s);
    s.w = w;
    s.ctx = ctx;
    s.body = b;
    s.path.local_center = b->local_center;
    s.path.c0 = center0;
    s.path.a0 = angle0;
    s.path.c1 = b->center;
    s.path.a1 = b->angle;
    s.fraction = 1;
    for (fx_physics_shape cursor = b->first_shape; ph_alive(&w->shape_table, cursor);) {
        const shape_entry *e = shape_at(w, ph_index(cursor));
        fx_physics_shape after = e->next;
        if (!e->def.sensor) {
            s.entry = e;
            s.entry_handle = cursor;
            float reach = geometry_reach(&e->def.geometry, b->local_center);
            aabb box = { v2_sub(v2_min(center0, b->center), v2_splat(reach)),
                         v2_add(v2_max(center0, b->center), v2_splat(reach)) };
            tree_query(&w->level, box, sweep_visit_level, &s);
            if (b->bullet) {
                for (uint32_t k = 0; k < w->movers.count; k++) {
                    uint32_t other_index = w->movers.items[k];
                    if (other_index == index) continue;
                    const fx_physics_body_data *other = body_at(w, other_index);
                    if (other->type == FX_PHYSICS_DYNAMIC && other->bullet) continue;
                    if (!box_nears(other, box)) continue;
                    for (fx_physics_shape oc = other->first_shape; ph_alive(&w->shape_table, oc);) {
                        const shape_entry *oe = shape_at(w, ph_index(oc));
                        consider(&s, oe, oc);
                        oc = oe->next;
                    }
                }
            }
        }
        cursor = after;
    }
    if (s.fraction < 1) {
        float t = s.fraction;
        b->center = v2_lerp(center0, b->center, t);
        b->angle = angle0 + t * (b->angle - angle0);
        body_sync_transform(b);
        b->stopped_short = true;
        if (s.has_into) {
            float in_speed = v2_dot(b->linear_velocity, s.into);
            if (in_speed > 0) b->linear_velocity = v2_sub(b->linear_velocity, v2_scale(s.into, in_speed));
        }
    }
}

typedef struct sweep_run_ctx { const step_ctx *ctx; bool bullets; } sweep_run_ctx;

static void sweep_run(void *context, size_t begin, size_t end) {
    const sweep_run_ctx *r = context;
    fx_physics_world *w = r->ctx->w;
    for (size_t i = begin; i < end; i++) {
        uint32_t index = w->movers.items[i];
        fx_physics_body_data *b = body_at(w, index);
        if (b->type != FX_PHYSICS_DYNAMIC || b->bullet != r->bullets) continue;
        b->stopped_short = false;
        if (!b->awake || !w->settings.enable_continuous) continue;
        sweep_body(w, index, b, r->ctx);
    }
}

/* ---- After the solve ------------------------------------------------------------------- */

static bool push_event(fx_physics_contact_event **events, uint32_t *count, uint32_t *capacity, const pair_key *key,
                       const stored *s) {
    if (*count == *capacity && !ph_reserve((void **)events, capacity, (size_t)*count + 1, sizeof **events)) return false;
    fx_physics_contact_event e = { key->a, key->b, s->body_a, s->body_b, s->sensor };
    (*events)[(*count)++] = e;
    return true;
}

static bool remember_contacts(fx_physics_world *w) {
    uint32_t total = w->seed_count;
    float hit_threshold = w->settings.hit_event_threshold * w->settings.units_per_metre;
    w->hit_count = 0;
    for (uint32_t i = 0; i < total; i++) {
        const constraint *c = &w->constraints[i];
        stored *s = contact_map_get(&w->contacts, c->key);
        if (!s) continue;
        for (uint32_t k = 0; k < c->count; k++) {
            impulse imp = { c->points[k].id, c->points[k].normal_impulse, c->points[k].tangent_impulse };
            s->impulses[k] = imp;
        }
        s->rolling = c->rolling_impulse;
        const shape_entry *ea = shape_at(w, ph_index(c->key.a)), *eb = shape_at(w, ph_index(c->key.b));
        if (!ea->def.hit_events && !eb->def.hit_events) continue;
        int best = -1;
        float speed = hit_threshold;
        for (uint32_t k = 0; k < c->count; k++) {
            const point_constraint *p = &c->points[k];
            if (p->max_normal_impulse > 0 && -p->approach > speed) {
                speed = -p->approach;
                best = (int)k;
            }
        }
        if (best < 0) continue;
        if (w->hit_count == w->hit_capacity && !PH_RESERVE(w->hit_events, w->hit_capacity, (size_t)w->hit_count + 1))
            return false;
        fx_physics_hit_event *h = &w->hit_events[w->hit_count++];
        h->shape_a = c->key.a;
        h->shape_b = c->key.b;
        h->body_a = s->body_a;
        h->body_b = s->body_b;
        h->point = xf_apply(body_at(w, c->body_a)->transform, c->points[best].local_a);
        h->normal = c->normal;
        h->speed = speed;
    }
    w->begin_count = w->end_count = 0;
    for (uint32_t i = 0; i < w->contacts.capacity; i++) {
        const pair_key *key = &w->contacts.keys[i];
        if (key->a == 0 || contact_map_has(&w->previous, *key)) continue;
        if (!push_event(&w->begin_events, &w->begin_count, &w->begin_capacity, key, &w->contacts.values[i])) return false;
    }
    for (uint32_t i = 0; i < w->previous.capacity; i++) {
        const pair_key *key = &w->previous.keys[i];
        if (key->a == 0 || contact_map_has(&w->contacts, *key)) continue;
        const stored *s = &w->previous.values[i];
        if (!push_event(&w->end_events, &w->end_count, &w->end_capacity, key, s)) return false;
        if (!s->sensor) {
            fx_physics_body_data *a = body_of(w, s->body_a), *b = body_of(w, s->body_b);
            if (a) body_wake(a);
            if (b) body_wake(b);
        }
    }
    contact_map t = w->contacts;
    w->contacts = w->previous;
    w->previous = t;
    t = w->one_way_off;
    w->one_way_off = w->one_way_before;
    w->one_way_before = t;
    return true;
}

/* ---- Sleep -------------------------------------------------------------------------- */

static uint32_t find(uint32_t *parent, uint32_t x) {
    while (parent[x] != x) {
        parent[x] = parent[parent[x]];
        x = parent[x];
    }
    return x;
}

/* The lower slot becomes the root: which island is which does not depend on
 * the order the links come in. */
static void join(uint32_t *parent, uint32_t a, uint32_t b) {
    uint32_t ra = find(parent, a), rb = find(parent, b);
    if (ra == rb) return;
    if (ra < rb) parent[rb] = ra;
    else parent[ra] = rb;
}

static void rest_against(fx_physics_world *w, uint32_t *parent, float *rest, uint32_t a, uint32_t b) {
    const fx_physics_body_data *ba = body_at(w, a), *bb = body_at(w, b);
    uint32_t island;
    const fx_physics_body_data *kinematic;
    if (ba->type == FX_PHYSICS_KINEMATIC && bb->type == FX_PHYSICS_DYNAMIC) {
        island = b;
        kinematic = ba;
    } else if (bb->type == FX_PHYSICS_KINEMATIC && ba->type == FX_PHYSICS_DYNAMIC) {
        island = a;
        kinematic = bb;
    } else {
        return;
    }
    uint32_t root = find(parent, island);
    rest[root] = ph_min(rest[root], kinematic->sleep_time);
}

static bool update_sleep(fx_physics_world *w, float dt) {
    if (!w->settings.enable_sleep) return true;
    float threshold = w->settings.sleep_threshold * w->settings.units_per_metre;
    for (uint32_t i = 0; i < w->movers.count; i++) {
        fx_physics_body_data *b = body_at(w, w->movers.items[i]);
        if (!b->awake) continue;
        float speed = v2_len(b->linear_velocity) + b->extent * ph_abs(b->angular_velocity);
        if (!b->allow_sleep || speed > threshold) b->sleep_time = 0;
        else b->sleep_time += dt;
    }
    uint32_t slots = w->body_table.count;
    if (!PH_RESERVE(w->island_parent, w->island_capacity, slots) || !PH_RESERVE(w->island_rest, w->rest_capacity, slots))
        return false;
    uint32_t *parent = w->island_parent;
    float *rest = w->island_rest;
    for (uint32_t i = 0; i < slots; i++) {
        parent[i] = i;
        rest[i] = PH_INF;
    }
    for (uint32_t i = 0; i < w->link_count; i++) {
        const link *l = &w->links[i];
        if (l->type_a == FX_PHYSICS_DYNAMIC && l->type_b == FX_PHYSICS_DYNAMIC) join(parent, l->a, l->b);
    }
    for (uint32_t i = 0; i < w->joint_table.count; i++) {
        if (!ph_slot_live(&w->joint_table, i)) continue;
        uint32_t a = ph_index(w->joints[i].body_a), b = ph_index(w->joints[i].body_b);
        if (body_at(w, a)->type == FX_PHYSICS_DYNAMIC && body_at(w, b)->type == FX_PHYSICS_DYNAMIC) join(parent, a, b);
    }
    for (uint32_t i = 0; i < w->movers.count; i++) {
        uint32_t index = w->movers.items[i];
        const fx_physics_body_data *b = body_at(w, index);
        if (b->type != FX_PHYSICS_DYNAMIC) continue;
        uint32_t root = find(parent, index);
        rest[root] = ph_min(rest[root], b->sleep_time);
    }
    float slop = world_slop(w);
    for (uint32_t i = 0; i < w->link_count; i++) {
        const link *l = &w->links[i];
        if (l->type_a == FX_PHYSICS_KINEMATIC || l->type_b == FX_PHYSICS_KINEMATIC) rest_against(w, parent, rest, l->a, l->b);
    }
    for (uint32_t i = 0; i < w->joint_table.count; i++) {
        if (!ph_slot_live(&w->joint_table, i)) continue;
        const joint *j = &w->joints[i];
        rest_against(w, parent, rest, ph_index(j->body_a), ph_index(j->body_b));
        const fx_physics_body_data *b = body_at(w, ph_index(j->body_b));
        if (joint_driven(j, b, slop)) {
            uint32_t moved = b->type == FX_PHYSICS_DYNAMIC ? ph_index(j->body_b) : ph_index(j->body_a);
            rest[find(parent, moved)] = 0;
        }
    }
    for (uint32_t i = 0; i < w->movers.count; i++) {
        uint32_t index = w->movers.items[i];
        fx_physics_body_data *b = body_at(w, index);
        if (b->type != FX_PHYSICS_DYNAMIC) continue;
        if (rest[find(parent, index)] >= w->settings.time_to_sleep) {
            if (b->awake) {
                b->awake = false;
                b->sleep_time = PH_INF;
                b->linear_velocity = v2(0, 0);
                b->angular_velocity = 0;
                b->force = v2(0, 0);
                b->torque = 0;
            }
        } else if (!b->awake) {
            body_wake(b);
        }
    }
    return true;
}

/* ---- The step ------------------------------------------------------------------------- */

#define TRY(x)                                                                                                         \
    do {                                                                                                               \
        if (!(x)) return FX_PHYSICS_OUT_OF_MEMORY;                                                                     \
    } while (0)

fx_physics_status fx_physics_world_step(fx_physics_world *w, float dt, struct fx_jobs_jobs *jobs) {
    if (!(dt > 0)) return FX_PHYSICS_OK;
    const fx_physics_settings *set = &w->settings;
    float units = set->units_per_metre;
    uint32_t substeps = set->substeps > 1 ? set->substeps : 1;
    float h = dt / (float)substeps;
    float inv_h = 1 / h;
    float fastest = 0.25f * inv_h;
    float contact_hertz = ph_min(set->contact_hertz, fastest);
    float joint_hertz = ph_min(set->joint_hertz, fastest);
    float slop = set->linear_slop * units;

    step_ctx ctx;
    ctx.w = w;
    ctx.dt = dt;
    ctx.h = h;
    ctx.inv_h = inv_h;
    ctx.joint.dt = h;
    ctx.joint.inv_dt = inv_h;
    ctx.joint.stiffness = joint_hertz > 0 ? soft_of(joint_hertz, set->joint_damping_ratio, h) : soft_rigid();
    ctx.joint.slop = slop;
    ctx.joint.units_per_metre = units;
    ctx.joint_relax = ctx.joint;
    ctx.joint_relax.stiffness = soft_rigid();
    ctx.contact.inv_h = inv_h;
    ctx.contact.slop = slop;
    ctx.contact.max_push = set->max_push_speed * units;
    ctx.contact_soft = soft_of(contact_hertz, set->contact_damping_ratio, h);
    ctx.static_soft = soft_of(2 * contact_hertz, set->contact_damping_ratio, h);
    ctx.max_speed = set->max_speed * units;
    ctx.max_turn = 0.25f * PH_PI;
    ctx.speculative = 4 * slop;
    ctx.toi_target = slop;
    ctx.toi_tolerance = 0.25f * slop;
    ctx.graze = 4 * slop;
    ctx.seam_depth = 4 * slop;
    w->inv_h = inv_h;

    uint32_t body_slots = w->body_table.count;
    TRY(PH_RESERVE(w->aabbs, w->aabbs_capacity, w->shape_table.count));
    TRY(refresh_movers(w));
    size_t movers = w->movers.count;
    wake_driven_joints(w);
    TRY(PH_RESERVE(w->starts, w->starts_capacity, body_slots));
    run(jobs, movers, GRAIN_BODIES, begin_step, &ctx);
    run(jobs, w->sweep_order.count, GRAIN_BODIES, update_aabbs, &ctx);
    TRY(refit_moved_level(w));
    w->pair_count = 0;
    TRY(sweep_pairs(w));
    TRY(find_level_pairs(w));
    TRY(PH_RESERVE(w->manifolds, w->manifolds_capacity, w->pair_count));
    run(jobs, w->pair_count, GRAIN_PAIRS, narrow_phase, &ctx);

    TRY(gather_contacts(w));
    TRY(COLOUR(&w->contact_colours, w->seeds, w->seed_count, body_slots));
    TRY(PH_RESERVE(w->constraints, w->constraints_capacity, w->seed_count));
    run(jobs, w->seed_count, GRAIN_CONTACTS, prepare_contacts, &ctx);
    for (uint32_t i = 0; i < w->moved_level.count; i++) body_at(w, w->moved_level.items[i])->teleported = false;
    w->moved_level.count = 0;

    TRY(gather_joints(w));
    TRY(COLOUR(&w->joint_colours, w->refs, w->ref_count, body_slots));
    TRY(PH_RESERVE(w->sorted_refs, w->sorted_refs_capacity, w->ref_count));
    for (uint32_t i = 0; i < w->ref_count; i++) w->sorted_refs[w->joint_colours.slot[i]] = w->refs[i];
    run(jobs, w->ref_count, GRAIN_JOINTS, prepare_joints, &ctx);

    for (uint32_t s = 0; s < substeps; s++) {
        run(jobs, movers, GRAIN_BODIES, integrate_velocities, &ctx);
        all_joints_then_contacts(w, jobs, &ctx, joints_warm, contacts_warm);
        all_joints_then_contacts(w, jobs, &ctx, joints_solve, contacts_solve);
        run(jobs, movers, GRAIN_BODIES, integrate_positions, &ctx);
        run(jobs, w->ref_count, GRAIN_JOINTS, prepare_joints, &ctx);
        all_joints_then_contacts(w, jobs, &ctx, joints_relax, contacts_relax);
    }
    by_colour(jobs, &ctx, &w->contact_colours, contacts_restitute, GRAIN_CONTACTS);
    run(jobs, movers, GRAIN_BODIES, clear_forces, &ctx);
    sweep_run_ctx plain = { &ctx, false }, bullets = { &ctx, true };
    run(jobs, movers, GRAIN_BODIES, sweep_run, &plain);
    run(jobs, movers, GRAIN_BODIES, sweep_run, &bullets);
    TRY(remember_contacts(w));
    TRY(update_sleep(w, dt));
    w->step_count++;
    return FX_PHYSICS_OK;
}
