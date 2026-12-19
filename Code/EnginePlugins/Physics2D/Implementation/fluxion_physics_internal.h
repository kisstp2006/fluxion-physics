/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* What the parts of the core share: the arithmetic, the tables, the world.
 *
 * Every float operation is the Zig library's, in its order: the core is built
 * with -ffp-contract=off, so nothing is fused, and its numbers are that
 * library's to the bit (the tests check it against a trace the Zig library
 * wrote). */
#ifndef FLUXION_PHYSICS_INTERNAL_H
#define FLUXION_PHYSICS_INTERNAL_H

#include "fluxion_physics.h"
#include "fluxion_id.h"

#include <stdlib.h>
#include <string.h>

struct fx_jobs_jobs;

/* ---- Scalars and vectors --------------------------------------------------- */

typedef fx_physics_vec2 vec2;
typedef fx_physics_rot rot;
typedef fx_physics_transform xform;
typedef fx_physics_aabb aabb;

#define PH_EPS 1.1920928955078125e-07f /* FLT_EPSILON */
#define PH_HUGE 3.40282346638528859812e+38f /* FLT_MAX */
#define PH_INF __builtin_inff()
#define PH_PI 3.14159274101257324219f /* pi as an f32 */
#define PH_NULL_NODE UINT32_MAX
/* Inlined wherever it is called: the solver's per-pass calls, so in the
 * unity build each pass is compiled as a loop of its own. */
#define PH_INLINE __attribute__((always_inline))
/* The core's own functions: internal to the one unit the library is compiled
 * as, so the compiler sees every caller and inlines as Zig's compile did. */
#ifdef PH_UNITY
# define PH_FN static
#else
# define PH_FN
#endif

/* What Zig's @min and @max are: LLVM's minnum and maxnum. */
static inline float ph_min(float a, float b) { return __builtin_fminf(a, b); }
static inline float ph_max(float a, float b) { return __builtin_fmaxf(a, b); }
static inline float ph_clamp(float x, float lo, float hi) { return ph_max(lo, ph_min(x, hi)); }
/* The corner after and before k of n, without a division. */
static inline uint32_t ph_next(uint32_t k, uint32_t n) { return k + 1 < n ? k + 1 : 0; }
static inline uint32_t ph_prev(uint32_t k, uint32_t n) { return k > 0 ? k - 1 : n - 1; }
static inline float ph_abs(float x) { return __builtin_fabsf(x); }
static inline float ph_sqrt(float x) { return __builtin_sqrtf(x); }

static inline vec2 v2(float x, float y) { vec2 r = { x, y }; return r; }
#define v2_add fx_math_vec2_add
#define v2_sub fx_math_vec2_sub
#define v2_scale fx_math_vec2_scale
#define v2_neg fx_math_vec2_neg
#define v2_dot fx_math_vec2_dot
#define v2_len fx_math_vec2_len
#define v2_len_sq fx_math_vec2_len_sq
#define v2_dist fx_math_vec2_dist
#define v2_dist_sq fx_math_vec2_dist_sq
#define v2_norm fx_math_vec2_norm
#define v2_lerp fx_math_vec2_lerp
#define v2_min fx_math_vec2_min
#define v2_max fx_math_vec2_max
#define v2_abs fx_math_vec2_abs
#define v2_mul_add fx_math_vec2_mul_add
static inline vec2 v2_splat(float s) { return v2(s, s); }

static inline float cross(vec2 a, vec2 b) { return a.x * b.y - a.y * b.x; }
/* v turned a quarter clockwise in the mathematician's axes: Box2D's b2CrossVS. */
static inline vec2 cross_vs(vec2 v, float s) { return v2(s * v.y, -s * v.x); }
/* What an angular velocity s gives a point at v: Box2D's b2CrossSV. */
static inline vec2 cross_sv(float s, vec2 v) { return v2(-s * v.y, s * v.x); }

/* fluxion_physics_trig.c: musl's, as the Zig library had them. */
PH_FN float ph_sin(float x);
PH_FN float ph_cos(float x);
PH_FN float ph_atan2(float y, float x);
static inline rot rot_make(float radians) { return (rot){ ph_cos(radians), ph_sin(radians) }; }
#define rotate fx_physics_rotate
#define inv_rotate fx_physics_inv_rotate
static inline rot rot_inv_mul(rot q, rot r) {
    rot o = { q.c * r.c + q.s * r.s, q.c * r.s - q.s * r.c };
    return o;
}
static inline xform xf_make(vec2 p, float radians) { return fx_physics_transform_make(p, radians); }
#define xf_apply fx_physics_transform_apply
#define xf_unapply fx_physics_transform_unapply
/* `a` undone and then `b`. */
static inline xform xf_inv_mul(xform a, xform b) {
    xform o;
    o.q = rot_inv_mul(a.q, b.q);
    o.p = inv_rotate(a.q, v2_sub(b.p, a.p));
    return o;
}

/* fx_math_vec2_min and _max one number at a time: a vec2 handed back whole
 * goes through an integer register on Windows, where clang makes each choice
 * a branch, and in the tree's walks those branches are a coin toss. */
static inline aabb aabb_join(aabb a, aabb b) {
    aabb o = { { fx_math_minf(a.min.x, b.min.x), fx_math_minf(a.min.y, b.min.y) },
               { fx_math_maxf(a.max.x, b.max.x), fx_math_maxf(a.max.y, b.max.y) } };
    return o;
}
static inline aabb aabb_grow(aabb a, float m) {
    aabb o = { v2_sub(a.min, v2_splat(m)), v2_add(a.max, v2_splat(m)) };
    return o;
}
static inline aabb aabb_center_box(vec2 c, vec2 half) {
    aabb o = { v2_sub(c, half), v2_add(c, half) };
    return o;
}
static inline bool aabb_overlaps(aabb a, aabb b) {
    return a.min.x <= b.max.x && b.min.x <= a.max.x && a.min.y <= b.max.y && b.min.y <= a.max.y;
}
static inline vec2 aabb_center(aabb a) { return v2_scale(v2_add(a.min, a.max), 0.5f); }
static inline vec2 aabb_extent(aabb a) { return v2_scale(v2_sub(a.max, a.min), 0.5f); }

/* ---- Softness: a constraint as a stiff, damped spring ------------------------ */

typedef struct softness { float bias_rate, mass_scale, impulse_scale; } softness;

static inline softness soft_of(float hertz, float zeta, float h) {
    softness s = { 0, 0, 0 };
    if (hertz <= 0) return s;
    float omega = 6.28318548202514648438f * hertz;
    float a1 = 2 * zeta + h * omega;
    float a2 = h * omega * a1;
    float a3 = 1 / (1 + a2);
    s.bias_rate = omega / a1;
    s.mass_scale = a2 * a3;
    s.impulse_scale = a3;
    return s;
}
static inline softness soft_rigid(void) { softness s = { 0, 1, 0 }; return s; }
static inline float soft_impulse(softness s, float mass, float cdot, float c, float total) {
    return -s.mass_scale * mass * (cdot + s.bias_rate * c) - s.impulse_scale * total;
}

/* ---- Two bodies' velocities, as a contact or a joint changes them --------------- */

typedef struct velocities { vec2 va; float wa; vec2 vb; float wb; } velocities;

static inline velocities velocities_of(const fx_physics_body_data *a, const fx_physics_body_data *b) {
    velocities v = { a->linear_velocity, a->angular_velocity, b->linear_velocity, b->angular_velocity };
    return v;
}

/* Written back to the bodies that move: one that cannot keeps what it had. */
static inline void velocities_store(const velocities *v, fx_physics_body_data *a, fx_physics_body_data *b, bool a_moves,
                                    bool b_moves) {
    if (a_moves) {
        a->linear_velocity = v->va;
        a->angular_velocity = v->wa;
    }
    if (b_moves) {
        b->linear_velocity = v->vb;
        b->angular_velocity = v->wb;
    }
}

/* ---- Shapes: fluxion_physics_shape.c ------------------------------------------ */

typedef fx_physics_geometry geometry;
typedef fx_physics_polygon polygon;
typedef fx_physics_circle circle;
typedef fx_physics_capsule capsule;
typedef fx_physics_mass_data mass_data;

PH_FN polygon capsule_core(const capsule *c);
PH_FN vec2 nearest_on_segment(vec2 p, vec2 a, vec2 b);
PH_FN vec2 geometry_centroid(const geometry *g);
PH_FN bool geometry_contains_local(const geometry *g, vec2 p);
PH_FN float geometry_reach(const geometry *g, vec2 from);
PH_FN float geometry_min_extent(const geometry *g);
PH_FN float mix_of(uint32_t mix, float a, float b);
/* The radius a shape rolls on: a circle's or a capsule's, a polygon's none. */
PH_FN float geometry_round(const geometry *g);
PH_FN aabb geometry_aabb(const geometry *g, xform xf);

static inline bool filter_collides(fx_physics_filter a, fx_physics_filter b) {
    if (a.group == b.group && a.group != 0) return a.group > 0;
    return (a.mask & b.category) != 0 && (a.category & b.mask) != 0;
}

static inline bool filter_senses(fx_physics_filter a, fx_physics_filter b) {
    if (a.group == b.group && a.group != 0) return a.group > 0;
    return (a.mask & b.category) != 0 || (a.category & b.mask) != 0;
}

/* ---- Pairs: fluxion_physics_collide.c ----------------------------------------- */

typedef fx_physics_manifold manifold;
typedef uint8_t hidden_edges;
typedef struct seams { hidden_edges a, b; float depth; } seams;

PH_FN manifold manifold_of(const geometry *a, xform xa, const geometry *b, xform xb, float margin, seams s);
PH_FN manifold collide_rounded(const polygon *a, float ra, xform xa, const polygon *b, float rb, xform xb, float margin, seams s);

/* ---- Fast bodies: fluxion_physics_continuous.c -------------------------------- */

typedef struct sweep { vec2 local_center, c0; float a0; vec2 c1; float a1; } sweep;
typedef struct separation { float distance; vec2 normal; } separation;
typedef enum impact_kind { IMPACT_MISS, IMPACT_TOUCHING, IMPACT_HIT } impact_kind;
typedef struct impact { impact_kind kind; float t; } impact;

PH_FN xform sweep_at(const sweep *s, float t);
PH_FN separation separation_of(const geometry *a, xform xa, const geometry *b, xform xb);
PH_FN impact time_of_impact(const geometry *a, const sweep *path, const geometry *b, xform xb, float t_max, float target, float tolerance);
PH_FN bool sinks_past(const geometry *a, const sweep *path, const geometry *b, xform xb, float from, float depth);
PH_FN geometry geometry_core(const geometry *g);

/* ---- The moving shapes' sort and sweep ------------------------------------------ */

/* `order` by the left of `boxes` (boxes[i] is order[i]'s, and both move
 * together; ties by index), an insertion sort, as they barely move between
 * steps; then `pair` for each two whose boxes overlap, sweeping each against
 * those to its right until one starts past its right edge. False from `pair`
 * stops it and is returned. Inline so a step's `pair` is inlined into it. */
static inline bool sweep_sort_pairs(uint32_t *order, aabb *boxes, uint32_t n,
                                    bool (*pair)(void *context, uint32_t a, uint32_t b), void *context) {
    for (uint32_t i = 1; i < n; i++) {
        uint32_t key = order[i];
        aabb key_box = boxes[i];
        float key_x = key_box.min.x;
        uint32_t j = i;
        while (j > 0 && (boxes[j - 1].min.x > key_x || (boxes[j - 1].min.x == key_x && order[j - 1] > key))) {
            order[j] = order[j - 1];
            boxes[j] = boxes[j - 1];
            j--;
        }
        order[j] = key;
        boxes[j] = key_box;
    }
    for (uint32_t k = 0; k < n; k++) {
        aabb box_a = boxes[k];
        for (uint32_t m = k + 1; m < n; m++) {
            const aabb *box_b = &boxes[m];
            if (box_b->min.x > box_a.max.x) break;
            if (box_b->min.y > box_a.max.y || box_a.min.y > box_b->max.y) continue;
            if (!pair(context, order[k], order[m])) return false;
        }
    }
    return true;
}

/* ---- The level's tree: fluxion_physics_tree.c --------------------------------- */

/* 32 bytes, two to a cache line: a leaf has no second child, and keeps its
 * value there. */
typedef struct tree_node {
    aabb box;
    uint32_t parent, child1;
    union { uint32_t child2, value; };
    int32_t height;
} tree_node;

typedef struct tree {
    tree_node *nodes;
    uint32_t count, capacity;
    uint32_t root, free, leaf_count;
} tree;

typedef bool (*tree_visit_fn)(void *context, uint32_t value);
/* A fraction: 0 stops, negative passes over, smaller clips the ray. */
typedef float (*tree_ray_fn)(void *context, uint32_t value, float fraction);

PH_FN void tree_free(tree *t);
PH_FN bool tree_insert(tree *t, aabb box, uint32_t value, uint32_t *proxy);
PH_FN void tree_remove(tree *t, uint32_t proxy);
PH_FN bool tree_move(tree *t, uint32_t proxy, aabb box);
PH_FN void tree_query(const tree *t, aabb box, tree_visit_fn visit, void *context);
PH_FN void tree_ray_cast(const tree *t, vec2 origin, vec2 translation, float max_fraction, tree_ray_fn visit, void *context);

/* ---- Growing arrays ------------------------------------------------------------ */

/* Room for `need` items of `size` bytes in *items, doubling. */
PH_FN bool ph_reserve(void **items, uint32_t *capacity, size_t need, size_t size);
/* The same for a handle table's values, which start on a cache line: a
 * body's pose and velocities are then always in one. Given back with
 * ph_free_lines. */
PH_FN bool ph_reserve_lines(void **items, uint32_t *capacity, size_t need, size_t size);
PH_FN void ph_free_lines(void *items);
_Static_assert(sizeof(fx_physics_body_data) == 128, "a body is two cache lines, its pose and velocities in the first");
#define PH_RESERVE(array, cap, need) ph_reserve((void **)&(array), &(cap), (need), sizeof *(array))

typedef struct u32_list { uint32_t *items; uint32_t count, capacity; } u32_list;
static inline bool u32_push(u32_list *l, uint32_t v) {
    if (l->count == l->capacity && !PH_RESERVE(l->items, l->capacity, l->count + 1)) return false;
    l->items[l->count++] = v;
    return true;
}

/* ---- Generational tables over Fluxion Id ----------------------------------- */

/* The handles; the values are the caller's own array, indexed alike. */
typedef struct ph_table {
    fx_id_slot *meta;
    uint32_t count, capacity, live, first_free;
} ph_table;

static inline fx_id_table ph_view(const ph_table *t) {
    fx_id_table v = { t->meta, t->capacity, t->count, sizeof(fx_id_slot), offsetof(fx_id_slot, generation),
                      offsetof(fx_id_slot, next_free), offsetof(fx_id_slot, occupied), t->live, t->first_free };
    return v;
}
static inline bool ph_alive(const ph_table *t, uint64_t h) {
    fx_id_table v = ph_view(t);
    return fx_id_table_contains_unchecked(&v, h) != 0;
}
static inline bool ph_slot_live(const ph_table *t, uint32_t index) { return t->meta[index].occupied != 0; }
static inline uint64_t ph_handle_of(const ph_table *t, uint32_t index) {
    return (uint64_t)t->meta[index].generation << 32 | index;
}
/* A new handle: its values array must already have room for t->count + 1. */
PH_FN bool ph_table_add(ph_table *t, void **values, uint32_t *values_capacity, size_t size, uint64_t *out);
PH_FN void ph_table_remove(ph_table *t, uint64_t h);
PH_FN bool ph_table_next(const ph_table *t, size_t *cursor, uint64_t *out);
static inline uint32_t ph_index(uint64_t h) { return (uint32_t)h; }

/* ---- Maps ---------------------------------------------------------------------- */

/* A pair of bodies, smaller slot first, as one key. */
static inline uint64_t body_pair_key(uint32_t a, uint32_t b) {
    return (uint64_t)(a < b ? a : b) << 32 | (a < b ? b : a);
}

/* Counts by a u64 key: no-collide pairs and exceptions. Empty is UINT64_MAX. */
typedef struct count_map {
    uint64_t *keys;
    uint32_t *values;
    uint32_t capacity, count;
} count_map;

PH_FN void count_map_free(count_map *m);
PH_FN bool count_map_add(count_map *m, uint64_t key);       /* +1 */
PH_FN void count_map_drop(count_map *m, uint64_t key);      /* -1, gone at 0 */
PH_FN void count_map_erase(count_map *m, uint64_t key);
PH_FN bool count_map_has(const count_map *m, uint64_t key);

typedef struct pair_key { uint64_t a, b; } pair_key;
typedef struct impulse { uint16_t id; float normal, tangent; } impulse;

/* A pair touching: what an event reports and what warms the next step. */
typedef struct stored {
    fx_physics_body body_a, body_b;
    impulse impulses[2];
    float rolling;
    bool sensor;
} stored;

/* Pairs of shapes by key. Empty is a == 0: a shape handle is never zero. */
typedef struct contact_map {
    pair_key *keys;
    stored *values;
    uint32_t capacity, count;
} contact_map;

PH_FN void contact_map_free(contact_map *m);
PH_FN void contact_map_clear(contact_map *m);
PH_FN stored *contact_map_get(const contact_map *m, pair_key key);
PH_FN bool contact_map_put(contact_map *m, pair_key key, const stored *value);
static inline bool contact_map_has(const contact_map *m, pair_key key) { return contact_map_get(m, key) != NULL; }

/* ---- Contacts as the solver sees them: fluxion_physics_contact.c -------------- */

typedef struct contact_step { float inv_h, slop, max_push; } contact_step;

typedef struct point_constraint {
    vec2 ra, rb, local_a, local_b;
    float separation, normal_mass, tangent_mass, approach;
    float normal_impulse, tangent_impulse, max_normal_impulse;
    uint16_t id;
} point_constraint;

typedef struct block { float k11, k12, k22, m11, m12, m22; } block;

typedef struct constraint {
    uint32_t body_a, body_b;
    float inv_mass_a, inv_mass_b, inv_inertia_a, inv_inertia_b;
    vec2 normal, tangent;
    float friction, restitution;
    softness soft;
    uint32_t count;
    point_constraint points[2];
    block k;
    /* The additions: 0 leaves the arithmetic the Zig library's. */
    float rolling_resistance, rolling_mass, rolling_impulse, tangent_speed;
    pair_key key;
} constraint;

/* What a contact is made from, gathered before it is coloured. */
typedef struct contact_seed {
    pair_key key;
    uint32_t pair;
    uint32_t body_a, body_b;
    float inv_mass_a, inv_mass_b;
    float friction, restitution, rolling, tangent_speed;
    bool warm;
    impulse impulses[2];
    float rolling_impulse;
} contact_seed;

PH_FN void contact_prepare(constraint *c, const contact_seed *seed, const manifold *m, const fx_physics_body_data *a,
                     const fx_physics_body_data *b, softness soft, softness static_soft);
PH_FN PH_INLINE void contact_warm_start(const constraint *c, fx_physics_body_data *a, fx_physics_body_data *b);
PH_FN PH_INLINE void contact_solve(constraint *c, fx_physics_body_data *a, fx_physics_body_data *b, contact_step step, bool relax);
PH_FN PH_INLINE void contact_restitute(constraint *c, fx_physics_body_data *a, fx_physics_body_data *b, float threshold);

/* ---- Colours ------------------------------------------------------------------- */

#define PH_MAX_COLOURS 24
#define PH_OVERFLOW PH_MAX_COLOURS

/* Each item's colour, the lowest no movable body of it has yet; items sharing
 * no movable body share a colour. offsets[c]..offsets[c+1] is colour c's run,
 * stable in the items' order, and slot[i] where item i goes. */
typedef struct colouring {
    uint32_t *used, used_capacity;
    uint32_t *slot, slot_capacity;
    uint32_t offsets[PH_MAX_COLOURS + 2];
} colouring;

PH_FN bool colour(colouring *c, const void *items, uint32_t count, size_t stride, size_t at_a, size_t at_b, size_t at_ma,
            size_t at_mb, uint32_t body_slots);
/* Items with fields body_a, body_b, inv_mass_a and inv_mass_b. */
#define PH_AT(items, field) offsetof(__typeof__(*(items)), field)
#define COLOUR(c, items, count, body_slots)                                                                        \
    colour((c), (items), (count), sizeof *(items), PH_AT(items, body_a), PH_AT(items, body_b),                     \
           PH_AT(items, inv_mass_a), PH_AT(items, inv_mass_b), (body_slots))
PH_FN void colouring_free(colouring *c);

/* ---- Joints: fluxion_physics_joint.c ------------------------------------------ */

typedef struct masses { float ma, mb, ia, ib; } masses;
typedef struct sym22 { float a11, a12, a22; } sym22;

typedef struct joint_step {
    float dt, inv_dt;
    softness stiffness;
    float slop, units_per_metre;
} joint_step;

typedef struct joint {
    fx_physics_body body_a, body_b;
    uint64_t user_data;
    uint32_t type;
    bool collide_connected, has_spring, has_angular_spring, has_limit, has_motor, has_max_force;
    masses m;
    /* What it was made with. */
    vec2 local_anchor_a, local_anchor_b, local_axis_a, target;
    float reference_angle, length, min_length, max_length;
    fx_physics_spring spring, angular_spring;
    float lower, upper, motor_speed, max_motor, max_force;
    /* What it has pushed with: warm starts the next step. */
    vec2 point_impulse;
    float scalar_impulse, motor_impulse, spring_impulse, lower_impulse, upper_impulse, perp_impulse;
    /* What a step prepares. */
    vec2 ra, rb, axis, perp, separation;
    float a1, a2, s1, s2, axial_mass, perp_mass, motor_mass, angular_mass;
    float current, translation, perp_error, angle_error, max_impulse;
    sym22 matrix;
    softness soft, angular_soft;
} joint;

/* A joint as a step solves it. */
typedef struct joint_ref {
    uint32_t joint, body_a, body_b;
    float inv_mass_a, inv_mass_b;
} joint_ref;

PH_FN void joint_init(joint *j, const fx_physics_joint_def *def, const fx_physics_body_data *a, const fx_physics_body_data *b);
PH_FN masses joint_masses(const joint *j, const fx_physics_body_data *a, const fx_physics_body_data *b);
PH_FN bool joint_driven(const joint *j, const fx_physics_body_data *b, float slop);
PH_FN void joint_prepare(joint *j, const fx_physics_body_data *a, const fx_physics_body_data *b, const joint_step *step);
PH_FN PH_INLINE void joint_warm_start(const joint *j, fx_physics_body_data *a, fx_physics_body_data *b);
PH_FN PH_INLINE void joint_solve(joint *j, fx_physics_body_data *a, fx_physics_body_data *b, const joint_step *step);
PH_FN void joint_reaction(const joint *j, float inv_dt, vec2 *force, float *torque);

/* ---- The world ----------------------------------------------------------------- */

/* Aligned to a cache line, with what a step reads of every shape first: the
 * body it is on and a box's whole geometry are then two lines. */
typedef struct shape_entry {
    _Alignas(64) uint32_t body_index;
    uint32_t proxy; /* in the level's tree, or PH_NULL_NODE */
    fx_physics_shape_def def; /* fx_physics_shape_get hands it out */
    fx_physics_body body;
    fx_physics_shape next;
    hidden_edges hidden;
    bool hidden_known;
} shape_entry;

typedef struct pair { uint32_t a, b; } pair;

typedef struct link { uint32_t a, b; uint8_t type_a, type_b; } link;

struct fx_physics_world {
    fx_physics_settings settings;
    vec2 gravity;

    ph_table body_table;
    fx_physics_body_data *bodies;
    uint32_t bodies_capacity;
    /* Where each moving body began the step, by body slot: what a sweep starts from. */
    struct { vec2 center; float angle; } *starts;
    uint32_t starts_capacity;
    ph_table shape_table;
    shape_entry *shapes;
    uint32_t shapes_capacity;
    ph_table joint_table;
    joint *joints;
    uint32_t joints_capacity;

    u32_list sweep_order; /* the moving shapes, by the left of their boxes */
    aabb *sweep_boxes;    /* their boxes in that order, for the sweep to read in a line */
    uint32_t sweep_boxes_capacity;
    uint32_t *sweep_bodies; /* their bodies in that order, for a query to read in a line */
    uint32_t sweep_bodies_capacity;
    bool sweep_bodies_stale;
    tree level;
    count_map no_collide, exceptions;
    u32_list movers;
    bool movers_dirty;
    u32_list moved_level;

    aabb *aabbs;
    uint32_t aabbs_capacity;
    pair *pairs;
    uint32_t pair_count, pairs_capacity;
    manifold *manifolds;
    uint32_t manifolds_capacity;

    contact_seed *seeds;
    uint32_t seed_count, seeds_capacity;
    constraint *constraints; /* in colour order */
    uint32_t constraints_capacity;
    colouring contact_colours;
    joint_ref *refs, *sorted_refs;
    uint32_t ref_count, refs_capacity, sorted_refs_capacity;
    colouring joint_colours;

    uint32_t *island_parent;
    float *island_rest;
    uint32_t island_capacity, rest_capacity;
    link *links;
    uint32_t link_count, links_capacity;

    float inv_h;
    contact_map contacts, previous, one_way_off, one_way_before;
    fx_physics_contact_event *begin_events, *end_events;
    uint32_t begin_count, begin_capacity, end_count, end_capacity;
    fx_physics_hit_event *hit_events;
    uint32_t hit_count, hit_capacity;
    uint64_t step_count;
};

static inline fx_physics_body_data *body_at(fx_physics_world *w, uint32_t index) { return &w->bodies[index]; }
static inline shape_entry *shape_at(fx_physics_world *w, uint32_t index) { return &w->shapes[index]; }
static inline fx_physics_body_data *body_of(fx_physics_world *w, fx_physics_body h) {
    return ph_alive(&w->body_table, h) ? &w->bodies[ph_index(h)] : NULL;
}
static inline shape_entry *shape_of(fx_physics_world *w, fx_physics_shape h) {
    return ph_alive(&w->shape_table, h) ? &w->shapes[ph_index(h)] : NULL;
}

static inline bool body_is_active(const fx_physics_body_data *b) {
    switch (b->type) {
    case FX_PHYSICS_STATIC: return false;
    case FX_PHYSICS_KINEMATIC: return b->linear_velocity.x != 0 || b->linear_velocity.y != 0 || b->angular_velocity != 0;
    default: return b->awake;
    }
}
PH_FN void body_wake(fx_physics_body_data *b);
PH_FN void body_sync_transform(fx_physics_body_data *b);
static inline float world_slop(const fx_physics_world *w) { return w->settings.linear_slop * w->settings.units_per_metre; }

PH_FN bool may_touch(fx_physics_world *w, const shape_entry *ea, const shape_entry *eb, const fx_physics_body_data *ba,
               const fx_physics_body_data *bb);
/* Forget which edges the level's polygons near `box` hide. */
PH_FN void forget_cover_near(fx_physics_world *w, aabb box);
static inline bool box_nears(const fx_physics_body_data *b, aabb box) {
    vec2 nearest = v2_min(v2_max(b->center, box.min), box.max);
    return v2_dist_sq(nearest, b->center) <= b->extent * b->extent;
}

#endif
