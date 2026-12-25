/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * Fluxion Physics - rigid bodies in a plane, on every core or on none.
 *
 *     fx_physics_settings settings;
 *     fx_physics_settings_init(&settings);
 *     settings.units_per_metre = 100;
 *     fx_physics_world *world;
 *     fx_physics_world_create(&settings, &world);
 *
 *     fx_physics_body_def def;
 *     fx_physics_body_def_init(&def);
 *     def.type = FX_PHYSICS_STATIC;
 *     def.position = (fx_physics_vec2){0, 500};
 *     fx_physics_body ground;
 *     fx_physics_body_create(world, &def, &ground);
 *
 *     fx_physics_shape_def box;
 *     fx_physics_shape_def_init(&box, fx_physics_box(1000, 10));
 *     fx_physics_shape_add(world, ground, &box, NULL);
 *
 *     fx_physics_world_step(world, 1.0f / 60.0f, jobs);   // jobs may be NULL
 *
 * The axes are the engine's: +x right, +y down, and a positive angle turns +x
 * towards +y. A body is named by a generational handle (zero is none): a
 * handle to a body that was destroyed finds nothing for ever.
 *
 * A step is Box2D v3's soft step: substeps, contacts and joints that take
 * drift back as a stiff damped spring, and a contact solver coloured so
 * contacts that share no body are solved at once on every core of a Fluxion
 * Jobs scheduler. With no scheduler the same step runs on the calling thread
 * and gives the same numbers to the bit.
 *
 * Nothing here is thread-safe: a world is changed from one thread, between
 * steps. The pointers fx_physics_body_get and fx_physics_shape_get hand out
 * are good until the next body or shape is created.
 */
#ifndef FLUXION_PHYSICS_H
#define FLUXION_PHYSICS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "fluxion_basics.h"
#include "fluxion_math.h"

#if !defined(FX_PHYSICS_SHARED)
# define FX_PHYSICS_API
#elif defined(FX_PHYSICS_BUILD)
# define FX_PHYSICS_API FX_EXPORT
#else
# define FX_PHYSICS_API FX_IMPORT
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define FX_PHYSICS_ABI_VERSION 1u
#define FX_PHYSICS_MAX_POLYGON_VERTICES 8

typedef enum fx_physics_status {
    FX_PHYSICS_OK = 0,
    FX_PHYSICS_OUT_OF_MEMORY = 1,
    /* A body handle that names nothing alive. */
    FX_PHYSICS_NO_SUCH_BODY = 2,
    /* A joint or an exception between a body and itself. */
    FX_PHYSICS_SAME_BODY = 3,
    /* fx_physics_polygon_from_points: fewer than three corners, or all on a line. */
    FX_PHYSICS_DEGENERATE = 4,
    /* fx_physics_polygon_from_points: more than 64 points, or a hull of more than 8. */
    FX_PHYSICS_TOO_MANY_VERTICES = 5,
    FX_PHYSICS_INVALID_ARGUMENT = 6,
} fx_physics_status;

FX_PHYSICS_API uint32_t fx_physics_abi_version(void);

/* ---- Geometry ------------------------------------------------------------ */

typedef fx_math_vec2 fx_physics_vec2;
/* A turn, as its cosine and sine. */
typedef struct fx_physics_rot { float c, s; } fx_physics_rot;
/* Where a body's origin is and which way it faces. */
typedef struct fx_physics_transform { fx_physics_vec2 p; fx_physics_rot q; } fx_physics_transform;
typedef struct fx_physics_aabb { fx_physics_vec2 min, max; } fx_physics_aabb;

/* The core's own sine, cosine and arc tangent: the same bits on every
 * machine, whatever its C library's. */
FX_PHYSICS_API fx_physics_rot fx_physics_rot_from_angle(float radians);
/* The angle back, in [-pi, pi]. */
FX_PHYSICS_API float fx_physics_rot_angle(fx_physics_rot q);
static inline fx_physics_vec2 fx_physics_rotate(fx_physics_rot q, fx_physics_vec2 v) {
    fx_physics_vec2 r = { q.c * v.x - q.s * v.y, q.s * v.x + q.c * v.y };
    return r;
}
static inline fx_physics_vec2 fx_physics_inv_rotate(fx_physics_rot q, fx_physics_vec2 v) {
    fx_physics_vec2 r = { q.c * v.x + q.s * v.y, -q.s * v.x + q.c * v.y };
    return r;
}
static inline fx_physics_transform fx_physics_transform_make(fx_physics_vec2 p, float radians) {
    fx_physics_transform t = { p, fx_physics_rot_from_angle(radians) };
    return t;
}
/* A local point in the world. */
static inline fx_physics_vec2 fx_physics_transform_apply(fx_physics_transform t, fx_physics_vec2 v) {
    return fx_math_vec2_add(fx_physics_rotate(t.q, v), t.p);
}
/* A world point in this frame. */
static inline fx_physics_vec2 fx_physics_transform_unapply(fx_physics_transform t, fx_physics_vec2 v) {
    return fx_physics_inv_rotate(t.q, fx_math_vec2_sub(v, t.p));
}

/* ---- Shapes -------------------------------------------------------------- */

typedef struct fx_physics_circle { fx_physics_vec2 center; float radius; } fx_physics_circle;
/* A segment with a radius round it: round at both ends, flat along its sides. */
typedef struct fx_physics_capsule { fx_physics_vec2 center1, center2; float radius; } fx_physics_capsule;
/* Convex, wound positively, with outward normals: what the builders below make. */
/* The count first: a box's corners and normals, and how many, in two cache lines. */
typedef struct fx_physics_polygon {
    uint32_t count;
    fx_physics_vec2 vertices[FX_PHYSICS_MAX_POLYGON_VERTICES];
    fx_physics_vec2 normals[FX_PHYSICS_MAX_POLYGON_VERTICES];
} fx_physics_polygon;

typedef enum fx_physics_geometry_type {
    FX_PHYSICS_CIRCLE = 0,
    FX_PHYSICS_POLYGON = 1,
    FX_PHYSICS_CAPSULE = 2,
} fx_physics_geometry_type;

typedef struct fx_physics_geometry {
    uint32_t type; /* fx_physics_geometry_type */
    union {
        fx_physics_circle circle;
        fx_physics_polygon polygon;
        fx_physics_capsule capsule;
    };
} fx_physics_geometry;

FX_PHYSICS_API fx_physics_geometry fx_physics_circle_geometry(fx_physics_vec2 center, float radius);
FX_PHYSICS_API fx_physics_geometry fx_physics_capsule_geometry(fx_physics_vec2 center1, fx_physics_vec2 center2, float radius);
/* A box of half extents, centred on the body's origin. */
FX_PHYSICS_API fx_physics_geometry fx_physics_box(float half_width, float half_height);
FX_PHYSICS_API fx_physics_geometry fx_physics_offset_box(float half_width, float half_height, fx_physics_vec2 center, float radians);
/* The convex hull of up to 64 points, in any order. */
FX_PHYSICS_API fx_physics_status fx_physics_polygon_from_points(const fx_physics_vec2 *points, size_t count, fx_physics_geometry *out);

typedef struct fx_physics_mass_data { float mass; fx_physics_vec2 center; float inertia; } fx_physics_mass_data;
FX_PHYSICS_API fx_physics_mass_data fx_physics_geometry_mass(const fx_physics_geometry *g, float density);
FX_PHYSICS_API fx_physics_aabb fx_physics_geometry_aabb(const fx_physics_geometry *g, fx_physics_transform xf);

/* How a pair makes one friction or restitution from its two shapes'. */
typedef enum fx_physics_mix {
    FX_PHYSICS_MIX_GEOMETRIC_MEAN = 0,
    FX_PHYSICS_MIX_MINIMUM = 1,
    FX_PHYSICS_MIX_MAXIMUM = 2,
    FX_PHYSICS_MIX_SUM_CLAMPED = 3,
} fx_physics_mix;

typedef struct fx_physics_material {
    float friction;    /* 0.6 */
    float restitution; /* 0 */
    float density;     /* 1, per square unit */
    /* Resistance to rolling, as a coefficient: a ball on a slope comes to rest
     * and a heap with balls in it falls asleep. The pair takes the larger, and
     * the torque against rolling is it times the normal force times the
     * rounder shape's radius. 0: none, as before. */
    float rolling_resistance;
    /* A conveyor: the surface moves along its outline at this speed, in units
     * per second, clockwise on the screen. The pair's is the sum. 0: still. */
    float tangent_speed;
} fx_physics_material;

/* Thirty-two category bits, a mask, and a group: Box2D's scheme. */
typedef struct fx_physics_filter {
    uint32_t category; /* 1 */
    uint32_t mask;     /* every bit */
    int16_t group;     /* 0: same nonzero group always (>0) or never (<0) touches */
} fx_physics_filter;

typedef enum fx_physics_filter_rule {
    /* Two shapes push when each one's mask has the other's category. */
    FX_PHYSICS_FILTER_BOTH = 0,
    /* ... when either does. A sensor is always seen when either asks. */
    FX_PHYSICS_FILTER_EITHER = 1,
} fx_physics_filter_rule;

FX_PHYSICS_API bool fx_physics_filter_should_collide(fx_physics_filter a, fx_physics_filter b);
FX_PHYSICS_API bool fx_physics_filter_should_sense(fx_physics_filter a, fx_physics_filter b);

typedef struct fx_physics_shape_def {
    fx_physics_geometry geometry;
    fx_physics_material material;
    fx_physics_filter filter;
    /* Seen in the events, and pushes nothing. */
    bool sensor;
    /* Holds what comes the way `one_way_direction` points (in the body's
     * frame, (0, 1): from above) and lets through everything else. */
    bool one_way;
    /* Reports a hit event when something strikes it hard enough: see
     * fx_physics_hit_events. */
    bool hit_events;
    fx_physics_vec2 one_way_direction;
    uint64_t user_data;
} fx_physics_shape_def;

FX_PHYSICS_API void fx_physics_shape_def_init(fx_physics_shape_def *def, fx_physics_geometry geometry);

/* ---- The world ----------------------------------------------------------- */

typedef struct fx_physics_settings {
    /* (0, 9.81 per metre) unless has_gravity. */
    fx_physics_vec2 gravity;
    bool has_gravity;
    bool enable_sleep;       /* true */
    bool enable_continuous;  /* true: fast bodies do not pass through the level */
    float units_per_metre;   /* 1; 100 for a game in pixels */
    uint32_t substeps;       /* 4 */
    float linear_slop;       /* 0.005 m */
    float restitution_threshold; /* 1 m/s */
    float max_push_speed;    /* 3 m/s */
    float contact_hertz;     /* 30 */
    float contact_damping_ratio; /* 10 */
    float joint_hertz;       /* 60 */
    float joint_damping_ratio; /* 2 */
    float max_speed;         /* 400 m/s */
    float sleep_threshold;   /* 0.05 m/s */
    float time_to_sleep;     /* 0.5 s */
    /* A hit is an approach faster than this, in m/s: 1. */
    float hit_event_threshold;
    uint32_t filter_rule;     /* fx_physics_filter_rule: both */
    uint32_t friction_mix;    /* fx_physics_mix: geometric mean */
    uint32_t restitution_mix; /* fx_physics_mix: maximum */
} fx_physics_settings;

FX_PHYSICS_API void fx_physics_settings_init(fx_physics_settings *settings);

typedef struct fx_physics_world fx_physics_world;
typedef uint64_t fx_physics_body;
typedef uint64_t fx_physics_shape;
typedef uint64_t fx_physics_joint;
struct fx_jobs_jobs;

FX_PHYSICS_API fx_physics_status fx_physics_world_create(const fx_physics_settings *settings, fx_physics_world **out);
FX_PHYSICS_API void fx_physics_world_destroy(fx_physics_world *world);
FX_PHYSICS_API const fx_physics_settings *fx_physics_world_settings(const fx_physics_world *world);
/* Everything but the gravity, from the next step on; what is in the world stays in it. */
FX_PHYSICS_API void fx_physics_world_set_settings(fx_physics_world *world, const fx_physics_settings *settings);
FX_PHYSICS_API fx_physics_vec2 fx_physics_world_gravity(const fx_physics_world *world);
FX_PHYSICS_API void fx_physics_world_set_gravity(fx_physics_world *world, fx_physics_vec2 gravity);

/* One step of `dt` seconds, on `jobs`' workers and the calling thread, or on
 * the calling thread alone when jobs is NULL. The same numbers either way. */
FX_PHYSICS_API fx_physics_status fx_physics_world_step(fx_physics_world *world, float dt, struct fx_jobs_jobs *jobs);

FX_PHYSICS_API size_t fx_physics_body_count(const fx_physics_world *world);
FX_PHYSICS_API size_t fx_physics_shape_count(const fx_physics_world *world);
FX_PHYSICS_API size_t fx_physics_joint_count(const fx_physics_world *world);
/* Dynamic bodies awake. */
FX_PHYSICS_API size_t fx_physics_awake_count(const fx_physics_world *world);
/* Pairs of shapes touching after the last step, sleeping ones included. */
FX_PHYSICS_API size_t fx_physics_touching_count(const fx_physics_world *world);
/* How many colours the last step's contacts took. */
FX_PHYSICS_API size_t fx_physics_colour_count(const fx_physics_world *world);
FX_PHYSICS_API uint64_t fx_physics_step_count(const fx_physics_world *world);

/* ---- Bodies -------------------------------------------------------------- */

typedef enum fx_physics_body_type {
    FX_PHYSICS_STATIC = 0,    /* never moves: the level */
    FX_PHYSICS_KINEMATIC = 1, /* moves as it is told, and nothing pushes it */
    FX_PHYSICS_DYNAMIC = 2,
} fx_physics_body_type;

typedef struct fx_physics_body_def {
    uint32_t type; /* fx_physics_body_type: dynamic */
    fx_physics_vec2 position;
    float angle;
    fx_physics_vec2 linear_velocity;
    float angular_velocity;
    float linear_damping, angular_damping;
    float gravity_scale; /* 1 */
    bool fixed_rotation;
    bool allow_sleep; /* true */
    /* Swept against the other moving bodies too, not only the level. */
    bool bullet;
    uint64_t user_data;
} fx_physics_body_def;

FX_PHYSICS_API void fx_physics_body_def_init(fx_physics_body_def *def);

/* A body as it is, written to directly: a velocity, a force, damping, the
 * user data. Moving it is fx_physics_body_set_transform; its mass comes from
 * its shapes. Writing a velocity or a force wakes it at the next step. */
typedef struct fx_physics_body_data {
    /* The first 64 bytes are what a step and a query read of every body. */
    fx_physics_transform transform; /* of the origin */
    fx_physics_vec2 center;         /* of mass, in the world */
    float angle;
    float angular_velocity;
    fx_physics_vec2 linear_velocity;
    float inv_mass, inv_inertia;
    float extent, min_extent; /* the farthest and nearest its shapes reach from the centre */
    uint8_t type; /* fx_physics_body_type */
    bool fixed_rotation, allow_sleep, bullet;
    bool awake, teleported, stopped_short;
    uint8_t reserved;
    fx_physics_vec2 force;
    float torque;
    float mass, inertia;
    fx_physics_vec2 local_center;
    float linear_damping, angular_damping, gravity_scale;
    float sleep_time;
    uint32_t shape_count;
    fx_physics_shape first_shape;
    uint64_t user_data;
} fx_physics_body_data;

FX_PHYSICS_API fx_physics_status fx_physics_body_create(fx_physics_world *world, const fx_physics_body_def *def, fx_physics_body *out);
/* Its shapes, its joints and its exceptions go with it. */
FX_PHYSICS_API void fx_physics_body_destroy(fx_physics_world *world, fx_physics_body body);
FX_PHYSICS_API fx_physics_body_data *fx_physics_body_get(fx_physics_world *world, fx_physics_body body);
/* Every body alive, in slot order: `*cursor` starts at 0. */
FX_PHYSICS_API bool fx_physics_body_next(const fx_physics_world *world, size_t *cursor, fx_physics_body *out);

FX_PHYSICS_API void fx_physics_body_set_transform(fx_physics_body_data *body, fx_physics_vec2 position, float radians);
FX_PHYSICS_API void fx_physics_body_wake(fx_physics_body_data *body);
FX_PHYSICS_API void fx_physics_body_apply_force(fx_physics_body_data *body, fx_physics_vec2 force);
FX_PHYSICS_API void fx_physics_body_apply_force_at(fx_physics_body_data *body, fx_physics_vec2 force, fx_physics_vec2 world_point);
FX_PHYSICS_API void fx_physics_body_apply_torque(fx_physics_body_data *body, float torque);
FX_PHYSICS_API void fx_physics_body_apply_impulse(fx_physics_body_data *body, fx_physics_vec2 impulse, fx_physics_vec2 world_point);
FX_PHYSICS_API void fx_physics_body_apply_angular_impulse(fx_physics_body_data *body, float impulse);
FX_PHYSICS_API fx_physics_vec2 fx_physics_body_velocity_at(const fx_physics_body_data *body, fx_physics_vec2 world_point);
FX_PHYSICS_API float fx_physics_body_kinetic_energy(const fx_physics_body_data *body);
/* Again from its shapes, after one of them was changed in place. A static
 * body's shapes are put again into the level. */
FX_PHYSICS_API void fx_physics_body_update_mass(fx_physics_world *world, fx_physics_body body);

/* ---- Shapes on bodies ---------------------------------------------------- */

FX_PHYSICS_API fx_physics_status fx_physics_shape_add(fx_physics_world *world, fx_physics_body body, const fx_physics_shape_def *def, fx_physics_shape *out);
FX_PHYSICS_API void fx_physics_shape_remove(fx_physics_world *world, fx_physics_shape shape);
/* The shape's definition, written to in place (a friction, a filter). */
FX_PHYSICS_API fx_physics_shape_def *fx_physics_shape_get(fx_physics_world *world, fx_physics_shape shape);
FX_PHYSICS_API fx_physics_body fx_physics_shape_body(const fx_physics_world *world, fx_physics_shape shape);
/* The next shape on the same body, or 0. */
FX_PHYSICS_API fx_physics_shape fx_physics_shape_next_on_body(const fx_physics_world *world, fx_physics_shape shape);
FX_PHYSICS_API bool fx_physics_shape_next(const fx_physics_world *world, size_t *cursor, fx_physics_shape *out);

/* ---- Joints -------------------------------------------------------------- */

typedef enum fx_physics_joint_type {
    FX_PHYSICS_JOINT_DISTANCE = 0,  /* a rod, a rope, a spring between two anchors */
    FX_PHYSICS_JOINT_REVOLUTE = 1,  /* a hinge */
    FX_PHYSICS_JOINT_PRISMATIC = 2, /* a slider along an axis */
    FX_PHYSICS_JOINT_WELD = 3,
    FX_PHYSICS_JOINT_MOUSE = 4,     /* a body pulled towards a target */
    FX_PHYSICS_JOINT_WHEEL = 5,     /* a suspension along an axis, free to turn */
} fx_physics_joint_type;

typedef struct fx_physics_spring { float hertz, damping_ratio; } fx_physics_spring;

/* Every joint's definition in one: fx_physics_joint_def_init gives each type
 * its defaults. Anchors are in the world. */
typedef struct fx_physics_joint_def {
    uint32_t type; /* fx_physics_joint_type */
    /* A mouse joint pulls body_a; body_b is not read. */
    fx_physics_body body_a, body_b;
    /* The hinge, slider or weld point; a distance joint's anchor on A; a
     * mouse joint's target. */
    fx_physics_vec2 anchor_a;
    /* A distance joint's anchor on B. */
    fx_physics_vec2 anchor_b;
    /* A prismatic or wheel joint's axis, in the world. */
    fx_physics_vec2 axis;
    /* Distance: the rest length (has_length; else the anchors' distance now),
     * and how short and long a spring may go. */
    float length, min_length, max_length;
    /* Distance, revolute, prismatic, wheel, mouse; a weld's linear spring. */
    fx_physics_spring spring;
    /* A weld's angular spring. */
    fx_physics_spring angular_spring;
    /* Revolute: angles; prismatic and wheel: translations along the axis. */
    float lower, upper;
    /* Revolute and wheel: torque; prismatic: force. */
    float motor_speed, max_motor;
    /* Mouse: the most force it pulls with (else 1000 times the body's mass
     * per metre per second squared). */
    float max_force;
    bool has_length, has_spring, has_angular_spring, has_limit, has_motor, has_max_force;
    bool collide_connected;
    uint64_t user_data;
} fx_physics_joint_def;

FX_PHYSICS_API void fx_physics_joint_def_init(fx_physics_joint_def *def, fx_physics_joint_type type);
FX_PHYSICS_API fx_physics_status fx_physics_joint_create(fx_physics_world *world, const fx_physics_joint_def *def, fx_physics_joint *out);
FX_PHYSICS_API void fx_physics_joint_destroy(fx_physics_world *world, fx_physics_joint joint);
FX_PHYSICS_API bool fx_physics_joint_next(const fx_physics_world *world, size_t *cursor, fx_physics_joint *out);
FX_PHYSICS_API bool fx_physics_joint_exists(const fx_physics_world *world, fx_physics_joint joint);
FX_PHYSICS_API fx_physics_joint_type fx_physics_joint_get_type(const fx_physics_world *world, fx_physics_joint joint);
FX_PHYSICS_API void fx_physics_joint_bodies(const fx_physics_world *world, fx_physics_joint joint, fx_physics_body *a, fx_physics_body *b);
FX_PHYSICS_API uint64_t fx_physics_joint_user_data(const fx_physics_world *world, fx_physics_joint joint);
/* Its two anchors where the bodies are now (a mouse joint's: its target and
 * the point on the body). */
FX_PHYSICS_API void fx_physics_joint_anchors(fx_physics_world *world, fx_physics_joint joint, fx_physics_vec2 *a, fx_physics_vec2 *b);
/* The force and torque it held the bodies together with over the last step. */
FX_PHYSICS_API bool fx_physics_joint_reaction(const fx_physics_world *world, fx_physics_joint joint, fx_physics_vec2 *force, float *torque);
/* Changed between steps; each wakes the bodies. */
FX_PHYSICS_API void fx_physics_joint_set_target(fx_physics_world *world, fx_physics_joint joint, fx_physics_vec2 target);
FX_PHYSICS_API void fx_physics_joint_set_motor(fx_physics_world *world, fx_physics_joint joint, bool on, float speed, float max_motor);
FX_PHYSICS_API void fx_physics_joint_set_spring(fx_physics_world *world, fx_physics_joint joint, bool on, fx_physics_spring spring);
FX_PHYSICS_API void fx_physics_joint_set_limit(fx_physics_world *world, fx_physics_joint joint, bool on, float lower, float upper);
FX_PHYSICS_API void fx_physics_joint_set_length(fx_physics_world *world, fx_physics_joint joint, float length);

/* Two bodies kept apart whatever their filters say. Counted. */
FX_PHYSICS_API fx_physics_status fx_physics_collision_exception_add(fx_physics_world *world, fx_physics_body a, fx_physics_body b);
FX_PHYSICS_API void fx_physics_collision_exception_remove(fx_physics_world *world, fx_physics_body a, fx_physics_body b);
FX_PHYSICS_API bool fx_physics_collision_exception_has(const fx_physics_world *world, fx_physics_body a, fx_physics_body b);

/* ---- What a step reports ------------------------------------------------- */

typedef struct fx_physics_contact_event {
    fx_physics_shape shape_a, shape_b;
    fx_physics_body body_a, body_b;
    bool sensor;
} fx_physics_contact_event;

/* Something struck a shape with hit_events faster than the threshold. */
typedef struct fx_physics_hit_event {
    fx_physics_shape shape_a, shape_b;
    fx_physics_body body_a, body_b;
    fx_physics_vec2 point;  /* where, in the world */
    fx_physics_vec2 normal; /* from A towards B */
    float speed;            /* how fast they approached, units per second */
} fx_physics_hit_event;

/* The pairs that started and stopped touching in the last step; good until
 * the next step. */
FX_PHYSICS_API const fx_physics_contact_event *fx_physics_begin_events(const fx_physics_world *world, size_t *count);
FX_PHYSICS_API const fx_physics_contact_event *fx_physics_end_events(const fx_physics_world *world, size_t *count);
FX_PHYSICS_API const fx_physics_hit_event *fx_physics_hit_events(const fx_physics_world *world, size_t *count);

/* ---- Queries ------------------------------------------------------------- */

typedef struct fx_physics_query_options {
    fx_physics_filter filter; /* what is asked about: collides with every bit */
    fx_physics_body ignore;   /* a body passed over: its own, 0 for none */
    float margin;             /* cast and overlap of a shape: how near counts */
    bool sensors;             /* a ray stops at sensors too */
} fx_physics_query_options;

FX_PHYSICS_API void fx_physics_query_options_init(fx_physics_query_options *options);

typedef struct fx_physics_hit {
    fx_physics_shape shape;
    fx_physics_body body;
    fx_physics_vec2 point;
    fx_physics_vec2 normal; /* the way out of what was hit */
    float fraction;         /* how far along the translation */
} fx_physics_hit;

typedef struct fx_physics_overlap {
    fx_physics_shape shape;
    fx_physics_body body;
    fx_physics_vec2 normal; /* the way out */
    float depth;            /* how far in, the margin included */
} fx_physics_overlap;

/* The first shape along origin + t * translation, t in [0, 1]. */
FX_PHYSICS_API bool fx_physics_cast_ray(fx_physics_world *world, fx_physics_vec2 origin, fx_physics_vec2 translation, const fx_physics_query_options *options, fx_physics_hit *out);
/* A shape under the point, or 0. */
FX_PHYSICS_API fx_physics_shape fx_physics_overlap_point(fx_physics_world *world, fx_physics_vec2 point);
/* The first shape a geometry carried along `translation` comes within the
 * margin of: what a character controller moves by. */
FX_PHYSICS_API bool fx_physics_cast_shape(fx_physics_world *world, const fx_physics_geometry *geometry, fx_physics_transform xf, fx_physics_vec2 translation, const fx_physics_query_options *options, fx_physics_hit *out);
/* Up to `capacity` shapes the geometry is within the margin of; how many. */
FX_PHYSICS_API size_t fx_physics_overlap_shape(fx_physics_world *world, const fx_physics_geometry *geometry, fx_physics_transform xf, const fx_physics_query_options *options, fx_physics_overlap *out, size_t capacity);
/* Every shape whose box overlaps `box`, until `visit` returns false. */
typedef bool (*fx_physics_shape_visit_fn)(void *context, fx_physics_shape shape);
FX_PHYSICS_API void fx_physics_overlap_aabb(fx_physics_world *world, fx_physics_aabb box, fx_physics_shape_visit_fn visit, void *context);

/* ---- Pairs of shapes, on their own --------------------------------------- */

typedef struct fx_physics_manifold_point {
    fx_physics_vec2 point;
    float separation;
    uint16_t id;
} fx_physics_manifold_point;

typedef struct fx_physics_manifold {
    fx_physics_vec2 normal; /* from A towards B */
    fx_physics_manifold_point points[2];
    uint32_t count;
} fx_physics_manifold;

/* Where two shapes touch, or are within `margin` of touching. */
FX_PHYSICS_API fx_physics_manifold fx_physics_collide(const fx_physics_geometry *a, fx_physics_transform xa, const fx_physics_geometry *b, fx_physics_transform xb, float margin);
/* How far apart they are (negative: how deep), and the way from A to B. */
FX_PHYSICS_API float fx_physics_separation(const fx_physics_geometry *a, fx_physics_transform xa, const fx_physics_geometry *b, fx_physics_transform xb, fx_physics_vec2 *normal);

#ifdef __cplusplus
}
#endif

#endif
