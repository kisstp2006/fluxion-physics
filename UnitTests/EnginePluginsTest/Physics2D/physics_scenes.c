/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* The scenes the Zig library was run through, run again here: every body's
 * centre, angle, velocities and sleep, every joint's reaction, the counts and
 * the queries' answers, as bits, against what the Zig library wrote. Every
 * random number is drawn into a local first, in the order the Zig version
 * drew it, because C does not say in which order it reads arguments. */

#include <string.h>
#include "physics_scenes.h"
#include "fluxion_test.h"

typedef fx_physics_vec2 vec2;

static uint32_t rng;
static float rnd(void) {
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return (float)(rng >> 8) * (1.0f / 16777216.0f);
}
static vec2 v(float x, float y) { return (vec2){ x, y }; }

typedef struct trace { uint32_t *words; size_t count, capacity; } trace;
static void put(trace *t, uint32_t w) {
    if (t->count == t->capacity) {
        t->capacity = t->capacity ? t->capacity * 2 : 4096;
        t->words = realloc(t->words, t->capacity * sizeof *t->words);
        FX_REQUIRE(t->words);
    }
    t->words[t->count++] = w;
}
static void putf(trace *t, float f) {
    uint32_t w;
    memcpy(&w, &f, 4);
    put(t, w);
}

#define MAX_IDS 512
typedef struct scene {
    fx_physics_world *world;
    struct fx_jobs_jobs *jobs;
    trace *out;
    fx_physics_body bodies[MAX_IDS];
    fx_physics_shape shapes[MAX_IDS];
    fx_physics_joint joints[64];
    size_t body_count, shape_count, joint_count;
    uint32_t begins, ends;
} scene;

static void open_scene(scene *s, const fx_physics_settings *settings, struct fx_jobs_jobs *jobs, trace *out) {
    memset(s, 0, sizeof *s);
    fx_physics_settings defaults;
    fx_physics_settings_init(&defaults);
    FX_REQUIRE(fx_physics_world_create(settings ? settings : &defaults, &s->world) == FX_PHYSICS_OK);
    s->jobs = jobs;
    s->out = out;
}

static fx_physics_body_def body_def(uint32_t type, vec2 position) {
    fx_physics_body_def d;
    fx_physics_body_def_init(&d);
    d.type = type;
    d.position = position;
    return d;
}
static fx_physics_body add_body(scene *s, const fx_physics_body_def *def) {
    fx_physics_body b;
    FX_REQUIRE(fx_physics_body_create(s->world, def, &b) == FX_PHYSICS_OK);
    s->bodies[s->body_count++] = b;
    return b;
}
static fx_physics_body dynamic_at(scene *s, vec2 p) {
    fx_physics_body_def d = body_def(FX_PHYSICS_DYNAMIC, p);
    return add_body(s, &d);
}
static fx_physics_body static_at(scene *s, vec2 p) {
    fx_physics_body_def d = body_def(FX_PHYSICS_STATIC, p);
    return add_body(s, &d);
}
static fx_physics_shape_def shape_def(fx_physics_geometry g) {
    fx_physics_shape_def d;
    fx_physics_shape_def_init(&d, g);
    return d;
}
static fx_physics_shape add_shape(scene *s, fx_physics_body b, const fx_physics_shape_def *def) {
    fx_physics_shape sh;
    FX_REQUIRE(fx_physics_shape_add(s->world, b, def, &sh) == FX_PHYSICS_OK);
    s->shapes[s->shape_count++] = sh;
    return sh;
}
static fx_physics_shape add_geometry(scene *s, fx_physics_body b, fx_physics_geometry g) {
    fx_physics_shape_def d = shape_def(g);
    return add_shape(s, b, &d);
}
static fx_physics_joint add_joint(scene *s, const fx_physics_joint_def *def) {
    fx_physics_joint j;
    FX_REQUIRE(fx_physics_joint_create(s->world, def, &j) == FX_PHYSICS_OK);
    s->joints[s->joint_count++] = j;
    return j;
}
static fx_physics_joint_def joint_def(fx_physics_joint_type type, fx_physics_body a, fx_physics_body b, vec2 anchor) {
    fx_physics_joint_def d;
    fx_physics_joint_def_init(&d, type);
    d.body_a = a;
    d.body_b = b;
    d.anchor_a = anchor;
    return d;
}
static fx_physics_joint revolute(scene *s, fx_physics_body a, fx_physics_body b, vec2 anchor) {
    fx_physics_joint_def d = joint_def(FX_PHYSICS_JOINT_REVOLUTE, a, b, anchor);
    return add_joint(s, &d);
}

static fx_physics_geometry box(float hw, float hh) { return fx_physics_box(hw, hh); }
static fx_physics_geometry circle(float r) { return fx_physics_circle_geometry(v(0, 0), r); }
static fx_physics_geometry capsule(vec2 a, vec2 b, float r) { return fx_physics_capsule_geometry(a, b, r); }

static void step(scene *s) {
    FX_REQUIRE(fx_physics_world_step(s->world, 1.0f / 60.0f, s->jobs) == FX_PHYSICS_OK);
    size_t n;
    fx_physics_begin_events(s->world, &n);
    s->begins += (uint32_t)n;
    fx_physics_end_events(s->world, &n);
    s->ends += (uint32_t)n;
}

static uint32_t shape_index(const scene *s, fx_physics_shape sh) {
    for (size_t i = 0; i < s->shape_count; i++)
        if (s->shapes[i] == sh) return (uint32_t)i;
    return 0xFFFFFFFEu;
}

static void dump(scene *s, uint32_t tag) {
    trace *t = s->out;
    put(t, tag);
    put(t, (uint32_t)fx_physics_body_count(s->world));
    put(t, (uint32_t)fx_physics_touching_count(s->world));
    put(t, (uint32_t)fx_physics_awake_count(s->world));
    put(t, (uint32_t)fx_physics_colour_count(s->world));
    put(t, s->begins);
    put(t, s->ends);
    for (size_t i = 0; i < s->body_count; i++) {
        const fx_physics_body_data *b = fx_physics_body_get(s->world, s->bodies[i]);
        if (!b) {
            put(t, 0xFFFFFFFFu);
            continue;
        }
        putf(t, b->center.x);
        putf(t, b->center.y);
        putf(t, b->angle);
        putf(t, b->linear_velocity.x);
        putf(t, b->linear_velocity.y);
        putf(t, b->angular_velocity);
        put(t, b->awake);
    }
    for (size_t i = 0; i < s->joint_count; i++) {
        vec2 force;
        float torque;
        if (!fx_physics_joint_reaction(s->world, s->joints[i], &force, &torque)) {
            put(t, 0xFFFFFFFFu);
            continue;
        }
        putf(t, force.x);
        putf(t, force.y);
        putf(t, torque);
    }
}

static void run(scene *s, uint32_t id, uint32_t frames, uint32_t every) {
    for (uint32_t f = 1; f <= frames; f++) {
        step(s);
        if (f % every == 0) dump(s, id * 1000 + f / every);
    }
}

static void close_scene(scene *s) { fx_physics_world_destroy(s->world); }

static void put_hit(scene *s, bool found, const fx_physics_hit *h) {
    if (!found) {
        put(s->out, 0xFFFFFFFFu);
        return;
    }
    put(s->out, shape_index(s, h->shape));
    putf(s->out, h->point.x);
    putf(s->out, h->point.y);
    putf(s->out, h->normal.x);
    putf(s->out, h->normal.y);
    putf(s->out, h->fraction);
}

/* 1: a pile of every kind of shape on a floor between walls. */
static void pile(struct fx_jobs_jobs *jobs, trace *out) {
    scene s;
    open_scene(&s, NULL, jobs, out);
    fx_physics_body ground = static_at(&s, v(0, 0));
    add_geometry(&s, ground, fx_physics_offset_box(20, 0.5f, v(0, 10), 0));
    add_geometry(&s, ground, fx_physics_offset_box(0.5f, 10, v(-20, 0), 0));
    add_geometry(&s, ground, fx_physics_offset_box(0.5f, 10, v(20, 0), 0));
    add_geometry(&s, ground, fx_physics_offset_box(5, 0.3f, v(5, 4), 0.3f));
    for (int i = 0; i < 120; i++) {
        float fi = (float)i;
        float x = -15 + rnd() * 30;
        fx_physics_body_def d = body_def(FX_PHYSICS_DYNAMIC, v(x, -2 - fi * 0.4f));
        d.angle = rnd() * 6;
        fx_physics_body b = add_body(&s, &d);
        switch (i % 5) {
        case 0: {
            fx_physics_shape_def sd = shape_def(circle(0.2f + rnd() * 0.3f));
            sd.material.restitution = 0.3f;
            add_shape(&s, b, &sd);
            break;
        }
        case 1: {
            float hw = 0.2f + rnd() * 0.3f;
            float hh = 0.2f + rnd() * 0.3f;
            add_geometry(&s, b, box(hw, hh));
            break;
        }
        case 2: add_geometry(&s, b, capsule(v(-0.3f, 0), v(0.3f, 0), 0.15f + rnd() * 0.1f)); break;
        case 3: {
            float a = 0.2f + rnd() * 0.2f;
            float c = 0.2f + rnd() * 0.2f;
            vec2 pts[] = { v(-a, -c), v(a, -c), v(1.3f * a, 0.2f * c), v(0.3f * a, c), v(-a, 0.6f * c), v(0, 0) };
            fx_physics_geometry g;
            FX_REQUIRE(fx_physics_polygon_from_points(pts, 6, &g) == FX_PHYSICS_OK);
            add_geometry(&s, b, g);
            break;
        }
        default: {
            fx_physics_shape_def sd = shape_def(box(0.3f, 0.1f));
            sd.material.friction = 0.2f;
            sd.material.density = 2;
            add_shape(&s, b, &sd);
            sd = shape_def(fx_physics_circle_geometry(v(0.3f, 0), 0.15f));
            sd.material.friction = 0.2f;
            sd.material.density = 2;
            add_shape(&s, b, &sd);
        }
        }
    }
    run(&s, 1, 300, 50);
    close_scene(&s);
}

/* 2: things sliding over a floor of tiles, then queries against it. */
static void level(struct fx_jobs_jobs *jobs, trace *out) {
    scene s;
    open_scene(&s, NULL, jobs, out);
    for (int i = 0; i < 200; i++) {
        float y = (i >= 120 && i < 140) ? 4.5f : 5.0f;
        add_geometry(&s, static_at(&s, v(-50 + (float)i * 0.5f, y)), box(0.25f, 0.25f));
    }
    for (int k = 0; k < 30; k++) {
        fx_physics_body_def d = body_def(FX_PHYSICS_DYNAMIC, v(-45 + (float)k * 2.5f, 4));
        d.linear_velocity = v(5 + rnd() * 5, 0);
        fx_physics_body b = add_body(&s, &d);
        if (k % 3 == 0) add_geometry(&s, b, box(0.2f, 0.2f));
        else if (k % 3 == 1) add_geometry(&s, b, circle(0.2f));
        else add_geometry(&s, b, capsule(v(-0.2f, 0), v(0.2f, 0), 0.1f));
    }
    run(&s, 2, 240, 40);

    put(out, 2900);
    fx_physics_query_options none;
    fx_physics_query_options_init(&none);
    for (int i = 0; i < 32; i++) {
        fx_physics_hit h;
        float tx = rnd() * 4 - 2;
        bool found = fx_physics_cast_ray(s.world, v(-50 + (float)i * 3.1f, -2), v(tx, 12), &none, &h);
        put_hit(&s, found, &h);
    }
    for (int i = 0; i < 16; i++) {
        vec2 p = v(-49 + (float)i * 6.3f, 4.6f + rnd() * 0.8f);
        fx_physics_shape sh = fx_physics_overlap_point(s.world, p);
        put(out, sh ? shape_index(&s, sh) : 0xFFFFFFFFu);
    }
    fx_physics_geometry qbox = box(0.2f, 0.3f);
    fx_physics_geometry qcap = capsule(v(0, -0.2f), v(0, 0.2f), 0.15f);
    fx_physics_query_options near = none;
    near.margin = 0.01f;
    for (int i = 0; i < 16; i++) {
        const fx_physics_geometry *g = i % 2 == 0 ? &qbox : &qcap;
        float angle = rnd();
        float tx = rnd() * 6 - 3;
        fx_physics_hit h;
        bool found = fx_physics_cast_shape(s.world, g, fx_physics_transform_make(v(-48 + (float)i * 6, 2), angle), v(tx, 6), &near, &h);
        put_hit(&s, found, &h);
    }
    fx_physics_overlap found[16];
    near.margin = 0.02f;
    for (int i = 0; i < 12; i++) {
        fx_physics_geometry g = box(0.4f, 0.4f);
        vec2 p = v(-47 + (float)i * 8, 4.5f + rnd() * 0.3f);
        size_t n = fx_physics_overlap_shape(s.world, &g, fx_physics_transform_make(p, 0), &near, found, 16);
        put(out, (uint32_t)n);
        for (size_t k = 0; k < n; k++) {
            put(out, shape_index(&s, found[k].shape));
            putf(out, found[k].normal.x);
            putf(out, found[k].normal.y);
            putf(out, found[k].depth);
        }
    }
    close_scene(&s);
}

/* 3: every kind of joint. */
static void joints(struct fx_jobs_jobs *jobs, trace *out) {
    scene s;
    open_scene(&s, NULL, jobs, out);
    fx_physics_body ground = static_at(&s, v(0, 0));
    add_geometry(&s, ground, fx_physics_offset_box(30, 1, v(0, 50), 0));
    add_geometry(&s, ground, fx_physics_offset_box(6, 0.2f, v(16, -3.5f), 0));

    fx_physics_body a = dynamic_at(&s, v(-10, -5));
    add_geometry(&s, a, box(0.3f, 0.3f));
    fx_physics_joint_def d = joint_def(FX_PHYSICS_JOINT_DISTANCE, ground, a, v(-10, -8));
    d.anchor_b = v(-10, -5);
    d.has_spring = true;
    d.spring = (fx_physics_spring){ 2, 0.5f };
    d.min_length = 2;
    d.max_length = 4;
    add_joint(&s, &d);

    fx_physics_body prev = ground;
    for (int i = 0; i < 8; i++) {
        float fi = (float)i;
        fx_physics_body link = dynamic_at(&s, v(-6 + fi + 0.5f, -8));
        add_geometry(&s, link, capsule(v(-0.5f, 0), v(0.5f, 0), 0.1f));
        revolute(&s, prev, link, v(-6 + fi, -8));
        prev = link;
    }

    fx_physics_body arm = dynamic_at(&s, v(0, -8));
    add_geometry(&s, arm, box(1, 0.1f));
    d = joint_def(FX_PHYSICS_JOINT_REVOLUTE, ground, arm, v(0, -8));
    d.has_limit = true, d.lower = -0.5f, d.upper = 0.5f;
    d.has_motor = true, d.motor_speed = 1, d.max_motor = 50;
    add_joint(&s, &d);

    fx_physics_body slider = dynamic_at(&s, v(4, -8));
    add_geometry(&s, slider, box(0.4f, 0.4f));
    d = joint_def(FX_PHYSICS_JOINT_PRISMATIC, ground, slider, v(4, -8));
    d.axis = v(0.6f, 0.8f);
    d.has_limit = true, d.lower = -1, d.upper = 2;
    d.has_motor = true, d.motor_speed = 0.5f, d.max_motor = 20;
    d.has_spring = true, d.spring = (fx_physics_spring){ 1, 0.3f };
    add_joint(&s, &d);

    fx_physics_body w1 = dynamic_at(&s, v(8, -8));
    add_geometry(&s, w1, box(0.5f, 0.2f));
    fx_physics_body w2 = dynamic_at(&s, v(9, -8));
    add_geometry(&s, w2, box(0.5f, 0.2f));
    d = joint_def(FX_PHYSICS_JOINT_WELD, w1, w2, v(8.5f, -8));
    d.has_spring = true, d.spring = (fx_physics_spring){ 5, 0.5f };
    d.has_angular_spring = true, d.angular_spring = (fx_physics_spring){ 3, 0.5f };
    add_joint(&s, &d);
    revolute(&s, ground, w1, v(7.5f, -8));
    fx_physics_body w3 = dynamic_at(&s, v(10, -8));
    add_geometry(&s, w3, box(0.5f, 0.2f));
    d = joint_def(FX_PHYSICS_JOINT_WELD, w2, w3, v(9.5f, -8));
    add_joint(&s, &d);

    fx_physics_body ball = dynamic_at(&s, v(12, -8));
    add_geometry(&s, ball, circle(0.5f));
    d = joint_def(FX_PHYSICS_JOINT_MOUSE, ball, 0, v(13, -9));
    d.has_max_force = true, d.max_force = 100;
    add_joint(&s, &d);

    fx_physics_body chassis = dynamic_at(&s, v(16, -5));
    add_geometry(&s, chassis, box(1, 0.25f));
    fx_physics_body wa = dynamic_at(&s, v(15.3f, -4.5f));
    add_geometry(&s, wa, circle(0.4f));
    fx_physics_body wb = dynamic_at(&s, v(16.7f, -4.5f));
    add_geometry(&s, wb, circle(0.4f));
    d = joint_def(FX_PHYSICS_JOINT_WHEEL, chassis, wa, v(15.3f, -4.5f));
    d.axis = v(0, 1);
    d.has_motor = true, d.motor_speed = 2, d.max_motor = 20;
    add_joint(&s, &d);
    d = joint_def(FX_PHYSICS_JOINT_WHEEL, chassis, wb, v(16.7f, -4.5f));
    d.axis = v(0, 1);
    d.has_limit = true, d.lower = -0.2f, d.upper = 0.2f;
    add_joint(&s, &d);

    fx_physics_body bob = dynamic_at(&s, v(20, -8));
    add_geometry(&s, bob, circle(0.3f));
    d = joint_def(FX_PHYSICS_JOINT_DISTANCE, ground, bob, v(20, -11));
    d.anchor_b = v(20, -8);
    d.collide_connected = true;
    add_joint(&s, &d);
    fx_physics_body bob2 = dynamic_at(&s, v(22, -8));
    add_geometry(&s, bob2, circle(0.3f));
    d = joint_def(FX_PHYSICS_JOINT_DISTANCE, bob, bob2, v(20, -8));
    d.anchor_b = v(22, -8);
    d.has_length = true, d.length = 1.5f;
    d.has_spring = true, d.spring = (fx_physics_spring){ 4, 0.1f };
    add_joint(&s, &d);

    run(&s, 3, 240, 40);
    close_scene(&s);
}

/* 4: bullets and fast bodies against thin walls. */
static void bullets(struct fx_jobs_jobs *jobs, trace *out) {
    scene s;
    open_scene(&s, NULL, jobs, out);
    fx_physics_body ground = static_at(&s, v(0, 0));
    add_geometry(&s, ground, fx_physics_offset_box(30, 0.5f, v(0, 5), 0));
    add_geometry(&s, ground, fx_physics_offset_box(0.05f, 3, v(10, -2), 0));
    for (int i = 0; i < 4; i++) {
        float fi = (float)i;
        fx_physics_body_def d = body_def(FX_PHYSICS_DYNAMIC, v(0, -4 + fi * 1.2f));
        d.linear_velocity = v(300 + fi * 50, 0);
        d.gravity_scale = 0;
        d.bullet = true;
        add_geometry(&s, add_body(&s, &d), circle(0.1f));
        d = body_def(FX_PHYSICS_DYNAMIC, v(-5, -4.5f + fi * 1.2f));
        d.linear_velocity = v(250, 10);
        d.angular_velocity = 20;
        add_geometry(&s, add_body(&s, &d), box(0.1f, 0.1f));
    }
    fx_physics_body_def d = body_def(FX_PHYSICS_DYNAMIC, v(10, -10));
    d.gravity_scale = 0;
    add_geometry(&s, add_body(&s, &d), box(0.05f, 1));
    d = body_def(FX_PHYSICS_DYNAMIC, v(0, -10));
    d.linear_velocity = v(400, 0);
    d.gravity_scale = 0;
    d.bullet = true;
    add_geometry(&s, add_body(&s, &d), circle(0.08f));
    d = body_def(FX_PHYSICS_DYNAMIC, v(-10, -40));
    d.linear_velocity = v(0, 200);
    add_geometry(&s, add_body(&s, &d), capsule(v(-0.3f, 0), v(0.3f, 0), 0.05f));
    run(&s, 4, 60, 10);
    close_scene(&s);
}

/* 5: one-way platforms, from above and below. */
static void one_way(struct fx_jobs_jobs *jobs, trace *out) {
    scene s;
    open_scene(&s, NULL, jobs, out);
    add_geometry(&s, static_at(&s, v(0, 0)), fx_physics_offset_box(20, 0.5f, v(0, 10), 0));
    fx_physics_shape_def p = shape_def(box(5, 0.2f));
    p.one_way = true;
    add_shape(&s, static_at(&s, v(0, 0)), &p);
    fx_physics_body_def td = body_def(FX_PHYSICS_STATIC, v(12, 2));
    td.angle = 0.4f;
    fx_physics_shape_def q = shape_def(box(3, 0.1f));
    q.one_way = true;
    q.one_way_direction = v(0, 1);
    add_shape(&s, add_body(&s, &td), &q);
    for (int i = 0; i < 5; i++) {
        float fi = (float)i;
        add_geometry(&s, dynamic_at(&s, v(-3 + fi * 1.5f, -3)), box(0.3f, 0.3f));
        fx_physics_body_def d = body_def(FX_PHYSICS_DYNAMIC, v(-3 + fi * 1.5f, 3));
        d.linear_velocity = v(0, -12);
        add_geometry(&s, add_body(&s, &d), circle(0.3f));
        add_geometry(&s, dynamic_at(&s, v(10 + fi, -2)), capsule(v(-0.2f, 0), v(0.2f, 0), 0.15f));
    }
    run(&s, 5, 180, 30);
    close_scene(&s);
}

/* 6: kinematic, sensors, filters, exceptions, bounce, damping, teleport,
 * forces, removal. */
static void misc(struct fx_jobs_jobs *jobs, trace *out) {
    scene s;
    open_scene(&s, NULL, jobs, out);
    add_geometry(&s, static_at(&s, v(0, 0)), fx_physics_offset_box(40, 0.5f, v(0, 10), 0));
    fx_physics_body_def d = body_def(FX_PHYSICS_KINEMATIC, v(-10, 5));
    d.linear_velocity = v(2, 0);
    d.angular_velocity = 0.5f;
    add_geometry(&s, add_body(&s, &d), box(2, 0.2f));
    for (int i = 0; i < 4; i++) add_geometry(&s, dynamic_at(&s, v(-10 + (float)i * 0.7f, 3)), box(0.3f, 0.3f));
    fx_physics_shape_def sd = shape_def(circle(2));
    sd.sensor = true;
    add_shape(&s, static_at(&s, v(0, 3)), &sd);
    add_geometry(&s, dynamic_at(&s, v(0, -2)), circle(0.3f));

    for (int i = 0; i < 2; i++) {
        fx_physics_shape_def g = shape_def(box(0.4f, 0.4f));
        g.filter.group = -1;
        add_shape(&s, dynamic_at(&s, v(5, -(float)i)), &g);
    }
    fx_physics_shape_def d1 = shape_def(box(0.4f, 0.4f));
    d1.filter.category = 2, d1.filter.mask = 1;
    add_shape(&s, dynamic_at(&s, v(7, 0)), &d1);
    fx_physics_shape_def d2 = shape_def(box(0.4f, 0.4f));
    d2.filter.category = 4, d2.filter.mask = 4;
    add_shape(&s, dynamic_at(&s, v(7, -1)), &d2);
    fx_physics_body e1 = dynamic_at(&s, v(9, 0));
    add_geometry(&s, e1, box(0.4f, 0.4f));
    fx_physics_body e2 = dynamic_at(&s, v(9, -1));
    add_geometry(&s, e2, box(0.4f, 0.4f));
    FX_REQUIRE(fx_physics_collision_exception_add(s.world, e1, e2) == FX_PHYSICS_OK);

    fx_physics_shape_def bd = shape_def(circle(0.5f));
    bd.material.restitution = 0.9f;
    add_shape(&s, dynamic_at(&s, v(12, -5)), &bd);
    d = body_def(FX_PHYSICS_DYNAMIC, v(14, -5));
    d.linear_damping = 2, d.angular_damping = 1, d.angular_velocity = 5;
    add_geometry(&s, add_body(&s, &d), box(0.3f, 0.5f));
    fx_physics_body tele = dynamic_at(&s, v(16, -2));
    add_geometry(&s, tele, box(0.3f, 0.3f));
    fx_physics_body pushed = dynamic_at(&s, v(18, -2));
    add_geometry(&s, pushed, box(0.4f, 0.2f));
    fx_physics_body doomed = dynamic_at(&s, v(20, -2));
    add_geometry(&s, doomed, box(0.3f, 0.3f));
    fx_physics_body two = dynamic_at(&s, v(22, -2));
    add_geometry(&s, two, box(0.3f, 0.3f));
    fx_physics_shape extra = add_geometry(&s, two, fx_physics_circle_geometry(v(0.5f, 0), 0.3f));
    d = body_def(FX_PHYSICS_DYNAMIC, v(24, -2));
    d.angle = 0.3f, d.fixed_rotation = true;
    add_geometry(&s, add_body(&s, &d), box(0.5f, 0.2f));
    d = body_def(FX_PHYSICS_DYNAMIC, v(26, 0));
    d.gravity_scale = -0.5f;
    add_geometry(&s, add_body(&s, &d), circle(0.25f));
    d = body_def(FX_PHYSICS_DYNAMIC, v(28, 8));
    d.allow_sleep = false;
    fx_physics_body awake = add_body(&s, &d);
    add_geometry(&s, awake, box(0.3f, 0.3f));
    fx_physics_body hinge = dynamic_at(&s, v(30, 8));
    add_geometry(&s, hinge, box(0.3f, 0.3f));
    revolute(&s, awake, hinge, v(29, 8));

    for (uint32_t f = 1; f <= 240; f++) {
        fx_physics_body_data *b = fx_physics_body_get(s.world, pushed);
        if (f < 60) {
            fx_physics_body_apply_force(b, v(5, 0));
            fx_physics_body_apply_torque(b, 2);
        }
        if (f == 30) fx_physics_body_apply_impulse(b, v(0, -5), v(b->center.x + 0.1f, b->center.y + 0.0f));
        if (f == 40) fx_physics_body_apply_angular_impulse(b, 0.5f);
        if (f >= 10 && f < 20) fx_physics_body_apply_force_at(b, v(0, -3), v(b->center.x + 0.2f, b->center.y + 0.0f));
        if (f == 60) fx_physics_body_set_transform(fx_physics_body_get(s.world, tele), v(17, -6), 0.5f);
        if (f == 70) fx_physics_shape_remove(s.world, extra);
        if (f == 90) fx_physics_body_destroy(s.world, doomed);
        if (f == 120) fx_physics_collision_exception_remove(s.world, e1, e2);
        step(&s);
        if (f % 30 == 0) dump(&s, 6000 + f / 30);
    }
    close_scene(&s);
}

/* 7: big units, more substeps and other mixes. */
static void units(struct fx_jobs_jobs *jobs, trace *out) {
    fx_physics_settings st;
    fx_physics_settings_init(&st);
    st.units_per_metre = 100;
    st.substeps = 8;
    st.friction_mix = FX_PHYSICS_MIX_MINIMUM;
    st.restitution_mix = FX_PHYSICS_MIX_SUM_CLAMPED;
    st.filter_rule = FX_PHYSICS_FILTER_EITHER;
    st.enable_sleep = false;
    st.contact_hertz = 20;
    scene s;
    open_scene(&s, &st, jobs, out);
    add_geometry(&s, static_at(&s, v(0, 0)), fx_physics_offset_box(2000, 50, v(0, 1000), 0));
    for (int i = 0; i < 40; i++) {
        float x = -1000 + rnd() * 2000;
        fx_physics_body_def d = body_def(FX_PHYSICS_DYNAMIC, v(x, -200 - (float)i * 40));
        d.angle = rnd() * 3;
        fx_physics_body b = add_body(&s, &d);
        fx_physics_geometry g;
        if (i % 2 == 0) {
            float hw = 20 + rnd() * 20;
            float hh = 20 + rnd() * 20;
            g = box(hw, hh);
        } else {
            g = circle(20 + rnd() * 20);
        }
        fx_physics_shape_def sd = shape_def(g);
        sd.material.restitution = rnd() * 0.5f;
        sd.material.friction = rnd();
        add_shape(&s, b, &sd);
    }
    run(&s, 7, 200, 50);
    close_scene(&s);
}

/* 8: sideways gravity, no continuous, other tolerances. */
static void tuned(struct fx_jobs_jobs *jobs, trace *out) {
    fx_physics_settings st;
    fx_physics_settings_init(&st);
    st.has_gravity = true, st.gravity = v(2, 12);
    st.enable_continuous = false;
    st.restitution_threshold = 0.5f;
    st.linear_slop = 0.01f;
    st.max_push_speed = 2;
    st.joint_hertz = 30;
    st.joint_damping_ratio = 1;
    st.contact_damping_ratio = 5;
    st.sleep_threshold = 0.1f;
    st.time_to_sleep = 0.25f;
    scene s;
    open_scene(&s, &st, jobs, out);
    fx_physics_body ground = static_at(&s, v(0, 0));
    add_geometry(&s, ground, fx_physics_offset_box(15, 0.5f, v(0, 10), 0));
    add_geometry(&s, ground, fx_physics_offset_box(0.5f, 8, v(15, 2), 0));
    for (int i = 0; i < 40; i++) {
        float x = -10 + rnd() * 20;
        fx_physics_body_def d = body_def(FX_PHYSICS_DYNAMIC, v(x, -(float)i * 0.5f));
        d.linear_velocity = v(rnd() * 4 - 2, 0);
        fx_physics_body b = add_body(&s, &d);
        if (i % 3 == 0) add_geometry(&s, b, box(0.25f, 0.25f));
        else if (i % 3 == 1) add_geometry(&s, b, circle(0.25f));
        else add_geometry(&s, b, capsule(v(0, -0.2f), v(0, 0.2f), 0.15f));
    }
    fx_physics_body pa = dynamic_at(&s, v(-12, -3));
    add_geometry(&s, pa, box(0.3f, 0.3f));
    fx_physics_body pb = dynamic_at(&s, v(-11, -3));
    add_geometry(&s, pb, box(0.3f, 0.3f));
    revolute(&s, pa, pb, v(-11.5f, -3));
    run(&s, 8, 240, 40);
    close_scene(&s);
}

static void run_all(struct fx_jobs_jobs *jobs, trace *out) {
    rng = 0x1234567u;
    pile(jobs, out);
    level(jobs, out);
    joints(jobs, out);
    bullets(jobs, out);
    one_way(jobs, out);
    misc(jobs, out);
    units(jobs, out);
    tuned(jobs, out);
    put(out, 0xE0F0E0F0u);
}

/* The tag of the checkpoint a word falls in, for a message that says where. */
static uint32_t tag_before(const uint32_t *words, size_t at) {
    while (at > 0) {
        at--;
        uint32_t w = words[at];
        if (w >= 1001 && w <= 8999 && (w % 1000 != 0 || w == 2900)) return w;
    }
    return 0;
}

static void compare(const trace *got, const uint32_t *want, size_t want_count, const char *label) {
    size_t n = got->count < want_count ? got->count : want_count;
    for (size_t i = 0; i < n; i++) {
        if (got->words[i] != want[i]) {
            fprintf(stderr, "%s: word %zu (near checkpoint %u) is %08x, the Zig library wrote %08x\n", label, i,
                    tag_before(want, i), got->words[i], want[i]);
            fx_test_failures++;
            return;
        }
    }
    if (got->count != want_count) {
        fprintf(stderr, "%s: %zu words, the Zig library wrote %zu\n", label, got->count, want_count);
        fx_test_failures++;
    }
}

void physics_scenes_check(const char *fixture) {
    FILE *file = fopen(fixture, "rb");
    FX_REQUIRE(file);
    fseek(file, 0, SEEK_END);
    long size = ftell(file);
    fseek(file, 0, SEEK_SET);
    uint32_t *want = malloc((size_t)size);
    FX_REQUIRE(want && fread(want, 1, (size_t)size, file) == (size_t)size);
    fclose(file);
    size_t want_count = (size_t)size / 4;

    trace alone = { 0 };
    run_all(NULL, &alone);
    compare(&alone, want, want_count, "scenes on one thread");

    fx_jobs_options options;
    fx_jobs_options_init(&options);
    options.workers = 3;
    struct fx_jobs_jobs *jobs;
    FX_REQUIRE(fx_jobs_create(&options, &jobs) == FX_JOBS_OK);
    trace threaded = { 0 };
    run_all(jobs, &threaded);
    compare(&threaded, want, want_count, "scenes on four threads");
    fx_jobs_destroy(jobs);

    free(alone.words);
    free(threaded.words);
    free(want);
}
