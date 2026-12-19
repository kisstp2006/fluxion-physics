/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* The C API from C: shapes, pairs, the world, sleep, sensors, one-way floors,
 * queries, joints and the sweep, as the Zig library's tests asked them; the
 * three things the C core adds; then the scenes, to the bit against the Zig
 * library's trace. */

#include <math.h>
#include <string.h>
#include "physics_scenes.h"
#include "fluxion_test.h"

typedef fx_physics_vec2 vec2;
static vec2 v(float x, float y) { return (vec2){ x, y }; }
static bool near(float a, float b, float tolerance) { return fabsf(a - b) <= tolerance; }
static const float dt = 1.0f / 60.0f;

/* ---- A world to test in --------------------------------------------------- */

static fx_physics_world *world_with(const fx_physics_settings *settings) {
    fx_physics_settings defaults;
    fx_physics_settings_init(&defaults);
    fx_physics_world *w;
    FX_REQUIRE(fx_physics_world_create(settings ? settings : &defaults, &w) == FX_PHYSICS_OK);
    return w;
}
static fx_physics_world *world(void) { return world_with(NULL); }

static fx_physics_body body_at(fx_physics_world *w, uint32_t type, vec2 p) {
    fx_physics_body_def d;
    fx_physics_body_def_init(&d);
    d.type = type;
    d.position = p;
    fx_physics_body b;
    FX_REQUIRE(fx_physics_body_create(w, &d, &b) == FX_PHYSICS_OK);
    return b;
}
static fx_physics_shape shape_with(fx_physics_world *w, fx_physics_body b, const fx_physics_shape_def *d) {
    fx_physics_shape s;
    FX_REQUIRE(fx_physics_shape_add(w, b, d, &s) == FX_PHYSICS_OK);
    return s;
}
static fx_physics_shape shape_on(fx_physics_world *w, fx_physics_body b, fx_physics_geometry g) {
    fx_physics_shape_def d;
    fx_physics_shape_def_init(&d, g);
    return shape_with(w, b, &d);
}
/* A floor 40 wide whose top is at y = top (down is +y). */
static fx_physics_body floor_at(fx_physics_world *w, float top) {
    fx_physics_body f = body_at(w, FX_PHYSICS_STATIC, v(0, top + 0.5f));
    shape_on(w, f, fx_physics_box(20, 0.5f));
    return f;
}
static fx_physics_body ball_at(fx_physics_world *w, vec2 p, float r) {
    fx_physics_body b = body_at(w, FX_PHYSICS_DYNAMIC, p);
    shape_on(w, b, fx_physics_circle_geometry(v(0, 0), r));
    return b;
}
static fx_physics_body crate_at(fx_physics_world *w, vec2 p, float half) {
    fx_physics_body b = body_at(w, FX_PHYSICS_DYNAMIC, p);
    shape_on(w, b, fx_physics_box(half, half));
    return b;
}
static fx_physics_body_data *get(fx_physics_world *w, fx_physics_body b) { return fx_physics_body_get(w, b); }
static void steps(fx_physics_world *w, int n, struct fx_jobs_jobs *jobs) {
    for (int i = 0; i < n; i++) FX_REQUIRE(fx_physics_world_step(w, dt, jobs) == FX_PHYSICS_OK);
}

/* ---- Shapes ----------------------------------------------------------------- */

static void test_shapes(void) {
    /* A box is wound positively, with outward normals. */
    fx_physics_geometry b = fx_physics_box(2, 1);
    FX_CHECK(b.type == FX_PHYSICS_POLYGON && b.polygon.count == 4);
    float area = 0;
    for (uint32_t i = 0; i < 4; i++) {
        vec2 p = b.polygon.vertices[i], q = b.polygon.vertices[(i + 1) % 4];
        area += p.x * q.y - p.y * q.x;
        FX_CHECK(b.polygon.normals[i].x * p.x + b.polygon.normals[i].y * p.y > 0);
    }
    FX_CHECK(near(area, 16, 1e-5f));

    /* A hull of shuffled points with one inside is the box. */
    vec2 pts[] = { v(2, -1), v(0, 0), v(-2, 1), v(2, 1), v(-2, -1) };
    fx_physics_geometry hull;
    FX_CHECK(fx_physics_polygon_from_points(pts, 5, &hull) == FX_PHYSICS_OK);
    FX_CHECK(hull.polygon.count == 4);
    vec2 line[] = { v(0, 0), v(1, 1), v(2, 2) };
    FX_CHECK(fx_physics_polygon_from_points(line, 3, &hull) == FX_PHYSICS_DEGENERATE);
    vec2 many[9];
    for (int i = 0; i < 9; i++) many[i] = v(cosf((float)i * 0.698f), sinf((float)i * 0.698f));
    FX_CHECK(fx_physics_polygon_from_points(many, 9, &hull) == FX_PHYSICS_TOO_MANY_VERTICES);

    /* Mass and inertia as the textbook has them. */
    fx_physics_mass_data m = fx_physics_geometry_mass(&b, 2);
    FX_CHECK(near(m.mass, 16, 1e-4f));
    FX_CHECK(near(m.inertia, 16.0f * (16 + 4) / 12, 1e-3f));
    fx_physics_geometry c = fx_physics_circle_geometry(v(1, 0), 0.5f);
    m = fx_physics_geometry_mass(&c, 1);
    FX_CHECK(near(m.mass, 3.14159265f * 0.25f, 1e-5f) && near(m.center.x, 1, 1e-6f));
    fx_physics_geometry cap = fx_physics_capsule_geometry(v(-1, 0), v(1, 0), 0.5f);
    m = fx_physics_geometry_mass(&cap, 1);
    FX_CHECK(near(m.mass, 2 * 1 + 3.14159265f * 0.25f, 1e-4f));

    /* A box round a turned polygon holds every corner. */
    fx_physics_geometry turned = fx_physics_offset_box(1, 0.5f, v(1, 1), 0.7f);
    fx_physics_transform xf = fx_physics_transform_make(v(3, -2), 1.1f);
    fx_physics_aabb box = fx_physics_geometry_aabb(&turned, xf);
    for (uint32_t i = 0; i < turned.polygon.count; i++) {
        vec2 p = fx_physics_transform_apply(xf, turned.polygon.vertices[i]);
        FX_CHECK(p.x >= box.min.x && p.x <= box.max.x && p.y >= box.min.y && p.y <= box.max.y);
    }

    /* Filters: bits both ways, then a group over them; a sensor needs one. */
    fx_physics_filter a = { 1, 0xFFFFFFFFu, 0 }, top = { 1u << 31, 1u << 31, 0 };
    FX_CHECK(fx_physics_filter_should_collide(a, a));
    FX_CHECK(!fx_physics_filter_should_collide(a, top));
    fx_physics_filter asks = { 1, 1u << 31, 0 }, quiet = { 1u << 31, 0, 0 };
    FX_CHECK(!fx_physics_filter_should_collide(asks, quiet) && fx_physics_filter_should_sense(asks, quiet));
    fx_physics_filter never = { 1, 0xFFFFFFFFu, -3 }, always = { 1, 0, 4 };
    FX_CHECK(!fx_physics_filter_should_collide(never, never));
    FX_CHECK(fx_physics_filter_should_collide(always, always));

    fx_physics_shape_def def;
    fx_physics_shape_def_init(&def, b);
    FX_CHECK(def.material.friction == 0.6f && def.material.density == 1 && def.filter.mask == 0xFFFFFFFFu);
    FX_CHECK(def.material.rolling_resistance == 0 && def.material.tangent_speed == 0 && !def.hit_events);
}

/* ---- Pairs ------------------------------------------------------------------ */

static void test_pairs(void) {
    fx_physics_transform at0 = fx_physics_transform_make(v(0, 0), 0);
    fx_physics_geometry c = fx_physics_circle_geometry(v(0, 0), 1);
    fx_physics_manifold m = fx_physics_collide(&c, at0, &c, fx_physics_transform_make(v(1.5f, 0), 0), 0);
    FX_CHECK(m.count == 1 && near(m.normal.x, 1, 1e-6f) && near(m.points[0].separation, -0.5f, 1e-6f));
    m = fx_physics_collide(&c, at0, &c, fx_physics_transform_make(v(3, 0), 0), 0);
    FX_CHECK(m.count == 0);
    m = fx_physics_collide(&c, at0, &c, fx_physics_transform_make(v(2.05f, 0), 0), 0.1f);
    FX_CHECK(m.count == 1 && near(m.points[0].separation, 0.05f, 1e-5f));

    /* A box on a wider box: two points, the normal towards the top one. */
    fx_physics_geometry wide = fx_physics_box(5, 0.5f), small = fx_physics_box(0.5f, 0.5f);
    m = fx_physics_collide(&wide, at0, &small, fx_physics_transform_make(v(0, -0.99f), 0), 0);
    FX_CHECK(m.count == 2 && near(m.normal.y, -1, 1e-6f));
    /* Turned on a face, it touches at one corner. */
    m = fx_physics_collide(&wide, at0, &small, fx_physics_transform_make(v(0, -1.2f), 0.785f), 0);
    FX_CHECK(m.count == 1);
    /* A lying capsule stands on a face with two points. */
    fx_physics_geometry cap = fx_physics_capsule_geometry(v(-0.5f, 0), v(0.5f, 0), 0.25f);
    m = fx_physics_collide(&wide, at0, &cap, fx_physics_transform_make(v(0, -0.74f), 0), 0);
    FX_CHECK(m.count == 2);

    /* The gap is exact while apart, and the depth while in. */
    vec2 n;
    float gap = fx_physics_separation(&c, at0, &small, fx_physics_transform_make(v(3, 0), 0), &n);
    FX_CHECK(near(gap, 1.5f, 1e-5f) && near(n.x, 1, 1e-5f));
    gap = fx_physics_separation(&c, at0, &small, fx_physics_transform_make(v(1.25f, 0), 0), &n);
    FX_CHECK(near(gap, -0.25f, 1e-5f));
}

/* ---- The world -------------------------------------------------------------- */

static void test_world(void) {
    fx_physics_world *w = world();
    FX_CHECK(fx_physics_world_gravity(w).y == 9.81f);
    /* A step with nothing in it, and a step of no time, do nothing. */
    FX_CHECK(fx_physics_world_step(w, dt, NULL) == FX_PHYSICS_OK);
    floor_at(w, 0);
    fx_physics_body ball = ball_at(w, v(0, -5), 0.5f);
    FX_CHECK(fx_physics_world_step(w, 0, NULL) == FX_PHYSICS_OK);
    FX_CHECK(get(w, ball)->center.y == -5);

    /* A ball dropped on the floor lands on it and stays. */
    steps(w, 180, NULL);
    FX_CHECK(near(get(w, ball)->center.y, -0.5f, 0.02f));
    FX_CHECK(fx_physics_touching_count(w) == 1);

    /* A static body ignores the velocity in its definition. */
    fx_physics_body_def d;
    fx_physics_body_def_init(&d);
    d.type = FX_PHYSICS_STATIC, d.linear_velocity = v(3, 0);
    fx_physics_body still;
    FX_REQUIRE(fx_physics_body_create(w, &d, &still) == FX_PHYSICS_OK);
    FX_CHECK(get(w, still)->linear_velocity.x == 0);

    /* A destroyed body's handle finds nothing, and a new body does not take it. */
    fx_physics_body_destroy(w, still);
    FX_CHECK(fx_physics_body_get(w, still) == NULL);
    fx_physics_body again = body_at(w, FX_PHYSICS_DYNAMIC, v(9, -9));
    FX_CHECK(again != still && fx_physics_body_get(w, still) == NULL);
    fx_physics_body_destroy(w, again);
    fx_physics_body_destroy(w, again);
    FX_CHECK(fx_physics_body_count(w) == 2);
    fx_physics_world_destroy(w);

    /* An impulse off centre spins as well as pushes; mass comes from shapes. */
    w = world();
    fx_physics_body b = crate_at(w, v(0, 0), 0.5f);
    fx_physics_body_data *data = get(w, b);
    FX_CHECK(near(data->mass, 1, 1e-6f) && near(data->inv_mass, 1, 1e-6f));
    fx_physics_body_apply_impulse(data, v(0, -1), v(0.5f, 0));
    FX_CHECK(data->linear_velocity.y == -1 && data->angular_velocity < 0);
    /* ... and is one when they weigh nothing. */
    fx_physics_body empty = body_at(w, FX_PHYSICS_DYNAMIC, v(5, 0));
    fx_physics_shape_def weightless;
    fx_physics_shape_def_init(&weightless, fx_physics_box(1, 1));
    weightless.material.density = 0;
    shape_with(w, empty, &weightless);
    FX_CHECK(get(w, empty)->mass == 1);
    /* Moving the origin moves the centre with it. */
    fx_physics_body off = body_at(w, FX_PHYSICS_DYNAMIC, v(0, 0));
    shape_on(w, off, fx_physics_circle_geometry(v(1, 0), 0.5f));
    fx_physics_body_set_transform(get(w, off), v(2, 3), 1.5707964f);
    FX_CHECK(near(get(w, off)->center.x, 2, 1e-5f) && near(get(w, off)->center.y, 4, 1e-5f));
    fx_physics_world_destroy(w);
}

static void test_stacks(void) {
    /* A tower of ten stands straight and comes to rest asleep. */
    fx_physics_world *w = world();
    floor_at(w, 0);
    fx_physics_body tower[10];
    for (int i = 0; i < 10; i++) tower[i] = crate_at(w, v(0, -0.5f - (float)i * 1.0f), 0.5f);
    steps(w, 300, NULL);
    FX_CHECK(near(get(w, tower[9])->center.x, 0, 0.05f) && near(get(w, tower[9])->center.y, -9.5f, 0.1f));
    FX_CHECK(fx_physics_awake_count(w) == 0);
    /* A ball dropped on it wakes all of it. */
    fx_physics_body ball = ball_at(w, v(0, -12), 0.3f);
    steps(w, 50, NULL);
    FX_CHECK(get(w, tower[0])->awake && get(w, ball)->awake);
    fx_physics_world_destroy(w);

    /* Destroying the bottom of a sleeping stack brings the rest down. */
    w = world();
    floor_at(w, 0);
    fx_physics_body s[3];
    for (int i = 0; i < 3; i++) s[i] = crate_at(w, v(0, -0.5f - (float)i), 0.5f);
    steps(w, 240, NULL);
    FX_CHECK(!get(w, s[2])->awake);
    fx_physics_body_destroy(w, s[0]);
    steps(w, 60, NULL);
    FX_CHECK(near(get(w, s[1])->center.y, -0.5f, 0.05f));

    /* A body that may not sleep keeps its island awake; sleep can be off. */
    fx_physics_body_data *top = get(w, s[2]);
    top->allow_sleep = false;
    fx_physics_body_wake(top);
    steps(w, 120, NULL);
    FX_CHECK(get(w, s[1])->awake);
    fx_physics_world_destroy(w);

    fx_physics_settings st;
    fx_physics_settings_init(&st);
    st.enable_sleep = false;
    w = world_with(&st);
    floor_at(w, 0);
    fx_physics_body box = crate_at(w, v(0, -0.5f), 0.5f);
    steps(w, 240, NULL);
    FX_CHECK(get(w, box)->awake);
    fx_physics_world_destroy(w);
}

static void test_materials(void) {
    /* Restitution brings a ball back up, and none leaves it down. */
    fx_physics_world *w = world();
    floor_at(w, 0);
    fx_physics_body flat = ball_at(w, v(-3, -5), 0.5f);
    fx_physics_body bouncy = body_at(w, FX_PHYSICS_DYNAMIC, v(3, -5));
    fx_physics_shape_def d;
    fx_physics_shape_def_init(&d, fx_physics_circle_geometry(v(0, 0), 0.5f));
    d.material.restitution = 0.9f;
    shape_with(w, bouncy, &d);
    float highest = 0;
    for (int i = 0; i < 120; i++) {
        steps(w, 1, NULL);
        if (i > 70 && get(w, bouncy)->linear_velocity.y < 0) highest = 1;
    }
    FX_CHECK(highest == 1);
    FX_CHECK(near(get(w, flat)->center.y, -0.5f, 0.02f));

    /* Gravity scale, damping, and a body that will not turn. */
    fx_physics_body_def bd;
    fx_physics_body_def_init(&bd);
    bd.position = v(10, -50), bd.gravity_scale = 0, bd.linear_velocity = v(1, 0), bd.linear_damping = 1;
    bd.fixed_rotation = true;
    fx_physics_body floaty;
    FX_REQUIRE(fx_physics_body_create(w, &bd, &floaty) == FX_PHYSICS_OK);
    shape_on(w, floaty, fx_physics_box(0.5f, 0.5f));
    fx_physics_body_apply_torque(get(w, floaty), 100);
    steps(w, 60, NULL);
    FX_CHECK(get(w, floaty)->center.y == -50 && get(w, floaty)->angle == 0);
    FX_CHECK(get(w, floaty)->linear_velocity.x < 0.4f && get(w, floaty)->linear_velocity.x > 0.3f);
    fx_physics_world_destroy(w);
}

static void test_filters_and_sensors(void) {
    fx_physics_world *w = world();
    fx_physics_body ground = floor_at(w, 0);
    /* A shape that asks for nothing falls through. */
    fx_physics_body ghost = body_at(w, FX_PHYSICS_DYNAMIC, v(-5, -1));
    fx_physics_shape_def d;
    fx_physics_shape_def_init(&d, fx_physics_box(0.5f, 0.5f));
    d.filter.mask = 0;
    shape_with(w, ghost, &d);
    /* A collision exception lets a body through until it is taken back. */
    fx_physics_body through = crate_at(w, v(5, -1), 0.5f);
    FX_CHECK(fx_physics_collision_exception_add(w, through, ground) == FX_PHYSICS_OK);
    FX_CHECK(fx_physics_collision_exception_add(w, through, through) == FX_PHYSICS_SAME_BODY);
    FX_CHECK(fx_physics_collision_exception_has(w, ground, through));
    /* A sensor reports what walks in and out and pushes nothing. */
    fx_physics_body area = body_at(w, FX_PHYSICS_STATIC, v(0, -3));
    fx_physics_shape_def_init(&d, fx_physics_box(1, 1));
    d.sensor = true;
    fx_physics_shape trigger = shape_with(w, area, &d);
    fx_physics_body_def kd;
    fx_physics_body_def_init(&kd);
    kd.type = FX_PHYSICS_KINEMATIC, kd.position = v(-4, -3), kd.linear_velocity = v(4, 0);
    fx_physics_body walker;
    FX_REQUIRE(fx_physics_body_create(w, &kd, &walker) == FX_PHYSICS_OK);
    shape_on(w, walker, fx_physics_box(0.25f, 0.25f));
    int began = 0, ended = 0;
    for (int i = 0; i < 150; i++) {
        steps(w, 1, NULL);
        size_t n;
        const fx_physics_contact_event *e = fx_physics_begin_events(w, &n);
        for (size_t k = 0; k < n; k++)
            if (e[k].sensor && (e[k].shape_a == trigger || e[k].shape_b == trigger)) began++;
        e = fx_physics_end_events(w, &n);
        for (size_t k = 0; k < n; k++)
            if (e[k].sensor && (e[k].shape_a == trigger || e[k].shape_b == trigger)) ended++;
    }
    FX_CHECK(began == 1 && ended == 1);
    FX_CHECK(get(w, ghost)->center.y > 5);
    FX_CHECK(get(w, through)->center.y > 5);
    FX_CHECK(get(w, walker)->linear_velocity.x == 4);
    fx_physics_collision_exception_remove(w, through, ground);
    FX_CHECK(!fx_physics_collision_exception_has(w, ground, through));
    fx_physics_world_destroy(w);

    /* With the either rule one asking mask is enough. */
    fx_physics_settings st;
    fx_physics_settings_init(&st);
    st.filter_rule = FX_PHYSICS_FILTER_EITHER;
    w = world_with(&st);
    floor_at(w, 0);
    fx_physics_body asks = body_at(w, FX_PHYSICS_DYNAMIC, v(0, -1));
    fx_physics_shape_def_init(&d, fx_physics_box(0.5f, 0.5f));
    d.filter.category = 2, d.filter.mask = 1;
    shape_with(w, asks, &d);
    steps(w, 60, NULL);
    FX_CHECK(near(get(w, asks)->center.y, -0.5f, 0.05f));
    fx_physics_world_destroy(w);
}

static void test_one_way(void) {
    fx_physics_world *w = world();
    floor_at(w, 10);
    fx_physics_body platform = body_at(w, FX_PHYSICS_STATIC, v(0, 0));
    fx_physics_shape_def d;
    fx_physics_shape_def_init(&d, fx_physics_box(3, 0.1f));
    d.one_way = true;
    shape_with(w, platform, &d);
    fx_physics_body lands = crate_at(w, v(-1, -2), 0.25f);
    fx_physics_body_def bd;
    fx_physics_body_def_init(&bd);
    bd.position = v(1, 2), bd.linear_velocity = v(0, -11);
    fx_physics_body rises;
    FX_REQUIRE(fx_physics_body_create(w, &bd, &rises) == FX_PHYSICS_OK);
    shape_on(w, rises, fx_physics_box(0.25f, 0.25f));
    steps(w, 180, NULL);
    FX_CHECK(near(get(w, lands)->center.y, -0.35f, 0.05f));
    FX_CHECK(near(get(w, rises)->center.y, -0.35f, 0.05f));
    fx_physics_world_destroy(w);
}

static bool count_visit(void *context, fx_physics_shape shape) {
    (void)shape;
    ++*(int *)context;
    return true;
}

static void test_queries(void) {
    fx_physics_world *w = world();
    fx_physics_body ground = floor_at(w, 0);
    fx_physics_body wall = body_at(w, FX_PHYSICS_STATIC, v(5, -2));
    fx_physics_shape wall_shape = shape_on(w, wall, fx_physics_box(0.5f, 2));
    fx_physics_body ball = ball_at(w, v(-3, -3), 0.5f);
    fx_physics_query_options o;
    fx_physics_query_options_init(&o);

    /* Rays and points find what is there. */
    fx_physics_hit h;
    FX_CHECK(fx_physics_cast_ray(w, v(0, -2), v(10, 0), &o, &h) && h.shape == wall_shape);
    FX_CHECK(near(h.point.x, 4.5f, 1e-5f) && near(h.normal.x, -1, 1e-6f) && near(h.fraction, 0.45f, 1e-5f));
    FX_CHECK(fx_physics_cast_ray(w, v(-3, -10), v(0, 20), &o, &h) && h.body == ball);
    o.ignore = ball;
    FX_CHECK(fx_physics_cast_ray(w, v(-3, -10), v(0, 20), &o, &h) && h.body == ground);
    o.ignore = 0;
    FX_CHECK(!fx_physics_cast_ray(w, v(0, -10), v(0, -5), &o, &h));
    FX_CHECK(fx_physics_overlap_point(w, v(5, -2)) == wall_shape);
    FX_CHECK(fx_physics_overlap_point(w, v(0, -5)) == 0);
    int seen = 0;
    fx_physics_overlap_aabb(w, (fx_physics_aabb){ v(-10, -10), v(10, 10) }, count_visit, &seen);
    FX_CHECK(seen == 3);

    /* A shape cast stops short of a wall, slides free along the floor it
     * stands on, and goes into it at nought. */
    fx_physics_geometry box = fx_physics_box(0.25f, 0.25f);
    o.margin = 0.01f;
    FX_CHECK(fx_physics_cast_shape(w, &box, fx_physics_transform_make(v(0, -0.26f), 0), v(10, 0), &o, &h));
    FX_CHECK(h.shape == wall_shape && near(h.fraction * 10, 4.25f - 0.01f, 0.01f));
    FX_CHECK(!fx_physics_cast_shape(w, &box, fx_physics_transform_make(v(0, -0.255f), 0), v(-1, 0), &o, &h));
    FX_CHECK(fx_physics_cast_shape(w, &box, fx_physics_transform_make(v(0, -0.255f), 0), v(0, 1), &o, &h) &&
             h.fraction == 0);
    /* A shape sunk into the floor is told the way out. */
    fx_physics_overlap found[4];
    size_t n = fx_physics_overlap_shape(w, &box, fx_physics_transform_make(v(0, -0.1f), 0), &o, found, 4);
    FX_CHECK(n == 1 && found[0].body == ground && near(found[0].normal.y, -1, 1e-5f));
    FX_CHECK(near(found[0].depth, 0.15f + 0.01f, 1e-4f));
    fx_physics_world_destroy(w);
}

/* ---- Joints ----------------------------------------------------------------- */

static void test_joints(void) {
    fx_physics_world *w = world();
    fx_physics_body ground = floor_at(w, 10);
    /* A pendulum swings about its pin and keeps its length. */
    fx_physics_body bob = ball_at(w, v(3, 0), 0.2f);
    fx_physics_joint_def d;
    fx_physics_joint_def_init(&d, FX_PHYSICS_JOINT_REVOLUTE);
    d.body_a = ground, d.body_b = bob, d.anchor_a = v(0, 0);
    fx_physics_joint pin;
    FX_REQUIRE(fx_physics_joint_create(w, &d, &pin) == FX_PHYSICS_OK);
    float lowest = -100;
    for (int i = 0; i < 120; i++) {
        steps(w, 1, NULL);
        vec2 c = get(w, bob)->center;
        FX_CHECK(near(sqrtf(c.x * c.x + c.y * c.y), 3, 0.02f));
        if (c.y > lowest) lowest = c.y;
    }
    FX_CHECK(lowest > 2.9f);
    vec2 force;
    float torque;
    FX_CHECK(fx_physics_joint_reaction(w, pin, &force, &torque));
    FX_CHECK(fx_physics_joint_get_type(w, pin) == FX_PHYSICS_JOINT_REVOLUTE && fx_physics_joint_count(w) == 1);

    /* A rope pulls only when taut. */
    fx_physics_body hung = ball_at(w, v(-5, -2), 0.2f);
    fx_physics_joint_def_init(&d, FX_PHYSICS_JOINT_DISTANCE);
    d.body_a = ground, d.body_b = hung, d.anchor_a = v(-5, -5), d.anchor_b = v(-5, -2);
    d.has_spring = true, d.spring = (fx_physics_spring){ 0, 0 };
    d.min_length = 0, d.max_length = 4;
    fx_physics_joint rope;
    FX_REQUIRE(fx_physics_joint_create(w, &d, &rope) == FX_PHYSICS_OK);
    steps(w, 120, NULL);
    FX_CHECK(near(get(w, hung)->center.y, -1, 0.03f));

    /* A mouse joint drags a body to the target. */
    fx_physics_body dragged = crate_at(w, v(8, -2), 0.3f);
    fx_physics_joint_def_init(&d, FX_PHYSICS_JOINT_MOUSE);
    d.body_a = dragged, d.anchor_a = v(8, -2); /* grabbed at its centre */
    fx_physics_joint mouse;
    FX_REQUIRE(fx_physics_joint_create(w, &d, &mouse) == FX_PHYSICS_OK);
    fx_physics_joint_set_target(w, mouse, v(9, -4));
    steps(w, 120, NULL);
    vec2 target, held;
    fx_physics_joint_anchors(w, mouse, &target, &held);
    FX_CHECK(near(target.x, held.x, 0.05f) && near(target.y, held.y, 0.05f) && near(held.x, 9, 0.05f));
    /* Let go and it falls back to the floor. */
    fx_physics_joint_destroy(w, mouse);
    steps(w, 120, NULL);
    FX_CHECK(near(get(w, dragged)->center.y, 9.7f, 0.05f));

    /* A motor turns a wheel at its speed. */
    fx_physics_body wheel = ball_at(w, v(14, -2), 0.5f);
    fx_physics_joint_def_init(&d, FX_PHYSICS_JOINT_REVOLUTE);
    d.body_a = ground, d.body_b = wheel, d.anchor_a = v(14, -2);
    d.has_motor = true, d.motor_speed = 3, d.max_motor = 1000;
    fx_physics_joint motor;
    FX_REQUIRE(fx_physics_joint_create(w, &d, &motor) == FX_PHYSICS_OK);
    steps(w, 30, NULL);
    FX_CHECK(near(get(w, wheel)->angular_velocity, 3, 0.01f));
    fx_physics_joint_set_motor(w, motor, true, -2, 1000);
    steps(w, 30, NULL);
    FX_CHECK(near(get(w, wheel)->angular_velocity, -2, 0.01f));

    /* Bad definitions are refused; destroying a body takes its joints. */
    fx_physics_joint_def_init(&d, FX_PHYSICS_JOINT_WELD);
    d.body_a = bob, d.body_b = bob;
    fx_physics_joint bad;
    FX_CHECK(fx_physics_joint_create(w, &d, &bad) == FX_PHYSICS_SAME_BODY);
    d.body_b = 12345;
    FX_CHECK(fx_physics_joint_create(w, &d, &bad) == FX_PHYSICS_NO_SUCH_BODY);
    fx_physics_body_destroy(w, bob);
    FX_CHECK(!fx_physics_joint_exists(w, pin) && fx_physics_joint_exists(w, rope));
    fx_physics_joint_destroy(w, rope);
    FX_CHECK(fx_physics_joint_count(w) == 1);
    fx_physics_world_destroy(w);

    /* Bodies a joint holds do not collide unless it says so. */
    w = world();
    fx_physics_body a = crate_at(w, v(0, 0), 0.5f), b = crate_at(w, v(0.5f, 0), 0.5f);
    fx_physics_joint_def_init(&d, FX_PHYSICS_JOINT_DISTANCE);
    d.body_a = a, d.body_b = b, d.anchor_a = v(0, 0), d.anchor_b = v(0.5f, 0);
    fx_physics_joint rod;
    FX_REQUIRE(fx_physics_joint_create(w, &d, &rod) == FX_PHYSICS_OK);
    steps(w, 2, NULL);
    FX_CHECK(fx_physics_touching_count(w) == 0);
    fx_physics_world_destroy(w);
}

/* ---- The sweep -------------------------------------------------------------- */

static float shot_through_wall(bool continuous) {
    fx_physics_settings st;
    fx_physics_settings_init(&st);
    st.enable_continuous = continuous;
    fx_physics_world *w = world_with(&st);
    fx_physics_body wall = body_at(w, FX_PHYSICS_STATIC, v(10, 0));
    shape_on(w, wall, fx_physics_box(0.05f, 2));
    fx_physics_body_def d;
    fx_physics_body_def_init(&d);
    d.linear_velocity = v(600, 0), d.gravity_scale = 0;
    fx_physics_body shot;
    FX_REQUIRE(fx_physics_body_create(w, &d, &shot) == FX_PHYSICS_OK);
    shape_on(w, shot, fx_physics_circle_geometry(v(0, 0), 0.1f));
    steps(w, 3, NULL);
    float x = get(w, shot)->center.x;
    fx_physics_world_destroy(w);
    return x;
}

static void test_sweep(void) {
    FX_CHECK(shot_through_wall(true) < 10);
    FX_CHECK(shot_through_wall(false) > 10);

    /* A bullet hits a plank that an ordinary fast body goes straight through. */
    for (int bullet = 0; bullet < 2; bullet++) {
        fx_physics_world *w = world();
        fx_physics_body f = body_at(w, FX_PHYSICS_STATIC, v(5, 0.5f));
        shape_on(w, f, fx_physics_box(10, 0.5f));
        fx_physics_body plank = body_at(w, FX_PHYSICS_DYNAMIC, v(5, -1));
        fx_physics_shape_def d;
        fx_physics_shape_def_init(&d, fx_physics_box(0.05f, 1));
        d.material.density = 50;
        shape_with(w, plank, &d);
        steps(w, 120, NULL);
        fx_physics_body_def bd;
        fx_physics_body_def_init(&bd);
        bd.position = v(0, -1.5f), bd.linear_velocity = v(200, 0), bd.gravity_scale = 0, bd.bullet = bullet;
        fx_physics_body shot;
        FX_REQUIRE(fx_physics_body_create(w, &bd, &shot) == FX_PHYSICS_OK);
        fx_physics_shape_def_init(&d, fx_physics_circle_geometry(v(0, 0), 0.03f));
        d.material.density = 20;
        shape_with(w, shot, &d);
        bool passed = false;
        for (int i = 0; i < 60; i++) {
            steps(w, 1, NULL);
            vec2 seen = fx_physics_transform_unapply(get(w, plank)->transform, get(w, shot)->transform.p);
            if (seen.x > 0.05f && fabsf(seen.y) < 1) passed = true;
        }
        FX_CHECK(passed == !bullet);
        FX_CHECK(bullet ? get(w, plank)->transform.p.x > 5.1f : near(get(w, plank)->transform.p.x, 5, 1e-3f));
        fx_physics_world_destroy(w);
    }

    /* A ball dropped from a hundred metres lands on a floor ten centimetres thick. */
    fx_physics_world *w = world();
    fx_physics_body thin = body_at(w, FX_PHYSICS_STATIC, v(0, 0.05f));
    shape_on(w, thin, fx_physics_box(5, 0.05f));
    fx_physics_body ball = ball_at(w, v(0, -100), 0.2f);
    steps(w, 400, NULL);
    FX_CHECK(near(get(w, ball)->center.y, -0.2f, 0.02f));
    fx_physics_world_destroy(w);
}

/* ---- The same with workers and without ------------------------------------- */

static void chain(struct fx_jobs_jobs *jobs, float out[2]) {
    fx_physics_world *w = world();
    fx_physics_body prev = floor_at(w, 50);
    fx_physics_body link = 0;
    for (int i = 0; i < 300; i++) {
        link = crate_at(w, v((float)i * 0.2f, 0), 0.1f);
        fx_physics_joint_def d;
        fx_physics_joint_def_init(&d, FX_PHYSICS_JOINT_REVOLUTE);
        d.body_a = prev, d.body_b = link, d.anchor_a = v((float)i * 0.2f - 0.1f, 0);
        fx_physics_joint j;
        FX_REQUIRE(fx_physics_joint_create(w, &d, &j) == FX_PHYSICS_OK);
        prev = link;
    }
    for (int i = 0; i < 400; i++) crate_at(w, v(-20 + (float)(i % 40), -2 - (float)(i / 40)), 0.3f);
    floor_at(w, 0);
    steps(w, 120, jobs);
    out[0] = get(w, link)->center.x;
    out[1] = get(w, link)->center.y;
    fx_physics_world_destroy(w);
}

static void test_workers(void) {
    fx_jobs_options options;
    fx_jobs_options_init(&options);
    struct fx_jobs_jobs *jobs;
    FX_REQUIRE(fx_jobs_create(&options, &jobs) == FX_JOBS_OK);
    float alone[2], threaded[2];
    chain(NULL, alone);
    chain(jobs, threaded);
    FX_CHECK(memcmp(alone, threaded, sizeof alone) == 0);
    fx_jobs_destroy(jobs);
}

/* ---- What the C core adds ---------------------------------------------------- */

/* A ball rolled along a floor with this rolling resistance; where it stops. */
static float rolled(float resistance) {
    fx_physics_world *w = world();
    fx_physics_body f = body_at(w, FX_PHYSICS_STATIC, v(0, 0.5f));
    fx_physics_shape_def d;
    fx_physics_shape_def_init(&d, fx_physics_box(100, 0.5f));
    d.material.rolling_resistance = resistance;
    shape_with(w, f, &d);
    fx_physics_body ball = ball_at(w, v(0, -0.5f), 0.5f);
    get(w, ball)->linear_velocity = v(4, 0);
    get(w, ball)->angular_velocity = 8;
    steps(w, 300, NULL);
    float x = get(w, ball)->center.x;
    /* A disc: the torque rr m g r against (m + I / r^2) r slows it by rr g / 1.5. */
    float expected = 4 - 5 * resistance * 9.81f / 1.5f;
    FX_CHECK(near(get(w, ball)->linear_velocity.x, expected > 0 ? expected : 0, 0.05f));
    fx_physics_world_destroy(w);
    return x;
}

static void test_rolling_resistance(void) {
    float free_roll = rolled(0), some = rolled(0.05f), much = rolled(0.3f);
    FX_CHECK(free_roll > 19);
    FX_CHECK(some < free_roll && much < some && much > 0);
}

static void test_conveyor(void) {
    fx_physics_world *w = world();
    fx_physics_body belt = body_at(w, FX_PHYSICS_STATIC, v(0, 0.5f));
    fx_physics_shape_def d;
    fx_physics_shape_def_init(&d, fx_physics_box(20, 0.5f));
    d.material.tangent_speed = 2;
    d.material.friction = 1;
    shape_with(w, belt, &d);
    fx_physics_body box = crate_at(w, v(0, -0.25f), 0.25f);
    steps(w, 120, NULL);
    /* The belt's top runs clockwise on the screen: towards +x. */
    FX_CHECK(near(get(w, box)->linear_velocity.x, 2, 0.05f));
    FX_CHECK(get(w, box)->center.x > 2);
    fx_physics_shape_get(w, get(w, belt)->first_shape)->material.tangent_speed = -2;
    steps(w, 120, NULL);
    FX_CHECK(near(get(w, box)->linear_velocity.x, -2, 0.05f));
    fx_physics_world_destroy(w);
}

static void test_hit_events(void) {
    fx_physics_world *w = world();
    fx_physics_body f = body_at(w, FX_PHYSICS_STATIC, v(0, 0.5f));
    fx_physics_shape_def d;
    fx_physics_shape_def_init(&d, fx_physics_box(20, 0.5f));
    d.hit_events = true;
    fx_physics_shape floor_shape = shape_with(w, f, &d);
    fx_physics_body fast = ball_at(w, v(-3, -5), 0.25f);
    fx_physics_body slow = ball_at(w, v(3, -0.26f), 0.25f);
    size_t hits = 0;
    fx_physics_hit_event first = { 0 };
    for (int i = 0; i < 120; i++) {
        steps(w, 1, NULL);
        size_t n;
        const fx_physics_hit_event *e = fx_physics_hit_events(w, &n);
        if (n && !hits) first = e[0];
        hits += n;
    }
    /* The fast ball strikes once; the one set down at rest never does. */
    FX_CHECK(hits == 1);
    FX_CHECK(first.body_a == fast || first.body_b == fast);
    FX_CHECK(first.shape_a == floor_shape || first.shape_b == floor_shape);
    FX_CHECK(first.speed > 9 && first.speed < 11);
    FX_CHECK(near(first.point.x, -3, 0.05f) && near(first.point.y, 0, 0.05f));
    FX_CHECK(near(fabsf(first.normal.y), 1, 1e-4f));
    (void)slow;
    fx_physics_world_destroy(w);

    /* Off by default: nothing is reported. */
    w = world();
    floor_at(w, 0);
    ball_at(w, v(0, -5), 0.25f);
    size_t n = 0;
    for (int i = 0; i < 90; i++) {
        steps(w, 1, NULL);
        fx_physics_hit_events(w, &n);
        FX_CHECK(n == 0);
    }
    fx_physics_world_destroy(w);
}

int main(int argc, char **argv) {
    FX_REQUIRE(argc > 1);
    FX_CHECK(fx_physics_abi_version() == FX_PHYSICS_ABI_VERSION);
    test_shapes();
    test_pairs();
    test_world();
    test_stacks();
    test_materials();
    test_filters_and_sensors();
    test_one_way();
    test_queries();
    test_joints();
    test_sweep();
    test_workers();
    test_rolling_resistance();
    test_conveyor();
    test_hit_events();
    physics_scenes_check(argv[1]);
    return fx_test_result("fluxion_physics.h");
}
