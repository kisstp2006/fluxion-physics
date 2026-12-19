/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* The plane, timed: a step at a hundred, a thousand and ten thousand bodies,
 * on the caller alone and on every core; the broad phase and the narrow phase
 * of the same scene on their own; rays, shape casts and overlaps against a
 * level of tiles; and stacks, for how long they take and whether they stand.
 *
 *   zig build bench                              timings, printed
 *   zig build bench -- --out physics.json        and written as fluxion-bench-v1
 *   zig build bench -- --only step --rounds 5    some of them, fewer times
 *
 * Every scene is built from a fixed seed through the generator the Zig
 * library's bench used (Xoshiro256++ seeded by SplitMix64, and Zig's float),
 * so both build the same scenes and step them from the same start. A step
 * case builds its scene untimed, steps it a while untimed so things touch,
 * then times a run of steps; the figure is per step. Each round repeats until
 * it has taken at least 30 ms; median and 95th percentile of the rounds. */
#include "fluxion_physics.h"
#include "fluxion_jobs.h"
/* The broad phase's sort and sweep, the one a step runs, timed on its own. */
#include "Implementation/fluxion_physics_internal.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
# define WIN32_LEAN_AND_MEAN
# include <windows.h>
static uint64_t now_ns(void) {
    static LARGE_INTEGER f;
    LARGE_INTEGER t;
    if (!f.QuadPart) QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&t);
    return (uint64_t)((double)t.QuadPart * 1e9 / (double)f.QuadPart);
}
#else
# include <time.h>
static uint64_t now_ns(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec;
}
#endif

enum { MAX_ROUNDS = 32, MAX_RESULTS = 32, SETTLE_STEPS = 180, WARM_STEPS = 5, TIMED_STEPS = 10 };
enum { LEVEL_COLUMNS = 120, LEVEL_ROWS = 60, LEVEL_TILES = LEVEL_COLUMNS * LEVEL_ROWS, LEVEL_MOVERS = 300, LEVEL_QUERIES = 1000 };
#define SEED 0x5eed2dull
#define ROUND_NS 30000000ull
#define DT (1.0f / 60.0f)
#define FAIL(what) (fprintf(stderr, "%s failed at %s:%d\n", what, __FILE__, __LINE__), exit(1))
#define TRY(call) do { if ((call) != 0) FAIL(#call); } while (0)

typedef fx_physics_vec2 vec2;
static vec2 v(float x, float y) { return (vec2){ x, y }; }
static volatile uint64_t sink;

/* ---- Zig's DefaultPrng and its float ---------------------------------------- */

typedef struct prng { uint64_t s[4]; } prng;

static uint64_t rotl(uint64_t x, int k) { return x << k | x >> (64 - k); }

static prng prng_init(uint64_t seed) {
    prng r;
    for (int i = 0; i < 4; i++) {
        uint64_t z = (seed += 0x9e3779b97f4a7c15ull);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
        r.s[i] = z ^ (z >> 31);
    }
    return r;
}

static uint64_t next(prng *r) {
    uint64_t *s = r->s, result = rotl(s[0] + s[3], 23) + s[0], t = s[1] << 17;
    s[2] ^= s[0], s[3] ^= s[1], s[1] ^= s[2], s[0] ^= s[3], s[2] ^= t, s[3] = rotl(s[3], 45);
    return result;
}

static int clz64(uint64_t x) { return x ? __builtin_clzll(x) : 64; }

/* std.Random.float(f32): 23 bits of mantissa, the exponent from the rest. */
static float rnd(prng *r) {
    uint64_t bits = next(r);
    int lz = clz64(bits);
    if (lz >= 41) {
        lz = 41 + clz64(next(r));
        if (lz == 41 + 64) lz += __builtin_clz((uint32_t)next(r) | 0x7FF);
    }
    uint32_t word = (uint32_t)(126 - lz) << 23 | (uint32_t)(bits & 0x7FFFFF);
    float f;
    memcpy(&f, &word, sizeof f);
    return f;
}

/* ---- Scenes ------------------------------------------------------------------ */

static fx_physics_world *open_world(bool sleep) {
    fx_physics_settings s;
    fx_physics_settings_init(&s);
    s.enable_sleep = sleep;
    fx_physics_world *w;
    TRY(fx_physics_world_create(&s, &w));
    return w;
}

static fx_physics_body add_body(fx_physics_world *w, uint32_t type, vec2 p, float angle) {
    fx_physics_body_def d;
    fx_physics_body_def_init(&d);
    d.type = type, d.position = p, d.angle = angle;
    fx_physics_body b;
    TRY(fx_physics_body_create(w, &d, &b));
    return b;
}

static void add_shape(fx_physics_world *w, fx_physics_body b, fx_physics_geometry g, float restitution) {
    fx_physics_shape_def d;
    fx_physics_shape_def_init(&d, g);
    d.material.restitution = restitution;
    fx_physics_shape s;
    TRY(fx_physics_shape_add(w, b, &d, &s));
}

static void step(fx_physics_world *w, fx_jobs_jobs *jobs, int n) {
    for (int i = 0; i < n; i++) TRY(fx_physics_world_step(w, DT, jobs));
}

/* Where a body of a heap is and how it moves. */
typedef struct body_state { vec2 position; float angle; vec2 linear_velocity; float angular_velocity; } body_state;

/* A bin as wide as the heap needs, and the heap above it in a grid: balls,
 * boxes and triangles in turn, sizes and turns from the seed; or, given
 * `states`, each body where that says instead. */
static void build_pile(fx_physics_world *w, size_t n, const body_state *states, fx_physics_body *ids) {
    size_t columns = (size_t)sqrtf((float)n * 2);
    if (columns < 8) columns = 8;
    float width = (float)columns * 0.8f;
    add_shape(w, add_body(w, FX_PHYSICS_STATIC, v(0, 1), 0), fx_physics_box(width / 2 + 2, 1), 0);
    size_t rows = (n + columns - 1) / columns;
    float height = (float)rows * 0.8f + 4;
    for (int side = -1; side <= 1; side += 2) {
        fx_physics_body wall = add_body(w, FX_PHYSICS_STATIC, v((float)side * (width / 2 + 1), -height / 2), 0);
        add_shape(w, wall, fx_physics_box(0.5f, height / 2 + 1), 0);
    }
    vec2 triangle[] = { v(-0.3f, 0.2f), v(0.3f, 0.2f), v(0, -0.35f) };
    fx_physics_geometry wedge;
    TRY(fx_physics_polygon_from_points(triangle, 3, &wedge));
    prng r = prng_init(SEED);
    for (size_t k = 0; k < n; k++) {
        float column = (float)(k % columns), row = (float)(k / columns);
        fx_physics_body_def d;
        fx_physics_body_def_init(&d);
        float x = (column - (float)columns / 2 + 0.5f) * 0.8f + rnd(&r) * 0.1f;
        d.position = v(x, -0.5f - row * 0.8f);
        d.angle = rnd(&r) * 6;
        if (states) {
            d.position = states[k].position, d.angle = states[k].angle;
            d.linear_velocity = states[k].linear_velocity, d.angular_velocity = states[k].angular_velocity;
        }
        fx_physics_body b;
        TRY(fx_physics_body_create(w, &d, &b));
        if (ids) ids[k] = b;
        if (k % 3 == 0) {
            add_shape(w, b, fx_physics_circle_geometry(v(0, 0), 0.2f + rnd(&r) * 0.15f), 0.2f);
        } else if (k % 3 == 1) {
            float hw = 0.15f + rnd(&r) * 0.2f;
            add_shape(w, b, fx_physics_box(hw, 0.15f + rnd(&r) * 0.2f), 0);
        } else {
            add_shape(w, b, wedge, 0);
        }
    }
}

/* A heap of n let fall into its bin and settled, with sleep off. */
static body_state *settle(size_t n) {
    fx_physics_world *w = open_world(false);
    fx_physics_body *ids = malloc(n * sizeof *ids);
    body_state *states = malloc(n * sizeof *states);
    if (!ids || !states) FAIL("malloc");
    build_pile(w, n, NULL, ids);
    step(w, NULL, SETTLE_STEPS);
    for (size_t k = 0; k < n; k++) {
        const fx_physics_body_data *b = fx_physics_body_get(w, ids[k]);
        states[k] = (body_state){ b->transform.p, b->angle, b->linear_velocity, b->angular_velocity };
    }
    free(ids);
    fx_physics_world_destroy(w);
    return states;
}

/* A tile map of half-metre tiles, its top at y = 0, a body per tile, and
 * crates and balls dropped onto it. */
static void build_level(fx_physics_world *w) {
    for (int row = 0; row < LEVEL_ROWS; row++)
        for (int c = 0; c < LEVEL_COLUMNS; c++)
            add_shape(w, add_body(w, FX_PHYSICS_STATIC, v((float)c * 0.5f + 0.25f, (float)row * 0.5f + 0.25f), 0),
                      fx_physics_box(0.25f, 0.25f), 0);
    prng r = prng_init(SEED + 1);
    for (int k = 0; k < LEVEL_MOVERS; k++) {
        float x = 1 + rnd(&r) * (LEVEL_COLUMNS * 0.5f - 2);
        float y = -1 - (float)(k / 60) * 0.8f - rnd(&r) * 0.3f;
        fx_physics_body b = add_body(w, FX_PHYSICS_DYNAMIC, v(x, y), rnd(&r) * 6);
        if (k % 2 == 0) {
            float hw = 0.2f + rnd(&r) * 0.1f;
            add_shape(w, b, fx_physics_box(hw, 0.2f + rnd(&r) * 0.1f), 0);
        } else {
            add_shape(w, b, fx_physics_circle_geometry(v(0, 0), 0.15f + rnd(&r) * 0.1f), 0);
        }
    }
}

/* ---- The cases ------------------------------------------------------------------ */

typedef struct context {
    fx_jobs_jobs *jobs;
    const body_state *states; /* a pile's; NULL: the level */
    size_t n;
    fx_physics_world *world;
    /* The phases on their own. */
    aabb *boxes, *sorted;
    uint32_t *order, shape_count;
    fx_physics_geometry *geometries;
    fx_physics_transform *transforms;
    pair *pairs;
    size_t pair_count, pair_capacity, touching;
    /* Queries. */
    vec2 origins[LEVEL_QUERIES], directions[LEVEL_QUERIES];
    size_t hits;
    /* Stacks. */
    bool tower;
    int size;
    fx_physics_body top;
    vec2 top_start;
} context;

typedef void (*op_fn)(context *);

static void step_setup(context *c) {
    c->world = open_world(false);
    if (c->states) build_pile(c->world, c->n, c->states, NULL);
    else build_level(c->world);
    step(c->world, c->jobs, WARM_STEPS);
}
static void step_run(context *c) {
    step(c->world, c->jobs, TIMED_STEPS);
    sink += fx_physics_touching_count(c->world);
}
static void step_teardown(context *c) { fx_physics_world_destroy(c->world); }

static bool keep_pair(void *context_, uint32_t a, uint32_t b) {
    context *c = context_;
    if (c->pair_count == c->pair_capacity) {
        c->pair_capacity = c->pair_capacity ? c->pair_capacity * 2 : 1024;
        c->pairs = realloc(c->pairs, c->pair_capacity * sizeof *c->pairs);
        if (!c->pairs) FAIL("realloc");
    }
    c->pairs[c->pair_count++] = (pair){ a, b };
    return true;
}

static void broad(context *c) {
    c->pair_count = 0;
    for (uint32_t i = 0; i < c->shape_count; i++) c->sorted[i] = c->boxes[c->order[i]];
    sweep_sort_pairs(c->order, c->sorted, c->shape_count, keep_pair, c);
    sink += c->pair_count;
}

static void narrow(context *c) {
    size_t touching = 0;
    for (size_t i = 0; i < c->pair_count; i++) {
        pair p = c->pairs[i];
        fx_physics_manifold m = fx_physics_collide(&c->geometries[p.a], c->transforms[p.a], &c->geometries[p.b], c->transforms[p.b], 0);
        touching += m.count != 0;
    }
    c->touching = touching;
    sink += touching;
}

/* A heap where the timed steps would start, taken apart: the moving shapes'
 * boxes, geometries and places, and the pairs the sweep finds. */
static void phases_init(context *c) {
    fx_physics_world *w = open_world(false);
    build_pile(w, c->n, c->states, NULL);
    step(w, NULL, WARM_STEPS);
    size_t total = fx_physics_shape_count(w);
    c->boxes = malloc(total * sizeof *c->boxes);
    c->sorted = malloc(total * sizeof *c->sorted);
    c->order = malloc(total * sizeof *c->order);
    c->geometries = malloc(total * sizeof *c->geometries);
    c->transforms = malloc(total * sizeof *c->transforms);
    if (!c->boxes || !c->sorted || !c->order || !c->geometries || !c->transforms) FAIL("malloc");
    size_t cursor = 0;
    fx_physics_shape s;
    c->shape_count = 0;
    while (fx_physics_shape_next(w, &cursor, &s)) {
        const fx_physics_body_data *b = fx_physics_body_get(w, fx_physics_shape_body(w, s));
        if (b->type != FX_PHYSICS_DYNAMIC) continue;
        uint32_t k = c->shape_count++;
        c->geometries[k] = fx_physics_shape_get(w, s)->geometry;
        c->transforms[k] = b->transform;
        fx_physics_aabb box = fx_physics_geometry_aabb(&c->geometries[k], b->transform);
        c->boxes[k] = (aabb){ box.min, box.max };
        c->order[k] = k;
    }
    fx_physics_world_destroy(w);
    broad(c); /* sorted once, as the world's sweep is after its first step */
}

static void phases_free(context *c) {
    free(c->boxes), free(c->sorted), free(c->order), free(c->geometries), free(c->transforms), free(c->pairs);
    c->pairs = NULL, c->pair_capacity = 0;
}

static void level_init(context *c) {
    c->world = open_world(true);
    build_level(c->world);
    step(c->world, NULL, 60);
    prng r = prng_init(SEED + 2);
    for (int i = 0; i < LEVEL_QUERIES; i++) {
        float x = rnd(&r) * LEVEL_COLUMNS * 0.5f;
        c->origins[i] = v(x, -6 + rnd(&r) * 5);
        float angle = 0.3f + rnd(&r) * (3.14159265f - 0.6f);
        c->directions[i] = v(cosf(angle) * 20, sinf(angle) * 20);
    }
}

static void rays(context *c) {
    fx_physics_query_options o;
    fx_physics_query_options_init(&o);
    size_t hits = 0;
    fx_physics_hit h;
    for (int i = 0; i < LEVEL_QUERIES; i++) hits += fx_physics_cast_ray(c->world, c->origins[i], c->directions[i], &o, &h);
    c->hits = hits;
    sink += hits;
}

/* A character's capsule carried along each ray's path. */
static void casts(context *c) {
    fx_physics_geometry capsule = fx_physics_capsule_geometry(v(0, -0.3f), v(0, 0.3f), 0.2f);
    fx_physics_query_options o;
    fx_physics_query_options_init(&o);
    o.margin = 0.01f;
    size_t hits = 0;
    fx_physics_hit h;
    for (int i = 0; i < LEVEL_QUERIES; i++) {
        vec2 d = c->directions[i];
        hits += fx_physics_cast_shape(c->world, &capsule, fx_physics_transform_make(c->origins[i], 0), v(d.x * 0.25f, d.y * 0.25f), &o, &h);
    }
    c->hits = hits;
    sink += hits;
}

/* A ball of a metre at each ray's end: what is it in? */
static void overlaps(context *c) {
    fx_physics_geometry ball = fx_physics_circle_geometry(v(0, 0), 0.5f);
    fx_physics_query_options o;
    fx_physics_query_options_init(&o);
    fx_physics_overlap found[64];
    size_t total = 0;
    for (int i = 0; i < LEVEL_QUERIES; i++) {
        vec2 o0 = c->origins[i], d = c->directions[i];
        vec2 at = v(o0.x + d.x * 0.3f, o0.y + d.y * 0.3f);
        total += fx_physics_overlap_shape(c->world, &ball, fx_physics_transform_make(at, 0), &o, found, 64);
    }
    c->hits = total;
    sink += total;
}

enum { STACK_STEPS = 300 };

static void stack_setup(context *c) {
    c->world = open_world(true);
    add_shape(c->world, add_body(c->world, FX_PHYSICS_STATIC, v(0, 1), 0), fx_physics_box(40, 1), 0);
    if (c->tower) {
        for (int row = 0; row < c->size; row++) {
            c->top = add_body(c->world, FX_PHYSICS_DYNAMIC, v(0, -0.5f - (float)row), 0);
            add_shape(c->world, c->top, fx_physics_box(0.5f, 0.5f), 0);
        }
    } else {
        for (int row = 0; row < c->size; row++) {
            int across = c->size - row;
            for (int k = 0; k < across; k++) {
                float x = ((float)k - (float)(across - 1) / 2) * 1.0f;
                c->top = add_body(c->world, FX_PHYSICS_DYNAMIC, v(x, -0.5f - (float)row), 0);
                add_shape(c->world, c->top, fx_physics_box(0.5f, 0.5f), 0);
            }
        }
    }
    c->top_start = fx_physics_body_get(c->world, c->top)->transform.p;
}
static void stack_run(context *c) {
    step(c->world, NULL, STACK_STEPS);
    sink += fx_physics_touching_count(c->world);
}

/* ---- A tile map's chunks ------------------------------------------------------- */

/* Sixty-four chunks of sixteen by sixteen sixteen-pixel tiles, each one static
 * body, as an engine builds a tile map's: a run of full tiles one box, and a
 * ramp a triangle hulled from its three corners. Every fourth row a floor, a
 * ramp where x + y is a multiple of seventeen, and each chunk's top left cell
 * full: about sixteen shapes a chunk, the engines' tile bench. */
enum { CHUNK_SIDE = 16, CHUNKS_ACROSS = 8, CHUNKS = CHUNKS_ACROSS * CHUNKS_ACROSS, CHUNK_SHAPES = 64, HULLS = 1000 };
#define TILE 16.0f

typedef struct chunks {
    fx_physics_world *world;
    fx_physics_body bodies[CHUNKS];
    /* Each chunk's shapes made beforehand, to time adding them alone. */
    fx_physics_geometry made[CHUNKS][CHUNK_SHAPES];
    uint32_t made_count[CHUNKS];
    bool prebuilt;
    vec2 corners[HULLS][3];
} chunks;

static chunks tiles;

/* 0 empty, 1 full, 2 a ramp. */
static int tile_kind(int x, int y) {
    if (x % CHUNK_SIDE == 0 && y % CHUNK_SIDE == 0) return 1;
    if (y % 4 == 3) return 1;
    return (x + y) % 17 == 0 ? 2 : 0;
}

/* A chunk's shapes in the order an engine finds them: row by row, a run of
 * full tiles where it starts. */
static uint32_t chunk_shapes(int chunk, fx_physics_geometry *out) {
    int x0 = chunk % CHUNKS_ACROSS * CHUNK_SIDE, y0 = chunk / CHUNKS_ACROSS * CHUNK_SIDE;
    uint32_t n = 0;
    for (int y = y0; y < y0 + CHUNK_SIDE; y++) {
        for (int x = x0; x < x0 + CHUNK_SIDE; x++) {
            int kind = tile_kind(x, y);
            if (kind && n == CHUNK_SHAPES) FAIL("a chunk's shapes");
            if (kind == 2) {
                vec2 corners[] = { v((float)x * TILE, (float)(y + 1) * TILE), v((float)(x + 1) * TILE, (float)y * TILE),
                                   v((float)(x + 1) * TILE, (float)(y + 1) * TILE) };
                TRY(fx_physics_polygon_from_points(corners, 3, &out[n++]));
            } else if (kind == 1) {
                int width = 1;
                while (x + width < x0 + CHUNK_SIDE && tile_kind(x + width, y) == 1) width++;
                out[n++] = fx_physics_offset_box((float)width * TILE / 2, TILE / 2, v(((float)x + (float)width / 2) * TILE, ((float)y + 0.5f) * TILE), 0);
                x += width - 1;
            }
        }
    }
    return n;
}

static fx_physics_body make_chunk(int chunk) {
    fx_physics_body_def d;
    fx_physics_body_def_init(&d);
    d.type = FX_PHYSICS_STATIC, d.user_data = 1;
    fx_physics_body b;
    TRY(fx_physics_body_create(tiles.world, &d, &b));
    fx_physics_geometry built[CHUNK_SHAPES];
    const fx_physics_geometry *shapes = tiles.made[chunk];
    uint32_t count = tiles.made_count[chunk];
    if (!tiles.prebuilt) count = chunk_shapes(chunk, built), shapes = built;
    fx_physics_shape_def s;
    fx_physics_shape_def_init(&s, shapes[0]);
    s.user_data = 1;
    for (uint32_t i = 0; i < count; i++) {
        s.geometry = shapes[i];
        TRY(fx_physics_shape_add(tiles.world, b, &s, NULL));
    }
    return b;
}

static void chunks_make(context *c) {
    (void)c;
    for (int i = 0; i < CHUNKS; i++) tiles.bodies[i] = make_chunk(i);
}
static void chunks_destroy(context *c) {
    (void)c;
    for (int i = 0; i < CHUNKS; i++) fx_physics_body_destroy(tiles.world, tiles.bodies[i]);
}
/* What an engine does when a cell of every chunk changes. */
static void chunks_remake(context *c) {
    (void)c;
    for (int i = 0; i < CHUNKS; i++) {
        fx_physics_body_destroy(tiles.world, tiles.bodies[i]);
        tiles.bodies[i] = make_chunk(i);
    }
}
static void chunks_none(context *c) { (void)c; }

static void hulls(context *c) {
    fx_physics_geometry g;
    size_t made = 0;
    for (int i = 0; i < HULLS; i++) made += fx_physics_polygon_from_points(tiles.corners[i], 3, &g) == FX_PHYSICS_OK;
    c->hits = made;
    sink += made;
}

/* ---- Timing and the fluxion-bench-v1 file ------------------------------------- */

typedef struct result {
    char name[48];
    uint64_t median, p95, iters;
    char extra[200];
} result;

static result results[MAX_RESULTS];
static int result_count, rounds = 9;
static const char *only;

static bool wants(const char *name) { return !only || strstr(name, only); }

static int compare(const void *a, const void *b) {
    uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b;
    return x < y ? -1 : x > y;
}

static double spread(const result *r) { return 100.0 * ((double)r->p95 - (double)r->median) / (double)(r->median ? r->median : 1); }

static result *summarise(const char *name, uint64_t *samples, uint64_t reps, uint64_t per) {
    qsort(samples, (size_t)rounds, sizeof *samples, compare);
    int p95 = (rounds * 95 + 99) / 100 - 1;
    if (p95 > rounds - 1) p95 = rounds - 1;
    result *r = &results[result_count++];
    snprintf(r->name, sizeof r->name, "%s", name);
    r->median = samples[rounds / 2] / per, r->p95 = samples[p95] / per, r->iters = reps * (uint64_t)rounds * per;
    return r;
}

/* op back to back: enough times a round to take 30 ms, once first to warm up
 * and to find how many that is. */
static result *time_repeated(const char *name, context *c, op_fn op) {
    uint64_t start = now_ns();
    op(c);
    uint64_t once = now_ns() - start, reps = ROUND_NS / (once ? once : 1), samples[MAX_ROUNDS];
    if (!reps) reps = 1;
    for (int round = 0; round < rounds; round++) {
        uint64_t t = now_ns();
        for (uint64_t i = 0; i < reps; i++) op(c);
        samples[round] = (now_ns() - t) / reps;
    }
    return summarise(name, samples, reps, 1);
}

/* op timed alone, with setup before and teardown after each one left out of
 * the clock; the figure per one of its `per` steps. */
static result *time_with_setup(const char *name, context *c, op_fn setup, op_fn op, op_fn teardown, uint64_t per) {
    setup(c);
    uint64_t start = now_ns();
    op(c);
    uint64_t once = now_ns() - start, reps = ROUND_NS / (once ? once : 1), samples[MAX_ROUNDS];
    teardown(c);
    if (!reps) reps = 1;
    for (int round = 0; round < rounds; round++) {
        uint64_t total = 0;
        for (uint64_t i = 0; i < reps; i++) {
            setup(c);
            uint64_t t = now_ns();
            op(c);
            total += now_ns() - t;
            teardown(c);
        }
        samples[round] = total / reps;
    }
    return summarise(name, samples, reps, per);
}

static double ns_per(const result *r, uint64_t n) { return (double)r->median / (double)n; }
static double per_second(const result *r, uint64_t n) { return (double)n / ((double)(r->median ? r->median : 1) / 1e9); }

static void report(result *r) {
    printf("%-34s%9.3f ms%9.3f ms%7.1f%%  %s\n", r->name, (double)r->median / 1e6, (double)r->p95 / 1e6, spread(r), r->extra);
    fflush(stdout);
}

static bool write_json(const char *path) {
    FILE *f = fopen(path, "wb");
    if (!f) return false;
#if defined(__x86_64__) || defined(_M_X64)
    const char *arch = "x86_64";
#elif defined(__aarch64__)
    const char *arch = "aarch64";
#else
    const char *arch = "other";
#endif
    fprintf(f, "{\"schema\": \"fluxion-bench-v1\", \"lib\": \"physics\", \"machine\": {\"cpu\": \"native\", \"arch\": \"%s\", \"threads\": %u}, \"optimize\": \"ReleaseFast\", \"rounds\": %d,\n \"results\": [\n",
            arch, fx_jobs_cpu_count(), rounds);
    for (int i = 0; i < result_count; i++) {
        const result *r = &results[i];
        fprintf(f, "  {\"lib\": \"physics\", \"case\": \"%s\", \"better\": \"lower\", \"ns_median\": %llu, \"ns_p95\": %llu, \"bytes\": 0, \"iters\": %llu, \"extra\": {\"spread_pct\": %.2f%s%s}}%s\n",
                r->name, (unsigned long long)r->median, (unsigned long long)r->p95, (unsigned long long)r->iters, spread(r),
                r->extra[0] ? ", " : "", r->extra, i + 1 < result_count ? "," : "");
    }
    fputs(" ]}\n", f);
    fclose(f);
    printf("wrote %s\n", path);
    return true;
}

int main(int argc, char **argv) {
    const char *out_path = NULL;
    for (int i = 1; i < argc; i++) {
        const char *value = i + 1 < argc ? argv[i + 1] : "";
        if (!strcmp(argv[i], "--out")) out_path = value, i++;
        else if (!strcmp(argv[i], "--only")) only = value, i++;
        else if (!strcmp(argv[i], "--rounds")) rounds = atoi(value), i++;
        else if (!strcmp(argv[i], "--quick")) rounds = 5;
        else return fprintf(stderr, "unknown argument: %s\n", argv[i]), 1;
    }
    rounds = rounds < 1 ? 1 : rounds > MAX_ROUNDS ? MAX_ROUNDS : rounds;
    printf("%-34s%12s%12s%8s  %s\n", "case", "median", "p95", "spread", "figures");
    uint32_t all_workers = fx_jobs_cpu_count() - 1;

    /* ---- steps: a heap of balls, boxes and triangles in a bin, never asleep */
    static const struct { size_t n; const char *label; } sizes[] = { { 100, "100" }, { 1000, "1k" }, { 10000, "10k" } };
    body_state *settled[3];
    for (int s = 0; s < 3; s++) settled[s] = settle(sizes[s].n);
    for (int s = 0; s < 3; s++) {
        for (int nth = 0; nth < 2; nth++) {
            uint32_t workers = nth ? all_workers : 0;
            if (nth == 1 && workers == 0) continue;
            char name[48];
            snprintf(name, sizeof name, "step-pile-%s-w%u", sizes[s].label, workers);
            if (!wants(name)) continue;
            fx_jobs_jobs *jobs = NULL;
            if (workers) {
                fx_jobs_options options;
                fx_jobs_options_init(&options);
                options.workers = workers;
                TRY(fx_jobs_create(&options, &jobs));
            }
            context c = { .jobs = jobs, .states = settled[s], .n = sizes[s].n };
            result *r = time_with_setup(name, &c, step_setup, step_run, step_teardown, TIMED_STEPS);
            step_setup(&c);
            step_run(&c);
            size_t touching = fx_physics_touching_count(c.world), colours = fx_physics_colour_count(c.world);
            step_teardown(&c);
            snprintf(r->extra, sizeof r->extra,
                     "\"bodies\": %zu, \"workers\": %u, \"touching\": %zu, \"colours\": %zu, \"steps_per_s\": %.1f, \"ns_per_body\": %.1f",
                     sizes[s].n, jobs ? fx_jobs_worker_count(jobs) : 0, touching, colours, per_second(r, 1), ns_per(r, sizes[s].n));
            report(r);
            if (jobs) fx_jobs_destroy(jobs);
        }
    }

    /* ---- the broad and the narrow phase of the same heaps, on their own */
    for (int s = 1; s < 3; s++) {
        char sweep_name[48], narrow_name[48];
        snprintf(sweep_name, sizeof sweep_name, "broadphase-sweep-%s", sizes[s].label);
        snprintf(narrow_name, sizeof narrow_name, "narrowphase-pairs-%s", sizes[s].label);
        if (!wants(sweep_name) && !wants(narrow_name)) continue;
        context c = { .states = settled[s], .n = sizes[s].n };
        phases_init(&c);
        if (wants(sweep_name)) {
            result *r = time_repeated(sweep_name, &c, broad);
            snprintf(r->extra, sizeof r->extra, "\"bodies\": %zu, \"shapes\": %u, \"pairs\": %zu, \"ns_per_shape\": %.1f",
                     sizes[s].n, c.shape_count, c.pair_count, ns_per(r, c.shape_count));
            report(r);
        }
        if (wants(narrow_name)) {
            result *r = time_repeated(narrow_name, &c, narrow);
            snprintf(r->extra, sizeof r->extra, "\"bodies\": %zu, \"pairs\": %zu, \"touching\": %zu, \"ns_per_pair\": %.1f",
                     sizes[s].n, c.pair_count, c.touching, ns_per(r, c.pair_count));
            report(r);
        }
        phases_free(&c);
    }

    /* ---- the level: 7200 half-metre tiles, each its own body, and 300 crates
     * and balls landed on them */
    {
        static context c;
        if (wants("step-level-7200tiles-300")) {
            context s = { 0 };
            result *r = time_with_setup("step-level-7200tiles-300", &s, step_setup, step_run, step_teardown, TIMED_STEPS);
            snprintf(r->extra, sizeof r->extra, "\"bodies\": %d, \"moving\": %d, \"workers\": 0, \"steps_per_s\": %.1f",
                     LEVEL_TILES + LEVEL_MOVERS, LEVEL_MOVERS, per_second(r, 1));
            report(r);
        }
        static const struct { const char *name, *counted; op_fn op; } queries[] = {
            { "raycast-level-1000", "hits", rays }, { "shapecast-level-1000", "hits", casts }, { "overlap-shape-level-1000", "found", overlaps } };
        bool any = false;
        for (int q = 0; q < 3; q++) any |= wants(queries[q].name);
        if (any) {
            level_init(&c);
            for (int q = 0; q < 3; q++) {
                if (!wants(queries[q].name)) continue;
                result *r = time_repeated(queries[q].name, &c, queries[q].op);
                snprintf(r->extra, sizeof r->extra, "\"queries\": %d, \"%s\": %zu, \"ns_per_query\": %.1f, \"queries_per_s\": %.0f",
                         LEVEL_QUERIES, queries[q].counted, c.hits, ns_per(r, LEVEL_QUERIES), per_second(r, LEVEL_QUERIES));
                report(r);
            }
            fx_physics_world_destroy(c.world);
        }
    }

    /* ---- stacks: five seconds of a pyramid and of a tower, from the start */
    static const struct { bool tower; int size; const char *name; } stacks[] = { { false, 20, "stack-pyramid-20" }, { true, 25, "stack-tower-25" } };
    for (int s = 0; s < 2; s++) {
        if (!wants(stacks[s].name)) continue;
        context c = { .tower = stacks[s].tower, .size = stacks[s].size };
        result *r = time_with_setup(stacks[s].name, &c, stack_setup, stack_run, step_teardown, STACK_STEPS);
        stack_setup(&c);
        stack_run(&c);
        vec2 now = fx_physics_body_get(c.world, c.top)->transform.p;
        int bodies = c.tower ? c.size : c.size * (c.size + 1) / 2;
        snprintf(r->extra, sizeof r->extra,
                 "\"bodies\": %d, \"steps\": %d, \"top_drift_m\": %.4f, \"top_sink_m\": %.4f, \"awake_at_end\": %zu, \"steps_per_s\": %.1f",
                 bodies, STACK_STEPS, fabsf(now.x - c.top_start.x), now.y - c.top_start.y, fx_physics_awake_count(c.world), per_second(r, 1));
        report(r);
        step_teardown(&c);
    }

    /* ---- a tile map's chunks: each one static body, made again */
    static const struct { const char *name; op_fn setup, op, teardown; bool prebuilt; } chunk_cases[] = {
        { "chunk-remade-64", chunks_none, chunks_remake, chunks_none, false },
        { "chunk-destroyed-64", chunks_none, chunks_destroy, chunks_make, false },
        { "chunk-made-64", chunks_destroy, chunks_make, chunks_none, false },
        { "chunk-made-prebuilt-64", chunks_destroy, chunks_make, chunks_none, true } };
    bool any_chunk = wants("hull-triangle-1000");
    for (int k = 0; k < 4; k++) any_chunk |= wants(chunk_cases[k].name);
    if (any_chunk) {
        tiles.world = open_world(true);
        size_t shapes = 0;
        for (int i = 0; i < CHUNKS; i++) shapes += tiles.made_count[i] = chunk_shapes(i, tiles.made[i]);
        chunks_make(NULL);
        for (int k = 0; k < 4; k++) {
            if (!wants(chunk_cases[k].name)) continue;
            tiles.prebuilt = chunk_cases[k].prebuilt;
            context c = { 0 };
            result *r = time_with_setup(chunk_cases[k].name, &c, chunk_cases[k].setup, chunk_cases[k].op, chunk_cases[k].teardown, 1);
            snprintf(r->extra, sizeof r->extra, "\"chunks\": %d, \"shapes\": %zu, \"ns_per_chunk\": %.1f, \"ns_per_shape\": %.1f",
                     CHUNKS, shapes, ns_per(r, CHUNKS), ns_per(r, shapes));
            report(r);
        }
        tiles.prebuilt = false;
        if (fx_physics_body_count(tiles.world) != CHUNKS || fx_physics_shape_count(tiles.world) != shapes) FAIL("the chunks");
        fx_physics_world_destroy(tiles.world);
        if (wants("hull-triangle-1000")) {
            prng seeded = prng_init(SEED + 3);
            for (int i = 0; i < HULLS; i++) {
                float x = rnd(&seeded) * 2000, y = rnd(&seeded) * 2000;
                tiles.corners[i][0] = v(x, y + TILE), tiles.corners[i][1] = v(x + TILE, y), tiles.corners[i][2] = v(x + TILE, y + TILE);
            }
            context c = { 0 };
            result *r = time_repeated("hull-triangle-1000", &c, hulls);
            snprintf(r->extra, sizeof r->extra, "\"hulls\": %d, \"made\": %zu, \"ns_per_hull\": %.1f", HULLS, c.hits, ns_per(r, HULLS));
            report(r);
        }
    }

    for (int s = 0; s < 3; s++) free(settled[s]);
    if (out_path && !write_json(out_path)) return fprintf(stderr, "%s could not be written\n", out_path), 1;
    return 0;
}
