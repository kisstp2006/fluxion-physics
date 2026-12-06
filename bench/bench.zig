// SPDX-License-Identifier: BSD-2-Clause

//! The plane, timed: a step at a hundred, a thousand and ten thousand
//! bodies, on the caller alone and on every core; the broad phase and the
//! narrow phase of the same scene on their own; rays, shape casts and
//! overlaps against a level of tiles; and stacks, for how long they take and
//! whether they stand.
//!
//!   zig build bench                              timings, printed
//!   zig build bench -- --out physics.json        and written as fluxion-bench-v1
//!   zig build bench -- --only step --rounds 5    some of them, fewer times
//!
//! Every scene is built from a fixed seed and stepped from the same start in
//! every round, so every round does the same work. A step case builds its
//! scene untimed, steps it a while untimed so things are touching, and then
//! times a run of steps; the figure is per step. Each round repeats until it
//! has taken at least 30 ms; median and 95th percentile of the rounds.

const std = @import("std");
const builtin = @import("builtin");
const physics = @import("fluxion_physics");

const Allocator = std.mem.Allocator;
const Io = std.Io;
const World = physics.World;
const Jobs = physics.Jobs;
const Vec2 = physics.Vec2;
const Transform = physics.Transform;
const Aabb = physics.Aabb;
const Geometry = physics.shape.Geometry;

const dt: f32 = 1.0 / 60.0;
const seed = 0x5eed_2d;
/// Seconds a heap falls and settles, once, before its bodies' places and
/// speeds are kept to build it from in every round.
const settle_steps = 180;
/// Steps before the clock starts, from those places, so the contacts have
/// their impulses again.
const warm_steps = 5;
/// Steps timed per operation.
const timed_steps = 10;

pub fn main(init: std.process.Init) !void {
    const gpa = init.gpa;
    const io = init.io;
    const arena = init.arena.allocator();
    const args = try init.minimal.args.toSlice(arena);

    var options: Options = .{};
    var out_path: ?[]const u8 = null;
    var i: usize = 1;
    while (i < args.len) : (i += 1) {
        const a = args[i];
        const value = if (i + 1 < args.len) args[i + 1] else "";
        if (std.mem.eql(u8, a, "--out")) {
            out_path = value;
            i += 1;
        } else if (std.mem.eql(u8, a, "--only")) {
            options.only = value;
            i += 1;
        } else if (std.mem.eql(u8, a, "--rounds")) {
            options.rounds = std.math.clamp(try std.fmt.parseInt(usize, value, 10), 1, max_rounds);
            i += 1;
        } else if (std.mem.eql(u8, a, "--quick")) {
            options.rounds = 5;
        } else {
            std.debug.print("unknown argument: {s}\n", .{a});
            return error.BadArgument;
        }
    }

    var stdout_buffer: [4096]u8 = undefined;
    var stdout: Io.File.Writer = .init(.stdout(), io, &stdout_buffer);
    const out = &stdout.interface;
    defer out.flush() catch {};

    var report: Report = .{ .gpa = arena, .out = out, .options = options };
    try out.print("{s:<34}{s:>12}{s:>12}{s:>8}  {s}\n", .{ "case", "median", "p95", "spread", "figures" });

    const cores = @max(std.Thread.getCpuCount() catch 1, 1);
    const all_workers: u32 = @intCast(cores - 1);

    // ------------------------------------------------------------- steps
    // A heap of boxes, balls and triangles in a bin, never asleep.
    const sizes = [_]struct { n: usize, label: []const u8 }{
        .{ .n = 100, .label = "100" }, .{ .n = 1000, .label = "1k" }, .{ .n = 10_000, .label = "10k" },
    };
    var settled: [sizes.len][]const BodyState = undefined;
    for (sizes, &settled) |size, *states| states.* = try settle(arena, gpa, size.n);

    for (sizes, settled) |size, states| {
        for ([_]u32{ 0, all_workers }, 0..) |workers, nth| {
            if (nth == 1 and workers == 0) continue;
            const name = try std.fmt.allocPrint(arena, "step-pile-{s}-w{d}", .{ size.label, workers });
            if (!report.wants(name)) continue;
            var jobs: Jobs = try .init(gpa, .{ .io = if (workers == 0) null else io, .workers = .{ .count = workers } });
            defer jobs.deinit();
            const initial: StepCase = .{ .gpa = gpa, .jobs = &jobs, .scene = .{ .pile = states } };
            const t = perStep(try timeWithSetup(io, options.rounds, initial, StepCase.setup, StepCase.run, StepCase.teardown), timed_steps);
            const facts = try sceneFacts(gpa, &jobs, initial.scene);
            try report.add(name, t, 0, try std.fmt.allocPrint(arena, "\"bodies\": {d}, \"workers\": {d}, \"touching\": {d}, \"colours\": {d}, \"steps_per_s\": {d:.1}, \"ns_per_body\": {d:.1}", .{
                size.n, jobs.workerCount(), facts.touching, facts.colours, perSecond(t, 1), nsPer(t, size.n),
            }));
        }
    }

    // The broad phase and the narrow phase of the same heaps, on their own:
    // the sort and sweep over the moving shapes' boxes, and every pair it
    // finds put through the pairing the step uses.
    for (sizes[1..], settled[1..]) |size, states| {
        const sweep_name = try std.fmt.allocPrint(arena, "broadphase-sweep-{s}", .{size.label});
        const narrow_name = try std.fmt.allocPrint(arena, "narrowphase-pairs-{s}", .{size.label});
        if (!report.wants(sweep_name) and !report.wants(narrow_name)) continue;
        var phases = try Phases.init(gpa, states);
        defer phases.deinit();
        if (report.wants(sweep_name)) {
            const t = try timeRepeated(io, options.rounds, &phases, Phases.broad);
            try report.add(sweep_name, t, 0, try std.fmt.allocPrint(arena, "\"bodies\": {d}, \"shapes\": {d}, \"pairs\": {d}, \"ns_per_shape\": {d:.1}", .{
                size.n, phases.boxes.len, phases.pairs.items.len, nsPer(t, phases.boxes.len),
            }));
        }
        if (report.wants(narrow_name)) {
            const t = try timeRepeated(io, options.rounds, &phases, Phases.narrow);
            try report.add(narrow_name, t, 0, try std.fmt.allocPrint(arena, "\"bodies\": {d}, \"pairs\": {d}, \"touching\": {d}, \"ns_per_pair\": {d:.1}", .{
                size.n, phases.pairs.items.len, phases.touching, nsPer(t, phases.pairs.items.len),
            }));
        }
    }

    // ------------------------------------------------------------- the level
    // 7200 half-metre tiles, 120 by 60, each its own static body, and 300
    // crates and balls landed on them.
    {
        var jobs: Jobs = try .init(gpa, .{ .io = null });
        defer jobs.deinit();
        var level = try Level.init(gpa, &jobs);
        defer level.deinit();

        if (report.wants("step-level-7200tiles-300")) {
            const initial: StepCase = .{ .gpa = gpa, .jobs = &jobs, .scene = .level };
            const t = perStep(try timeWithSetup(io, options.rounds, initial, StepCase.setup, StepCase.run, StepCase.teardown), timed_steps);
            try report.add("step-level-7200tiles-300", t, 0, try std.fmt.allocPrint(arena, "\"bodies\": {d}, \"moving\": {d}, \"workers\": 0, \"steps_per_s\": {d:.1}", .{
                level_tiles + level_movers, level_movers, perSecond(t, 1),
            }));
        }
        if (report.wants("raycast-level-1000")) {
            const t = try timeRepeated(io, options.rounds, &level, Level.rays);
            try report.add("raycast-level-1000", t, 0, try std.fmt.allocPrint(arena, "\"queries\": {d}, \"hits\": {d}, \"ns_per_query\": {d:.1}, \"queries_per_s\": {d:.0}", .{
                level_queries, level.hits, nsPer(t, level_queries), perSecond(t, level_queries),
            }));
        }
        if (report.wants("shapecast-level-1000")) {
            const t = try timeRepeated(io, options.rounds, &level, Level.casts);
            try report.add("shapecast-level-1000", t, 0, try std.fmt.allocPrint(arena, "\"queries\": {d}, \"hits\": {d}, \"ns_per_query\": {d:.1}, \"queries_per_s\": {d:.0}", .{
                level_queries, level.hits, nsPer(t, level_queries), perSecond(t, level_queries),
            }));
        }
        if (report.wants("overlap-shape-level-1000")) {
            const t = try timeRepeated(io, options.rounds, &level, Level.overlaps);
            try report.add("overlap-shape-level-1000", t, 0, try std.fmt.allocPrint(arena, "\"queries\": {d}, \"found\": {d}, \"ns_per_query\": {d:.1}, \"queries_per_s\": {d:.0}", .{
                level_queries, level.hits, nsPer(t, level_queries), perSecond(t, level_queries),
            }));
        }
    }

    // ------------------------------------------------------------- stacks
    // Five seconds of a pyramid and of a tower, from the start: what the
    // steps cost while they settle, and whether they still stand.
    for ([_]Stack{ .{ .kind = .pyramid, .size = 20 }, .{ .kind = .tower, .size = 25 } }) |stack| {
        const name = try std.fmt.allocPrint(arena, "stack-{s}-{d}", .{ @tagName(stack.kind), stack.size });
        if (!report.wants(name)) continue;
        var jobs: Jobs = try .init(gpa, .{ .io = null });
        defer jobs.deinit();
        const initial: StackCase = .{ .gpa = gpa, .jobs = &jobs, .stack = stack };
        const t = perStep(try timeWithSetup(io, options.rounds, initial, StackCase.setup, StackCase.run, StackCase.teardown), StackCase.steps);
        var probe = initial;
        try probe.setup();
        try probe.run();
        const outcome = probe.outcome();
        probe.teardown();
        try report.add(name, t, 0, try std.fmt.allocPrint(arena, "\"bodies\": {d}, \"steps\": {d}, \"top_drift_m\": {d:.4}, \"top_sink_m\": {d:.4}, \"awake_at_end\": {d}, \"steps_per_s\": {d:.1}", .{
            stack.bodies(), StackCase.steps, outcome.drift, outcome.sink, outcome.awake, perSecond(t, 1),
        }));
    }

    if (out_path) |path| try report.write(io, path, "physics");
}

// -------------------------------------------------------------------------
// Scenes
// -------------------------------------------------------------------------

const Scene = union(enum) {
    /// A heap in a bin, its bodies where they settled.
    pile: []const BodyState,
    level,
};

/// Where a body of a heap is and how it moves.
const BodyState = struct {
    position: Vec2,
    angle: f32,
    linear_velocity: Vec2,
    angular_velocity: f32,
};

/// A heap of `n` let fall into its bin and settle, with sleep off; its
/// bodies' states at the end, in the order they were made.
fn settle(arena: Allocator, gpa: Allocator, n: usize) ![]const BodyState {
    var jobs: Jobs = try .init(gpa, .{ .io = null });
    defer jobs.deinit();
    var world: World = .init(gpa, .{ .enable_sleep = false });
    defer world.deinit();
    const ids = try gpa.alloc(physics.BodyId, n);
    defer gpa.free(ids);
    try buildPile(&world, n, null, ids);
    for (0..settle_steps) |_| try world.step(dt, &jobs);
    const states = try arena.alloc(BodyState, n);
    for (states, ids) |*state, id| {
        const b = world.body(id).?;
        state.* = .{ .position = b.position(), .angle = b.angle, .linear_velocity = b.linear_velocity, .angular_velocity = b.angular_velocity };
    }
    return states;
}

/// A bin as wide as the heap needs, and the heap above it in a grid:
/// boxes, balls and triangles in turn, sizes and turns from the seed - or,
/// given `states`, each body where that says instead.
fn buildPile(world: *World, n: usize, states: ?[]const BodyState, ids: ?[]physics.BodyId) !void {
    const columns: usize = @max(8, @as(usize, @intFromFloat(@sqrt(@as(f32, @floatFromInt(n)) * 2))));
    const width = @as(f32, @floatFromInt(columns)) * 0.8;
    const floor = try world.createBody(.{ .type = .static, .position = .init(0, 1) });
    _ = try world.addShape(floor, .box(width / 2 + 2, 1));
    const rows = (n + columns - 1) / columns;
    const height = @as(f32, @floatFromInt(rows)) * 0.8 + 4;
    for ([_]f32{ -1, 1 }) |side| {
        const wall = try world.createBody(.{ .type = .static, .position = .init(side * (width / 2 + 1), -height / 2) });
        _ = try world.addShape(wall, .box(0.5, height / 2 + 1));
    }

    var prng: std.Random.DefaultPrng = .init(seed);
    const random = prng.random();
    for (0..n) |k| {
        const column: f32 = @floatFromInt(k % columns);
        const row: f32 = @floatFromInt(k / columns);
        var def: physics.BodyDef = .{
            .position = .init((column - @as(f32, @floatFromInt(columns)) / 2 + 0.5) * 0.8 + random.float(f32) * 0.1, -0.5 - row * 0.8),
            .angle = random.float(f32) * 6,
        };
        if (states) |all| {
            def.position = all[k].position;
            def.angle = all[k].angle;
            def.linear_velocity = all[k].linear_velocity;
            def.angular_velocity = all[k].angular_velocity;
        }
        const b = try world.createBody(def);
        if (ids) |out| out[k] = b;
        switch (k % 3) {
            0 => _ = try world.addShape(b, .{ .geometry = .{ .circle = .{ .radius = 0.2 + random.float(f32) * 0.15 } }, .material = .{ .restitution = 0.2 } }),
            1 => _ = try world.addShape(b, .box(0.15 + random.float(f32) * 0.2, 0.15 + random.float(f32) * 0.2)),
            else => _ = try world.addShape(b, .{ .geometry = .{ .polygon = try .fromPoints(&.{ .init(-0.3, 0.2), .init(0.3, 0.2), .init(0, -0.35) }) } }),
        }
    }
}

const level_columns = 120;
const level_rows = 60;
const level_tiles = level_columns * level_rows;
const level_movers = 300;
const level_queries = 1000;

/// A tile map of half-metre tiles, its top at y = 0, a body per tile, and
/// crates and balls dropped onto it.
fn buildLevel(world: *World) !void {
    for (0..level_rows) |r| for (0..level_columns) |c| {
        const tile = try world.createBody(.{ .type = .static, .position = .init(@as(f32, @floatFromInt(c)) * 0.5 + 0.25, @as(f32, @floatFromInt(r)) * 0.5 + 0.25) });
        _ = try world.addShape(tile, .box(0.25, 0.25));
    };
    var prng: std.Random.DefaultPrng = .init(seed + 1);
    const random = prng.random();
    for (0..level_movers) |k| {
        const b = try world.createBody(.{
            .position = .init(1 + random.float(f32) * (level_columns * 0.5 - 2), -1 - @as(f32, @floatFromInt(k / 60)) * 0.8 - random.float(f32) * 0.3),
            .angle = random.float(f32) * 6,
        });
        if (k % 2 == 0) {
            _ = try world.addShape(b, .box(0.2 + random.float(f32) * 0.1, 0.2 + random.float(f32) * 0.1));
        } else {
            _ = try world.addShape(b, .{ .geometry = .{ .circle = .{ .radius = 0.15 + random.float(f32) * 0.1 } } });
        }
    }
}

fn buildScene(world: *World, scene: Scene) !void {
    switch (scene) {
        .pile => |states| try buildPile(world, states.len, states, null),
        .level => try buildLevel(world),
    }
}

/// Every scene's step: built, stepped untimed until it touches, timed.
const StepCase = struct {
    gpa: Allocator,
    jobs: *Jobs,
    scene: Scene,
    world: World = undefined,

    fn setup(self: *StepCase) !void {
        self.world = .init(self.gpa, .{ .enable_sleep = false });
        try buildScene(&self.world, self.scene);
        for (0..warm_steps) |_| try self.world.step(dt, self.jobs);
    }

    fn run(self: *StepCase) !void {
        for (0..timed_steps) |_| try self.world.step(dt, self.jobs);
        std.mem.doNotOptimizeAway(self.world.touchingCount());
    }

    fn teardown(self: *StepCase) void {
        self.world.deinit();
    }
};

/// What a scene is like where the clock starts and stops.
fn sceneFacts(gpa: Allocator, jobs: *Jobs, scene: Scene) !struct { touching: usize, colours: usize } {
    var probe: StepCase = .{ .gpa = gpa, .jobs = jobs, .scene = scene };
    try probe.setup();
    defer probe.teardown();
    try probe.run();
    return .{ .touching = probe.world.touchingCount(), .colours = probe.world.colourCount() };
}

const AcceptAll = struct {
    fn accept(_: void, _: u32, _: u32) bool {
        return true;
    }
};

/// A heap where the timed steps would start, taken apart: the moving
/// shapes' boxes, geometries and places, and the pairs the sweep finds.
const Phases = struct {
    gpa: Allocator,
    boxes: []Aabb,
    geometries: []Geometry,
    transforms: []Transform,
    sweep: physics.broadphase.Sweep(void) = .empty,
    pairs: std.ArrayList(physics.broadphase.Pair) = .empty,
    touching: usize = 0,

    fn init(gpa: Allocator, states: []const BodyState) !Phases {
        var jobs: Jobs = try .init(gpa, .{ .io = null });
        defer jobs.deinit();
        var world: World = .init(gpa, .{ .enable_sleep = false });
        defer world.deinit();
        try buildPile(&world, states.len, states, null);
        for (0..warm_steps) |_| try world.step(dt, &jobs);

        var boxes: std.ArrayList(Aabb) = .empty;
        var geometries: std.ArrayList(Geometry) = .empty;
        var transforms: std.ArrayList(Transform) = .empty;
        var it = world.shapeIterator();
        while (it.next()) |entry| {
            const body = world.bodyConst(entry.value.body).?;
            if (body.type != .dynamic) continue;
            const xf = world.shapeTransform(entry.value);
            try boxes.append(gpa, entry.value.def.geometry.aabb(xf));
            try geometries.append(gpa, entry.value.def.geometry);
            try transforms.append(gpa, xf);
        }
        var self: Phases = .{
            .gpa = gpa,
            .boxes = try boxes.toOwnedSlice(gpa),
            .geometries = try geometries.toOwnedSlice(gpa),
            .transforms = try transforms.toOwnedSlice(gpa),
        };
        for (0..self.boxes.len) |k| try self.sweep.add(gpa, @intCast(k));
        // Sorted once, as the world's sweep is after its first step.
        try self.broad();
        return self;
    }

    fn deinit(self: *Phases) void {
        self.sweep.deinit(self.gpa);
        self.pairs.deinit(self.gpa);
        self.gpa.free(self.boxes);
        self.gpa.free(self.geometries);
        self.gpa.free(self.transforms);
    }

    fn broad(self: *Phases) !void {
        self.pairs.clearRetainingCapacity();
        try self.sweep.update(self.gpa, self.boxes, {}, AcceptAll.accept, &self.pairs);
        std.mem.doNotOptimizeAway(self.pairs.items.ptr);
    }

    fn narrow(self: *Phases) !void {
        var touching: usize = 0;
        for (self.pairs.items) |pair| {
            const m = World.manifoldOf(&self.geometries[pair.a], self.transforms[pair.a], &self.geometries[pair.b], self.transforms[pair.b], 0, .none);
            touching += @intFromBool(m.pointSlice().len != 0);
            std.mem.doNotOptimizeAway(m);
        }
        self.touching = touching;
    }
};

/// The level, landed, and a thousand queries from the seed.
const Level = struct {
    gpa: Allocator,
    world: World,
    origins: [level_queries]Vec2,
    directions: [level_queries]Vec2,
    hits: usize = 0,

    fn init(gpa: Allocator, jobs: *Jobs) !Level {
        var self: Level = .{ .gpa = gpa, .world = .init(gpa, .{}), .origins = undefined, .directions = undefined };
        errdefer self.world.deinit();
        try buildLevel(&self.world);
        for (0..60) |_| try self.world.step(dt, jobs);
        var prng: std.Random.DefaultPrng = .init(seed + 2);
        const random = prng.random();
        for (&self.origins, &self.directions) |*o, *d| {
            o.* = .init(random.float(f32) * level_columns * 0.5, -6 + random.float(f32) * 5);
            const angle = 0.3 + random.float(f32) * (std.math.pi - 0.6);
            d.* = .init(@cos(angle) * 20, @sin(angle) * 20);
        }
        return self;
    }

    fn deinit(self: *Level) void {
        self.world.deinit();
    }

    fn rays(self: *Level) !void {
        var hits: usize = 0;
        for (self.origins, self.directions) |o, d| {
            if (self.world.castRay(o, d, .{})) |hit| {
                hits += 1;
                std.mem.doNotOptimizeAway(hit);
            }
        }
        self.hits = hits;
    }

    /// A character's capsule carried along each ray's path.
    fn casts(self: *Level) !void {
        const capsule: Geometry = .{ .capsule = .{ .center1 = .init(0, -0.3), .center2 = .init(0, 0.3), .radius = 0.2 } };
        var hits: usize = 0;
        for (self.origins, self.directions) |o, d| {
            if (self.world.castShape(&capsule, .init(o, 0), d.scale(0.25), .{ .margin = 0.01 })) |hit| {
                hits += 1;
                std.mem.doNotOptimizeAway(hit);
            }
        }
        self.hits = hits;
    }

    /// A ball of a metre at each ray's end: what is it in?
    fn overlaps(self: *Level) !void {
        const ball: Geometry = .{ .circle = .{ .radius = 0.5 } };
        var found: [64]physics.Overlap = undefined;
        var total: usize = 0;
        for (self.origins, self.directions) |o, d| {
            const got = self.world.overlapShape(&ball, .init(o.add(d.scale(0.3)), 0), .{}, &found);
            total += got.len;
            std.mem.doNotOptimizeAway(got.ptr);
        }
        self.hits = total;
    }
};

const Stack = struct {
    kind: enum { pyramid, tower },
    size: usize,

    fn bodies(self: Stack) usize {
        return switch (self.kind) {
            .pyramid => self.size * (self.size + 1) / 2,
            .tower => self.size,
        };
    }
};

const StackCase = struct {
    gpa: Allocator,
    jobs: *Jobs,
    stack: Stack,
    world: World = undefined,
    top: physics.BodyId = undefined,
    top_start: Vec2 = .zero,

    /// Five seconds.
    const steps = 300;

    fn setup(self: *StackCase) !void {
        self.world = .init(self.gpa, .{});
        const ground = try self.world.createBody(.{ .type = .static, .position = .init(0, 1) });
        _ = try self.world.addShape(ground, .box(40, 1));
        switch (self.stack.kind) {
            .pyramid => {
                const n = self.stack.size;
                for (0..n) |row| {
                    const across = n - row;
                    for (0..across) |k| {
                        const x = (@as(f32, @floatFromInt(k)) - @as(f32, @floatFromInt(across - 1)) / 2) * 1.0;
                        const y = -0.5 - @as(f32, @floatFromInt(row)) * 1.0;
                        const b = try self.world.createBody(.{ .position = .init(x, y) });
                        _ = try self.world.addShape(b, .{ .geometry = .{ .polygon = .box(0.5, 0.5) }, .material = .{ .friction = 0.6 } });
                        self.top = b;
                    }
                }
            },
            .tower => for (0..self.stack.size) |row| {
                const b = try self.world.createBody(.{ .position = .init(0, -0.5 - @as(f32, @floatFromInt(row)) * 1.0) });
                _ = try self.world.addShape(b, .{ .geometry = .{ .polygon = .box(0.5, 0.5) }, .material = .{ .friction = 0.6 } });
                self.top = b;
            },
        }
        self.top_start = self.world.body(self.top).?.position();
    }

    fn run(self: *StackCase) !void {
        for (0..steps) |_| try self.world.step(dt, self.jobs);
        std.mem.doNotOptimizeAway(self.world.touchingCount());
    }

    fn outcome(self: *StackCase) struct { drift: f32, sink: f32, awake: usize } {
        const now = self.world.body(self.top).?.position();
        return .{ .drift = @abs(now.x - self.top_start.x), .sink = now.y - self.top_start.y, .awake = self.world.awakeCount() };
    }

    fn teardown(self: *StackCase) void {
        self.world.deinit();
    }
};

/// A timing of operations of `steps` steps, as a timing of one step.
fn perStep(t: Timing, steps: u64) Timing {
    return .{ .ns_median = t.ns_median / steps, .ns_p95 = t.ns_p95 / steps, .iters = t.iters * steps };
}

fn perSecond(t: Timing, n: u64) f64 {
    return @as(f64, @floatFromInt(n)) / (@as(f64, @floatFromInt(@max(t.ns_median, 1))) / 1e9);
}

// -------------------------------------------------------------------------
// Timing and the report
// -------------------------------------------------------------------------

const max_rounds = 32;
const round_ns = 30 * std.time.ns_per_ms;

const Options = struct {
    rounds: usize = 9,
    only: ?[]const u8 = null,
};

const Timing = struct {
    ns_median: u64,
    ns_p95: u64,
    iters: u64,
};

fn nanosSince(io: Io, start: Io.Timestamp) u64 {
    const elapsed = start.durationTo(Io.Timestamp.now(io, .awake));
    return @intCast(elapsed.nanoseconds);
}

/// `op` run back to back: enough times a round to take 30 ms, once first
/// to warm up and to find how many that is.
fn timeRepeated(io: Io, rounds: usize, ctx: anytype, comptime op: anytype) !Timing {
    const start = Io.Timestamp.now(io, .awake);
    try op(ctx);
    const once = @max(nanosSince(io, start), 1);
    const reps: u64 = @max(1, round_ns / once);

    var samples: [max_rounds]u64 = undefined;
    for (samples[0..rounds]) |*sample| {
        const t = Io.Timestamp.now(io, .awake);
        for (0..reps) |_| try op(ctx);
        sample.* = nanosSince(io, t) / reps;
    }
    return summarise(samples[0..rounds], reps * rounds);
}

/// `op` timed alone, with `setup` before and `teardown` after each one left
/// out of the clock: for an operation that uses up what it works on.
fn timeWithSetup(
    io: Io,
    rounds: usize,
    initial: anytype,
    comptime setup: anytype,
    comptime op: anytype,
    comptime teardown: anytype,
) !Timing {
    var ctx = initial;
    const once = blk: {
        try setup(&ctx);
        defer teardown(&ctx);
        const t = Io.Timestamp.now(io, .awake);
        try op(&ctx);
        break :blk @max(nanosSince(io, t), 1);
    };
    const reps: u64 = @max(1, round_ns / once);

    var samples: [max_rounds]u64 = undefined;
    for (samples[0..rounds]) |*sample| {
        var total: u64 = 0;
        for (0..reps) |_| {
            try setup(&ctx);
            defer teardown(&ctx);
            const t = Io.Timestamp.now(io, .awake);
            try op(&ctx);
            total += nanosSince(io, t);
        }
        sample.* = total / reps;
    }
    return summarise(samples[0..rounds], reps * rounds);
}

fn summarise(samples: []u64, iters: u64) Timing {
    std.mem.sort(u64, samples, {}, std.sort.asc(u64));
    const p95_index = @min(samples.len - 1, (samples.len * 95 + 99) / 100 - 1);
    return .{ .ns_median = samples[samples.len / 2], .ns_p95 = samples[p95_index], .iters = iters };
}

fn nsPer(t: Timing, n: u64) f64 {
    return @as(f64, @floatFromInt(t.ns_median)) / @as(f64, @floatFromInt(n));
}

fn mbPerSecond(t: Timing, bytes: u64) f64 {
    return @as(f64, @floatFromInt(bytes)) / (@as(f64, @floatFromInt(@max(t.ns_median, 1))) / 1e9) / 1e6;
}

fn perEntity(arena: Allocator, t: Timing, n: u64) ![]const u8 {
    const per_second = @as(f64, @floatFromInt(n)) / (@as(f64, @floatFromInt(@max(t.ns_median, 1))) / 1e9);
    return std.fmt.allocPrint(arena, "\"entities\": {d}, \"ns_per_entity\": {d:.2}, \"entities_per_s\": {d:.0}", .{ n, nsPer(t, n), per_second });
}

const Result = struct {
    name: []const u8,
    timing: Timing,
    bytes: u64,
    /// JSON members for `extra`, past `spread_pct`.
    extra: []const u8,
};

const Report = struct {
    gpa: Allocator,
    out: *Io.Writer,
    options: Options,
    results: std.ArrayList(Result) = .empty,

    fn wants(self: *const Report, name: []const u8) bool {
        const o = self.options.only orelse return true;
        return std.mem.indexOf(u8, name, o) != null;
    }

    fn add(self: *Report, name: []const u8, timing: Timing, bytes: u64, extra: []const u8) !void {
        try self.results.append(self.gpa, .{ .name = name, .timing = timing, .bytes = bytes, .extra = extra });
        try self.out.print("{s:<34}{d:>9.3} ms{d:>9.3} ms{d:>7.1}%  {s}\n", .{
            name,
            @as(f64, @floatFromInt(timing.ns_median)) / 1e6,
            @as(f64, @floatFromInt(timing.ns_p95)) / 1e6,
            spreadPct(timing),
            extra,
        });
        try self.out.flush();
    }

    fn write(self: *const Report, io: Io, path: []const u8, lib: []const u8) !void {
        var j: Io.Writer.Allocating = .init(self.gpa);
        defer j.deinit();
        const w = &j.writer;
        try w.print("{{\"schema\": \"fluxion-bench-v1\", \"lib\": \"{s}\", \"machine\": {{\"cpu\": \"{s}\", \"arch\": \"{s}\", \"threads\": {d}}}, \"optimize\": \"{s}\", \"rounds\": {d},\n \"results\": [\n", .{
            lib, builtin.cpu.model.name, @tagName(builtin.cpu.arch), std.Thread.getCpuCount() catch 1, @tagName(builtin.mode), self.options.rounds,
        });
        for (self.results.items, 0..) |r, k| {
            try w.print("  {{\"lib\": \"{s}\", \"case\": \"{s}\", \"better\": \"lower\", \"ns_median\": {d}, \"ns_p95\": {d}, \"bytes\": {d}, \"iters\": {d}, \"extra\": {{\"spread_pct\": {d:.2}{s}{s}}}}}{s}\n", .{
                lib,                 r.name,                             r.timing.ns_median, r.timing.ns_p95,                                 r.bytes, r.timing.iters,
                spreadPct(r.timing), if (r.extra.len != 0) ", " else "", r.extra,            if (k + 1 < self.results.items.len) "," else "",
            });
        }
        try w.writeAll(" ]}\n");
        try Io.Dir.cwd().writeFile(io, .{ .sub_path = path, .data = j.written() });
        try self.out.print("wrote {s}\n", .{path});
    }
};

fn spreadPct(t: Timing) f64 {
    const median: f64 = @floatFromInt(@max(t.ns_median, 1));
    return 100 * (@as(f64, @floatFromInt(t.ns_p95)) - median) / median;
}
