// SPDX-License-Identifier: MIT OR Apache-2.0

const std = @import("std");

// -ffp-contract=off: no multiply and add is fused, so every number is the one
// the arithmetic as written gives, on every machine and every core.
// -fno-math-errno: a square root is the instruction, with no errno check.
const c_flags: []const []const u8 = &.{ "-std=c11", "-Wall", "-Wextra", "-Werror", "-ffp-contract=off", "-fno-math-errno" };
const core_dir = "Code/EnginePlugins/Physics2D/";
const impl_dir = core_dir ++ "Implementation/";
const test_dir = "UnitTests/EnginePluginsTest/Physics2D/";
const trace = "Data/UnitTests/Physics2D/zig_trace.bin";

// One translation unit, which includes the others: see fluxion_physics_unit.c.
const core_sources: []const []const u8 = &.{"fluxion_physics_unit.c"};

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{ .default_target = oldestProcessor(b) });
    const optimize = b.standardOptimizeOption(.{});
    // The core is always optimised: a Debug build of it says nothing.
    const core_optimize: std.lang.Optimize = if (optimize == .debug) .fast else optimize;
    const wasm = target.result.cpu.arch.isWasm();

    const static = coreLibrary(b, target, core_optimize, "fluxion_physics_static", .static);
    const shared = coreLibrary(b, target, core_optimize, "fluxion_physics", .dynamic);
    const native = b.step("native", "Build the C core as a static and a shared library, with its headers");
    native.dependOn(&b.addInstallArtifact(static, .{}).step);
    if (!wasm) native.dependOn(&b.addInstallArtifact(shared, .{}).step);
    b.getInstallStep().dependOn(native);

    // zig build test: the C API from C, against what the Zig library did.
    const c_test_mod = b.createModule(.{ .target = target, .optimize = optimize, .link_libc = true });
    includes(b, c_test_mod);
    c_test_mod.addCSourceFiles(.{ .root = b.path(test_dir), .files = &.{ "physics_c.c", "physics_scenes.c" }, .flags = c_flags });
    c_test_mod.linkLibrary(static);
    const c_test = b.addExecutable(.{ .name = "fluxion-physics-c-tests", .root_module = c_test_mod });
    const run_c_test = b.addRunArtifact(c_test);
    run_c_test.addFileArg(b.path(trace));
    run_c_test.expectExitCode(0);
    const test_step = b.step("test", "Run the C API tests, and build the core for a browser");
    test_step.dependOn(&run_c_test.step);
    for ([_]std.Target.Os.Tag{ .freestanding, .wasi }) |os| {
        const page = b.resolveTargetQuery(.{ .cpu_arch = .wasm32, .os_tag = os });
        test_step.dependOn(&coreLibrary(b, page, .small, "fluxion_physics_page", .static).step);
    }

    // zig build bench [-- --out physics.json]: steps, the broad and narrow
    // phase, queries and stacks, built from a fixed seed.
    const bench_mod = b.createModule(.{ .target = target, .optimize = core_optimize, .link_libc = true });
    includes(b, bench_mod);
    bench_mod.addCSourceFile(.{ .file = b.path("Tools/Bench/bench.c"), .flags = c_flags });
    bench_mod.linkLibrary(static);
    const bench = b.addExecutable(.{ .name = "fluxion-physics-bench", .root_module = bench_mod });
    const run_bench = b.addRunArtifact(bench);
    run_bench.addPassthruArgs();
    b.step("bench", "Time steps, broad and narrow phase, queries and stacks").dependOn(&run_bench.step);

    // zig build test-c3: the C3 module's tests, against the static library.
    const c3c = b.option([]const u8, "c3c", "Path to the C3 compiler (c3c)") orelse "c3c";
    const c3 = b.addSystemCommand(&.{ c3c, "compile-test", "--test-quiet" });
    c3.addFileArg2(b.path(core_dir ++ "C3/fluxion_physics.c3"), .{ .make_absolute = true });
    c3.addFileArg2(b.path(test_dir ++ "fluxion_physics_test.c3"), .{ .make_absolute = true });
    c3.addArg("-l");
    c3.addFileArg2(static.getEmittedBin(), .{ .make_absolute = true });
    if (target.result.os.tag == .windows) c3.addArgs(&.{ "-l", "kernel32" });
    c3.addArg("--obj-out");
    _ = c3.addOutputDirectoryArg2("c3-obj", .{ .make_absolute = true });
    c3.addArg("-o");
    _ = c3.addOutputFileArg2("fluxion-physics-c3-tests", .{ .make_absolute = true });
    const c3_scratch = b.addWriteFiles();
    _ = c3_scratch.add("README", "c3c working directory");
    c3.setCwd(c3_scratch.getDirectory());
    b.step("test-c3", "Run the C3 module's tests").dependOn(&c3.step);

    // zig build test-managed: the C# layer against the shared library.
    const dotnet = b.option([]const u8, "dotnet", "Path to the .NET SDK's dotnet") orelse "dotnet";
    const managed = b.addSystemCommand(&.{ dotnet, "run", "--project" });
    managed.addFileArg(b.path(test_dir ++ "Fluxion.Physics.Tests/Fluxion.Physics.Tests.csproj"));
    managed.addArgs(&.{ "--configuration", "Release" });
    managed.addDirectoryArg2(shared.getEmittedBin().dirname(), .{ .prefix = "--property:FluxionPhysicsNativeDir=", .make_absolute = true });
    managed.addArg("--");
    managed.addFileArg2(b.path(trace), .{ .make_absolute = true });
    b.step("test-managed", "Run the C# layer's tests (.NET 10)").dependOn(&managed.step);
}

/// The headers the core and everything over it include: its own, Fluxion
/// Math's, Id's and Jobs', and the Foundation's, with its stand-ins for a C
/// library where a browser build has none.
fn includes(b: *std.Build, m: *std.Build.Module) void {
    m.addIncludePath(b.path(core_dir));
    const foundation = b.dependency("fluxion_foundation", .{});
    m.addIncludePath(foundation.path("Code/Foundation/Basics"));
    m.addIncludePath(foundation.path("Code/Foundation/Testing"));
    m.addIncludePath(b.dependency("fluxion_math", .{}).path("Code/Foundation/Math"));
    m.addIncludePath(b.dependency("fluxion_id", .{}).path("Code/Foundation/Ids"));
    m.addIncludePath(b.dependency("fluxion_jobs", .{}).path("Code/Foundation/Threading"));
    if (m.resolved_target.?.result.os.tag == .freestanding) m.addIncludePath(foundation.path("Code/Foundation/Basics/freestanding"));
}

fn coreLibrary(
    b: *std.Build,
    target: std.Build.ResolvedTarget,
    optimize: std.lang.Optimize,
    name: []const u8,
    linkage: std.builtin.LinkMode,
) *std.Build.Step.Compile {
    const shared = linkage == .dynamic;
    const m = b.createModule(.{ .target = target, .optimize = optimize, .link_libc = target.result.os.tag != .freestanding, .pic = true });
    includes(b, m);
    const jobs = b.dependency("fluxion_jobs", .{});
    // A fast build of the core is -O3, what Zig's ReleaseFast gives Zig code
    // (Zig gives C -O2).
    const fast: []const []const u8 = if (optimize == .fast) &.{"-O3"} else &.{};
    const exported: []const []const u8 = if (shared) &.{ "-DFX_PHYSICS_SHARED", "-DFX_PHYSICS_BUILD" } else &.{};
    const flags = std.mem.concat(b.allocator, []const u8, &.{ c_flags, fast, exported }) catch @panic("out of memory");
    m.addCSourceFiles(.{ .root = b.path(impl_dir), .files = core_sources, .flags = flags });
    // The scheduler travels inside, exported from a shared build, so a C#
    // program makes the one a step runs on from the same library.
    const jobs_flags: []const []const u8 = if (shared) c_flags ++ &[_][]const u8{ "-DFX_JOBS_SHARED", "-DFX_JOBS_BUILD" } else c_flags;
    m.addCSourceFile(.{ .file = jobs.path("Code/Foundation/Threading/Implementation/fluxion_jobs.c"), .flags = jobs_flags });
    const lib = b.addLibrary(.{ .name = name, .linkage = linkage, .root_module = m });
    // Its stack probes (__chkstk_ms on Windows) come from compiler-rt, which a
    // C3 or C program linking the static library would not otherwise have.
    if (!shared) lib.bundle_compiler_rt = true;
    lib.installHeader(b.path(core_dir ++ "fluxion_physics.h"), "fluxion_physics.h");
    lib.installHeader(b.dependency("fluxion_math", .{}).path("Code/Foundation/Math/fluxion_math.h"), "fluxion_math.h");
    lib.installHeader(b.dependency("fluxion_foundation", .{}).path("Code/Foundation/Basics/fluxion_basics.h"), "fluxion_basics.h");
    return lib;
}

/// The oldest processor the library runs on, stated so that it does not depend
/// on the building computer's own: x86-64-v3 (AVX2 and FMA), as the games
/// compiled ahead of time are for. `-Dcpu` names another. A computer of another
/// kind builds for itself.
fn oldestProcessor(b: *std.Build) std.Target.Query {
    if (b.graph.host.result.cpu.arch != .x86_64) return .{};
    return .{ .cpu_model = .{ .explicit = &std.Target.x86.cpu.x86_64_v3 } };
}
