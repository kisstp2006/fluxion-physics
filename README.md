# Fluxion Physics

Rigid bodies in a plane: a C core with a C3 module and a C# layer over it. On
every core the machine has, or on none at all, which is the browser.

## Use

```c
fx_physics_settings settings;
fx_physics_settings_init(&settings);
settings.units_per_metre = 100;
fx_physics_world *world;
fx_physics_world_create(&settings, &world);

fx_physics_body_def def;
fx_physics_body_def_init(&def);
def.type = FX_PHYSICS_STATIC;
def.position = (fx_physics_vec2){400, 580};
fx_physics_body ground;
fx_physics_body_create(world, &def, &ground);

fx_physics_shape_def floor;
fx_physics_shape_def_init(&floor, fx_physics_box(400, 20));
fx_physics_shape_add(world, ground, &floor, NULL);

def.type = FX_PHYSICS_DYNAMIC;
def.position = (fx_physics_vec2){400, 100};
def.angle = 0.3f;
fx_physics_body crate;
fx_physics_body_create(world, &def, &crate);
fx_physics_shape_def box;
fx_physics_shape_def_init(&box, fx_physics_box(24, 24));
box.material.friction = 0.8f;
fx_physics_shape_add(world, crate, &box, NULL);

fx_physics_world_step(world, 1.0f / 60.0f, jobs); /* or NULL: this thread alone */
fx_physics_vec2 where = fx_physics_body_get(world, crate)->transform.p;
```

```csharp
using var world = new World(Settings.Default with { UnitsPerMetre = 100 });
var ground = world.CreateBody(BodyDef.Of(BodyType.Static, new(400, 580)));
world.AddShape(ground, Geometry.Box(400, 20));

var crate = world.CreateBody(BodyDef.Of(BodyType.Dynamic, new(400, 100)));
var box = ShapeDef.Of(Geometry.Box(24, 24));
box.Material.Friction = 0.8f;
world.AddShape(crate, box);

using var jobs = new Scheduler();
world.Step(1f / 60f, jobs);
var where = world.Get(crate).Transform.P;
```

The C3 module (`import fluxion::physics;`) is the same calls as methods on
`physics::World`, with defaults from `physics::body_def()`, `shape_def(...)`
and `joint_def(...)`, and the events as slices.

**A body is a handle, and so is a shape and a joint.** All three are
[Fluxion Id](https://github.com/kisstp2006/fluxion-id) generational handles:
eight bytes to copy into a component, and a handle to something destroyed
answers NULL for ever, however many times its slot is reused.
`fx_physics_body_get` hands out the body itself, to read and to push on; hold
the handle, not the pointer.

**Three kinds of body.** Static never moves and holds everything up.
Kinematic moves the way it is told and is pushed by nothing. Dynamic is what
physics is for. Only dynamic bodies collide with each other - a sensor sees
the rest too - and a kinematic platform carries what stands on it.

**Three geometries, on purpose.** A circle, a capsule and a convex polygon of
up to eight corners. `fx_physics_polygon_from_points` takes corners in any
order and hands back the convex hull, so a shape is never concave by accident
and never wound the wrong way. Several shapes on one body make a compound. A
capsule - every point within the radius of a segment - is what a character
stands in: round at both ends, so it slides over a step's edge, and flat
along its sides against a wall. It pairs as its core, a polygon of two
corners, with its radius round it - Box2D v3's rounded polygons.

**Mass comes from density and area**, so a big crate is heavier than a small
one without anyone typing a mass, and a body's centre of mass is where its
shapes put it.

**The axes are the engine's.** `+x` right, `+y` down, a positive angle
turning `+x` towards `+y`. Gravity pulls towards `+y`.

**Units are yours.** Set `units_per_metre` and every tolerance the solver
keeps in metres - how deep a shape may sink, how slow a hit stops bouncing,
how fast a penetration is pushed apart - is scaled. A hundred, for a game
that thinks in pixels.

## Joints

| Joint | What it holds | What it grows |
| --- | --- | --- |
| distance | two points a length apart | a rod, a spring, or a rope |
| revolute | two points together | a hinge: limits, a motor, a spring |
| prismatic | one body sliding along a line on the other | a piston, a lift: limits, a motor, a spring |
| weld | two bodies in one pose | rigid, or bending on a spring |
| mouse | a point of one body towards a target | dragging with the pointer |
| wheel | a wheel on a sprung axle | a car: suspension, limits, a motor |

**Anchors are given in the world, once**: the pose the bodies are in when the
joint is made is its rest pose. A motor's speed, a limit, a mouse joint's
target are set between steps (`fx_physics_joint_set_motor`, `_set_target`,
...). Two bodies a joint holds do not collide unless it says
`collide_connected`. `fx_physics_joint_reaction` is the force it held with,
which is what a breakable joint is made of. **Springs are given in hertz**,
because a frequency means the same for a crate as for a car.

## Surfaces

Friction and restitution are per shape; a contact mixes its two shapes' as
`friction_mix` (geometric mean by default) and `restitution_mix` (maximum)
say. Three more, all off by default, so a world that does not use them steps
exactly as before:

- **Rolling resistance** (`material.rolling_resistance`): a torque against
  rolling of at most the coefficient times how hard the two are pressed times
  the rounder shape's radius. A ball on a slope comes to rest, and a heap with
  balls in it sleeps. A pair takes the larger of its two.
- **Conveyor belts** (`material.tangent_speed`): the surface moves along
  itself at this speed, and friction carries what lies on it. Positive is
  screen-clockwise round the shape; a pair adds its two. Changed in place
  through `fx_physics_shape_get` while the world runs.
- **Hit events** (`shape_def.hit_events`, `settings.hit_event_threshold`):
  `fx_physics_hit_events` lists the pairs that struck each other faster than
  the threshold in the last step, with where and how fast - for a sound, a
  spark, damage.

## Sleeping

An *island* is a set of dynamic bodies joined by touching and by joints. When
every body in one has been still for half a second, the whole island sleeps:
a step no longer moves it, tests its pairs or solves its contacts, which keep
their impulses for when it wakes. It wakes as a whole when anything could
have changed its mind: a velocity, force or impulse from outside, a new
transform, a shape added or taken away, a contact that ends, an awake body
touching it, a joint's motor or target changed.

## The level

Everything static - the ground, the walls, a tile map - is kept in a **tree of
boxes**, and everything that moves in a list sorted along x. Each moving
shape asks the tree what is near it, so a step costs what is near the things
that move, not what the level is made of: a step over 7200 tiles with 300
crates on them is a fraction of a millisecond.

**Seams between tiles are smooth.** When something first comes near a piece
of the level, the world works out which of its edges another solid piece
covers - tiles that meet exactly, of different sizes, a few millimetres apart
or overlapping - and makes no contact against a covered edge. A box slides
over a floor of half-metre tiles at half a metre a second without losing
speed. An edge nothing covers, a step or the rim of a pit, stops things as
before.

## Fast bodies

Every body that moved more than half its thinnest extent in a step is
**swept** along its path, and if it went into the level, it is put back where
it first touched, with its velocity. A body flagged `bullet` is swept against
the other moving bodies too. The first touch is found by conservative
advancement, which cannot step past a wall however thin. A ball 10 cm across
at 300 m/s into a wall 10 cm thick stops; a box sliding over tiles at 60 m/s
keeps its speed, because a first touch counts only if the rest of the path
would sink the shape deeper than a graze. `enable_continuous` turns the sweep
off.

## A step, on every core

What touches is found once per step; then the step is cut into **substeps**,
four by default, each a solving pass, a move and a relaxing pass (Box2D v3's
soft step). Every constraint is a little bit of a spring, so drift is taken
back without adding energy; the two corners of a box on a box are solved
together, so a tower of twenty-five stands straight and sleeps.

**The solver is coloured**: contacts and joints are sorted into colours such
that no two of one colour share a body that can move, and each colour is
solved on every core at once through a
[Fluxion Jobs](https://github.com/kisstp2006/fluxion-jobs) scheduler, which the
library carries (`fx_jobs_*`, `Scheduler` in C#). **The result is the same on
one core and on sixteen**, to the bit, and the same as the Zig library's.

## What comes back from a step

- **Positions**, on the bodies: `transform`, `center`, `angle`.
- **Events**: `fx_physics_begin_events` and `fx_physics_end_events` list every
  pair of shapes that started or stopped touching, including because one was
  destroyed; a **sensor** appears in them and pushes nothing. Hit events, above.
- **Queries**, between steps: `fx_physics_cast_ray`, `fx_physics_overlap_point`,
  `fx_physics_overlap_aabb`, and for a character controller
  `fx_physics_cast_shape` (the first thing a shape carried along a line comes
  within a margin of) and `fx_physics_overlap_shape` (everything it is within
  the margin of now, with the way out of each).

## Filtering

Thirty-two category bits, a mask and a group: Box2D's scheme. Two shapes that
push need each one's mask to have the other's category (`filter_rule = EITHER`:
one is enough); a negative group never touches itself.
`fx_physics_collision_exception_add` keeps two bodies apart whatever their bits.
A shape with `one_way` holds what comes the way `one_way_direction` points and
lets everything else through: a platform to jump up through.

## Speed

Against the Zig library this replaced, on Windows on an 8-thread laptop:
each case run in turn with the Zig one, at high priority, the single-threaded
ones pinned to one core, three to seven times on each of two to four
occasions (`zig build bench`, the same scenes from the same seed). The times
are the medians of the last occasion; the ratio is Zig's median over C's,
lowest and highest occasion.

| Case | Zig | C | Zig / C |
| --- | --- | --- | --- |
| A step of a heap of 100, one thread | 131 µs | 109 µs | 1.01-1.20 |
| A step of a heap of 100, 7 workers | 110 µs | 114 µs | 0.96-1.01 |
| A step of a heap of 1000, one thread | 1.89 ms | 1.63 ms | 1.00-1.16 |
| A step of a heap of 1000, 7 workers | 2.16 ms | 1.99 ms | 1.08-1.18 |
| A step of a heap of 10 000, one thread | 38.9 ms | 37.1 ms | 0.93-1.19 |
| A step of a heap of 10 000, 7 workers | 25.5 ms | 23.5 ms | 0.97-1.10 |
| The broad phase of 1000 | 78 µs | 71 µs | 0.97-1.10 |
| The broad phase of 10 000 | 2.55 ms | 2.24 ms | 1.14-1.15 |
| The narrow phase of 1000 | 207 µs | 234 µs | 0.88-0.99 |
| The narrow phase of 10 000 | 2.83 ms | 2.92 ms | 0.97-1.04 |
| A step over 7200 tiles with 300 crates | 148 µs | 157 µs | 0.94-0.99 |
| 1000 rays through that level | 1.57 ms | 1.42 ms | 1.11-1.30 |
| 1000 capsules carried through it | 16.4 ms | 15.5 ms | 1.00-1.06 |
| 1000 balls: what are they in? | 1.38 ms | 1.31 ms | 1.06-1.10 |
| 300 steps of a pyramid of 20 rows | 340 µs | 364 µs | 0.89-0.99 |
| 300 steps of a tower of 25 | 9 µs | 8 µs | 1.00-1.12 |

**Not faster everywhere.** The queries, the broad phase and the heaps on
every core are faster on every occasion. The heaps on one thread, the narrow
phase of 10 000 and the tower came out on both sides of 1. Three are slower
by a few per cent: the narrow phase of 1000 pairs, the pyramid and the step
over the tiles - the narrow phase and the solver over a few hundred bodies,
the same arithmetic as the Zig's, to the bit, compiled by the same LLVM. The
spread between occasions, on a laptop doing other work, is as wide as the
difference.

What made those faster: the core is one unit, compiled at `-O3`, its own
functions internal to it, and each solver pass its own copy (what Zig's
`comptime` did). A body is 128 bytes with what a step and a query read of
every body in its first cache line, and where it began the step lives
beside it, not in it; handle tables, shape entries and tree nodes sit on
line boundaries, and a tree node is 32 bytes. A query reads the moving
bodies from a list in their sweep order instead of through each shape, and
a polygon's corners wrap without a division.

## Layout

| Folder | What is in it |
| --- | --- |
| `Code/EnginePlugins/Physics2D/` | The C header (`fluxion_physics.h`), the C3 module (`C3/`) and the C# layer (`Managed/Fluxion.Physics/`). |
| `Code/EnginePlugins/Physics2D/Implementation/` | The core by topic - shapes, collide, continuous, tree, contact, joint, world, step, query, trig - compiled as one unit (`fluxion_physics_unit.c`). |
| `UnitTests/EnginePluginsTest/Physics2D/` | The C tests and the Zig scenes replayed, the C3 and the C# tests. |
| `Data/UnitTests/Physics2D/` | Eight scenes the Zig library stepped: every body and joint at checkpoints, and the queries' answers. |
| `Tools/Bench/` | The benchmark. |

## Build

```bash
zig build test                    # the C API, the Zig scenes to the bit (0 and 3 workers), wasm32 builds
zig build native                  # fluxion_physics (shared) and fluxion_physics_static
zig build native -Dtarget=wasm32-freestanding
zig build test-c3 -Dc3c=<c3c>     # the C3 module
zig build test-managed            # the C# layer (.NET 10)
zig build bench [-- --out physics.json]
```

On an x86-64 computer it is built for processors with AVX2 and FMA (x86-64-v3),
whichever computer that is. `-Dcpu=` names another, `-Dcpu=native` its own; with
`-Dtarget=` alone it is the plainest of that kind.

[Fluxion Math](https://github.com/kisstp2006/fluxion-math) (inline, from its
header), [Fluxion Id](https://github.com/kisstp2006/fluxion-id) and
[Fluxion Jobs](https://github.com/kisstp2006/fluxion-jobs) are compiled into
the library: one library to link.

The Zig API (`src/`) was replaced by this C core on 2026-12-07; a Zig program
uses the C header (`@cImport` or `addTranslateC`). Versions up to 0.2 are the
Zig library, and the browser demo (`zig build web`) went with it.

## What is not here yet

- **Seams in what moves.** Only the level's pieces cover each other's edges; a
  moving platform of several boxes on one kinematic body still has seams.
- **Fast bodies against fast bodies.** Two bullets do not see each other, and a
  kinematic body is not swept.
- **Rounded polygons of more than two corners.** The pairing is there - a
  capsule is one - and a shape to make one of is not.
- **Entities.** The engine keeps a body handle in a component and copies
  transforms out after its fixed step; that lives in the engine.

## Licence

`MIT OR Apache-2.0`, at your option. See [LICENSE-MIT](LICENSE-MIT) and
[LICENSE-APACHE](LICENSE-APACHE). `fluxion_physics_trig.c` is
`(MIT OR Apache-2.0) AND MIT`: its sine, cosine and arc tangent are musl's
(MIT), from FreeBSD's (Sun Microsystems' notice), so that the numbers are the
same on every platform and the same as the Zig library's.
