// SPDX-License-Identifier: MIT OR Apache-2.0
<*
 Fluxion Physics for C3: rigid bodies in the plane, through its C core
 (../fluxion_physics.h). Link the static library (`zig build native` ->
 zig-out/lib/fluxion_physics_static.lib or libfluxion_physics_static.a) or
 the shared one.

 ```c3
 import fluxion::physics;

 physics::World world = physics::create()!;
 defer world.destroy();
 physics::Body floor = world.add_body({ .type = physics::STATIC, .position = { 0, 10 } })!;
 world.add_shape(floor, physics::shape_def(physics::box(20, 0.5)))!;
 physics::BodyDef ball = physics::body_def();
 ball.position = { 0, 0 };
 physics::Body b = world.add_body(ball)!;
 world.add_shape(b, physics::shape_def(physics::circle(0.5)))!;
 for (int i = 0; i < 60; i++) world.step(1.0f / 60)!;
 ```

 Down is +y, as on a screen; lengths are in units, `units_per_metre` of them
 to a metre.
*>
module fluxion::physics;

// ------------------------------------------------------------------- C ABI

const uint ABI_VERSION = 1;
const uint MAX_POLYGON_VERTICES = 8;

<* index in the low 32 bits, generation in the high; 0 is none. *>
alias Body = ulong;
alias Shape = ulong;
alias Joint = ulong;
const ulong NONE = 0;

constset Status : inline CInt
{
	OK = 0, OUT_OF_MEMORY, NO_SUCH_BODY, SAME_BODY, DEGENERATE, TOO_MANY_VERTICES, INVALID_ARGUMENT,
}

excuse OUT_OF_MEMORY, NO_SUCH_BODY, SAME_BODY, DEGENERATE, TOO_MANY_VERTICES, INVALID_ARGUMENT, ABI_MISMATCH;

<* The fault for a status that is not OK. *>
fn fault status_fault(Status status)
{
	switch (status)
	{
		case Status.OUT_OF_MEMORY: return OUT_OF_MEMORY;
		case Status.NO_SUCH_BODY: return NO_SUCH_BODY;
		case Status.SAME_BODY: return SAME_BODY;
		case Status.DEGENERATE: return DEGENERATE;
		case Status.TOO_MANY_VERTICES: return TOO_MANY_VERTICES;
		default: return INVALID_ARGUMENT;
	}
}

fn void? check(Status status)
{
	if (status != Status.OK) return status_fault(status)~;
}

struct Vec2 { float x, y; }
struct Rot { float c, s; }
struct Transform { Vec2 p; Rot q; }
struct Aabb { Vec2 min, max; }

const uint CIRCLE = 0;
const uint POLYGON = 1;
const uint CAPSULE = 2;

struct Circle { Vec2 center; float radius; }
struct Capsule { Vec2 center1, center2; float radius; }
struct Polygon
{
	uint count;
	Vec2[MAX_POLYGON_VERTICES] vertices;
	Vec2[MAX_POLYGON_VERTICES] normals;
}

struct Geometry
{
	uint type;
	union
	{
		Circle circle;
		Polygon polygon;
		Capsule capsule;
	}
}

struct MassData { float mass; Vec2 center; float inertia; }

<* How a pair makes one friction or restitution from its two shapes'. *>
const uint MIX_GEOMETRIC_MEAN = 0;
const uint MIX_MINIMUM = 1;
const uint MIX_MAXIMUM = 2;
const uint MIX_SUM_CLAMPED = 3;

struct Material
{
	float friction, restitution, density;
	<* Against rolling: the pair takes the larger; 0, none. *>
	float rolling_resistance;
	<* A conveyor's surface speed, clockwise on the screen; the pair's is the sum. *>
	float tangent_speed;
}

struct Filter { uint category, mask; short group; }

const uint FILTER_BOTH = 0;
const uint FILTER_EITHER = 1;

struct ShapeDef
{
	Geometry geometry;
	Material material;
	Filter filter;
	bool sensor, one_way, hit_events;
	Vec2 one_way_direction;
	ulong user_data;
}

struct Settings
{
	Vec2 gravity;
	bool has_gravity, enable_sleep, enable_continuous;
	float units_per_metre;
	uint substeps;
	float linear_slop, restitution_threshold, max_push_speed;
	float contact_hertz, contact_damping_ratio, joint_hertz, joint_damping_ratio;
	float max_speed, sleep_threshold, time_to_sleep, hit_event_threshold;
	uint filter_rule, friction_mix, restitution_mix;
}

const uint STATIC = 0;
const uint KINEMATIC = 1;
const uint DYNAMIC = 2;

struct BodyDef
{
	uint type;
	Vec2 position;
	float angle;
	Vec2 linear_velocity;
	float angular_velocity;
	float linear_damping, angular_damping, gravity_scale;
	bool fixed_rotation, allow_sleep, bullet;
	ulong user_data;
}

<* A body as it is, written to directly. *>
struct BodyData
{
	Transform transform;
	Vec2 center;
	float angle, angular_velocity;
	Vec2 linear_velocity;
	float inv_mass, inv_inertia, extent, min_extent;
	char type;
	bool fixed_rotation, allow_sleep, bullet, awake, teleported, stopped_short;
	char reserved;
	Vec2 force;
	float torque, mass, inertia;
	Vec2 local_center;
	float linear_damping, angular_damping, gravity_scale, sleep_time;
	uint shape_count;
	Shape first_shape;
	ulong user_data;
}

const uint JOINT_DISTANCE = 0;
const uint JOINT_REVOLUTE = 1;
const uint JOINT_PRISMATIC = 2;
const uint JOINT_WELD = 3;
const uint JOINT_MOUSE = 4;
const uint JOINT_WHEEL = 5;

struct Spring { float hertz, damping_ratio; }

<* Every joint's definition in one; `joint_def` gives each type its defaults. *>
struct JointDef
{
	uint type;
	Body body_a, body_b;
	Vec2 anchor_a, anchor_b, axis;
	float length, min_length, max_length;
	Spring spring, angular_spring;
	float lower, upper, motor_speed, max_motor, max_force;
	bool has_length, has_spring, has_angular_spring, has_limit, has_motor, has_max_force;
	bool collide_connected;
	ulong user_data;
}

struct ContactEvent { Shape shape_a, shape_b; Body body_a, body_b; bool sensor; }
struct HitEvent { Shape shape_a, shape_b; Body body_a, body_b; Vec2 point, normal; float speed; }
struct QueryOptions { Filter filter; Body ignore; float margin; bool sensors; }
struct Hit { Shape shape; Body body; Vec2 point, normal; float fraction; }
struct Overlap { Shape shape; Body body; Vec2 normal; float depth; }
struct ManifoldPoint { Vec2 point; float separation; ushort id; }
struct Manifold { Vec2 normal; ManifoldPoint[2] points; uint count; }

alias ShapeVisitFn = fn bool(void* context, Shape shape);

<* A world. Make one with `create`, end it with `destroy`. *>
typedef World = void*;

extern fn uint abi_version() @cname("fx_physics_abi_version");
extern fn Rot rot(float radians) @cname("fx_physics_rot_from_angle");
extern fn float Rot.angle(self) @cname("fx_physics_rot_angle");
extern fn Geometry circle_at(Vec2 center, float radius) @cname("fx_physics_circle_geometry");
extern fn Geometry capsule(Vec2 center1, Vec2 center2, float radius) @cname("fx_physics_capsule_geometry");
extern fn Geometry box(float half_width, float half_height) @cname("fx_physics_box");
extern fn Geometry offset_box(float half_width, float half_height, Vec2 center, float radians) @cname("fx_physics_offset_box");
extern fn Status fx_physics_polygon_from_points(Vec2* points, usz count, Geometry* out);
extern fn MassData fx_physics_geometry_mass(Geometry* g, float density);
extern fn Aabb fx_physics_geometry_aabb(Geometry* g, Transform xf);
extern fn bool should_collide(Filter a, Filter b) @cname("fx_physics_filter_should_collide");
extern fn bool should_sense(Filter a, Filter b) @cname("fx_physics_filter_should_sense");
extern fn void fx_physics_shape_def_init(ShapeDef* def, Geometry geometry);
extern fn void fx_physics_settings_init(Settings* settings);
extern fn void fx_physics_body_def_init(BodyDef* def);
extern fn void fx_physics_joint_def_init(JointDef* def, uint type);
extern fn void fx_physics_query_options_init(QueryOptions* options);
extern fn Status fx_physics_world_create(Settings* settings, World* out);
extern fn Status fx_physics_world_step(World w, float dt, void* jobs);
extern fn Status fx_physics_body_create(World w, BodyDef* def, Body* out);
extern fn Status fx_physics_shape_add(World w, Body body, ShapeDef* def, Shape* out);
extern fn Status fx_physics_joint_create(World w, JointDef* def, Joint* out);
extern fn bool fx_physics_joint_reaction(World w, Joint joint, Vec2* force, float* torque);
extern fn void fx_physics_joint_anchors(World w, Joint joint, Vec2* a, Vec2* b);
extern fn Status fx_physics_collision_exception_add(World w, Body a, Body b);
extern fn ContactEvent* fx_physics_begin_events(World w, usz* count);
extern fn ContactEvent* fx_physics_end_events(World w, usz* count);
extern fn HitEvent* fx_physics_hit_events(World w, usz* count);
extern fn bool fx_physics_cast_ray(World w, Vec2 origin, Vec2 translation, QueryOptions* options, Hit* out);
extern fn bool fx_physics_cast_shape(World w, Geometry* g, Transform xf, Vec2 translation, QueryOptions* options, Hit* out);
extern fn usz fx_physics_overlap_shape(World w, Geometry* g, Transform xf, QueryOptions* options, Overlap* out, usz capacity);
extern fn Manifold fx_physics_collide(Geometry* a, Transform xa, Geometry* b, Transform xb, float margin);
extern fn float fx_physics_separation(Geometry* a, Transform xa, Geometry* b, Transform xb, Vec2* normal);

// ------------------------------------------------------------------- Shapes

fn Transform transform(Vec2 p, float radians) => { p, rot(radians) };
fn Geometry circle(float radius) => circle_at({ 0, 0 }, radius);

<* The convex hull of up to 64 points, in any order. *>
fn Geometry? polygon(Vec2[] points)
{
	Geometry g;
	check(fx_physics_polygon_from_points(points.ptr, points.len, &g))!;
	return g;
}

fn MassData Geometry.mass(&self, float density) => fx_physics_geometry_mass(self, density);
fn Aabb Geometry.aabb(&self, Transform xf) => fx_physics_geometry_aabb(self, xf);

<* Where two shapes touch, or are within `margin` of touching. *>
fn Manifold collide(Geometry a, Transform xa, Geometry b, Transform xb, float margin = 0)
	=> fx_physics_collide(&a, xa, &b, xb, margin);

<* How far apart (negative: how deep), and the way from A to B in `normal`. *>
fn float separation(Geometry a, Transform xa, Geometry b, Transform xb, Vec2* normal)
	=> fx_physics_separation(&a, xa, &b, xb, normal);

fn ShapeDef shape_def(Geometry geometry)
{
	ShapeDef d;
	fx_physics_shape_def_init(&d, geometry);
	return d;
}

fn Settings settings()
{
	Settings s;
	fx_physics_settings_init(&s);
	return s;
}

fn BodyDef body_def()
{
	BodyDef d;
	fx_physics_body_def_init(&d);
	return d;
}

fn JointDef joint_def(uint type)
{
	JointDef d;
	fx_physics_joint_def_init(&d, type);
	return d;
}

fn QueryOptions query_options()
{
	QueryOptions o;
	fx_physics_query_options_init(&o);
	return o;
}

// ------------------------------------------------------------------- World

fn World? create(Settings settings = settings())
{
	if (abi_version() != ABI_VERSION) return ABI_MISMATCH~;
	World w;
	check(fx_physics_world_create(&settings, &w))!;
	return w;
}

extern fn void World.destroy(self) @cname("fx_physics_world_destroy");
extern fn Settings* World.settings(self) @cname("fx_physics_world_settings");
<* All but the gravity, from the next step on. *>
extern fn void World.set_settings(self, Settings* settings) @cname("fx_physics_world_set_settings");
extern fn Vec2 World.gravity(self) @cname("fx_physics_world_gravity");
extern fn void World.set_gravity(self, Vec2 gravity) @cname("fx_physics_world_set_gravity");
extern fn usz World.body_count(self) @cname("fx_physics_body_count");
extern fn usz World.shape_count(self) @cname("fx_physics_shape_count");
extern fn usz World.joint_count(self) @cname("fx_physics_joint_count");
extern fn usz World.awake_count(self) @cname("fx_physics_awake_count");
extern fn usz World.touching_count(self) @cname("fx_physics_touching_count");
extern fn usz World.colour_count(self) @cname("fx_physics_colour_count");
extern fn ulong World.step_count(self) @cname("fx_physics_step_count");

<* One step of `dt` seconds, on `jobs`' workers (a fx_jobs_jobs*) or on this thread alone. *>
fn void? World.step(self, float dt, void* jobs = null) => check(fx_physics_world_step(self, dt, jobs));

fn Body? World.add_body(self, BodyDef def)
{
	Body b;
	check(fx_physics_body_create(self, &def, &b))!;
	return b;
}

<* Its shapes, its joints and its exceptions go with it. *>
extern fn void World.destroy_body(self, Body body) @cname("fx_physics_body_destroy");
<* The body as it is, or null when the handle is stale. *>
extern fn BodyData* World.body(self, Body body) @cname("fx_physics_body_get");
extern fn bool World.next_body(self, usz* cursor, Body* out) @cname("fx_physics_body_next");
extern fn void World.update_mass(self, Body body) @cname("fx_physics_body_update_mass");

extern fn void BodyData.set_transform(&self, Vec2 position, float radians) @cname("fx_physics_body_set_transform");
extern fn void BodyData.wake(&self) @cname("fx_physics_body_wake");
extern fn void BodyData.apply_force(&self, Vec2 force) @cname("fx_physics_body_apply_force");
extern fn void BodyData.apply_force_at(&self, Vec2 force, Vec2 point) @cname("fx_physics_body_apply_force_at");
extern fn void BodyData.apply_torque(&self, float torque) @cname("fx_physics_body_apply_torque");
extern fn void BodyData.apply_impulse(&self, Vec2 impulse, Vec2 point) @cname("fx_physics_body_apply_impulse");
extern fn void BodyData.apply_angular_impulse(&self, float impulse) @cname("fx_physics_body_apply_angular_impulse");
extern fn Vec2 BodyData.velocity_at(&self, Vec2 point) @cname("fx_physics_body_velocity_at");
extern fn float BodyData.kinetic_energy(&self) @cname("fx_physics_body_kinetic_energy");

fn Shape? World.add_shape(self, Body body, ShapeDef def)
{
	Shape s;
	check(fx_physics_shape_add(self, body, &def, &s))!;
	return s;
}

extern fn void World.remove_shape(self, Shape shape) @cname("fx_physics_shape_remove");
<* The shape's definition, written to in place; null when the handle is stale. *>
extern fn ShapeDef* World.shape(self, Shape shape) @cname("fx_physics_shape_get");
extern fn Body World.shape_body(self, Shape shape) @cname("fx_physics_shape_body");
extern fn Shape World.next_shape_on_body(self, Shape shape) @cname("fx_physics_shape_next_on_body");
extern fn bool World.next_shape(self, usz* cursor, Shape* out) @cname("fx_physics_shape_next");

fn Joint? World.add_joint(self, JointDef def)
{
	Joint j;
	check(fx_physics_joint_create(self, &def, &j))!;
	return j;
}

extern fn void World.destroy_joint(self, Joint joint) @cname("fx_physics_joint_destroy");
extern fn bool World.next_joint(self, usz* cursor, Joint* out) @cname("fx_physics_joint_next");
extern fn bool World.joint_exists(self, Joint joint) @cname("fx_physics_joint_exists");
extern fn uint World.joint_type(self, Joint joint) @cname("fx_physics_joint_get_type");
extern fn ulong World.joint_user_data(self, Joint joint) @cname("fx_physics_joint_user_data");
extern fn void World.set_target(self, Joint joint, Vec2 target) @cname("fx_physics_joint_set_target");
extern fn void World.set_motor(self, Joint joint, bool on, float speed, float max_motor) @cname("fx_physics_joint_set_motor");
extern fn void World.set_spring(self, Joint joint, bool on, Spring spring) @cname("fx_physics_joint_set_spring");
extern fn void World.set_limit(self, Joint joint, bool on, float lower, float upper) @cname("fx_physics_joint_set_limit");
extern fn void World.set_length(self, Joint joint, float length) @cname("fx_physics_joint_set_length");

<* Its two anchors where the bodies are now. *>
fn Vec2[2] World.joint_anchors(self, Joint joint)
{
	Vec2[2] r;
	fx_physics_joint_anchors(self, joint, &r[0], &r[1]);
	return r;
}

<* The force and torque it held the bodies with over the last step; false when it is gone. *>
fn bool World.joint_reaction(self, Joint joint, Vec2* force, float* torque)
	=> fx_physics_joint_reaction(self, joint, force, torque);

fn void? World.add_exception(self, Body a, Body b) => check(fx_physics_collision_exception_add(self, a, b));
extern fn void World.remove_exception(self, Body a, Body b) @cname("fx_physics_collision_exception_remove");
extern fn bool World.has_exception(self, Body a, Body b) @cname("fx_physics_collision_exception_has");

// ------------------------------------------------------------------- Events

<* The pairs that started touching in the last step; good until the next. *>
fn ContactEvent[] World.begin_events(self)
{
	usz n;
	ContactEvent* e = fx_physics_begin_events(self, &n);
	return e[:n];
}

fn ContactEvent[] World.end_events(self)
{
	usz n;
	ContactEvent* e = fx_physics_end_events(self, &n);
	return e[:n];
}

<* What struck a shape with `hit_events` harder than the threshold. *>
fn HitEvent[] World.hit_events(self)
{
	usz n;
	HitEvent* e = fx_physics_hit_events(self, &n);
	return e[:n];
}

// ------------------------------------------------------------------- Queries

<* The first shape along origin + t * translation, t in [0, 1]. *>
fn bool World.cast_ray(self, Vec2 origin, Vec2 translation, Hit* hit, QueryOptions options = query_options())
	=> fx_physics_cast_ray(self, origin, translation, &options, hit);

<* A shape under the point, or NONE. *>
extern fn Shape World.overlap_point(self, Vec2 point) @cname("fx_physics_overlap_point");

<* The first shape `g` at `xf` carried along `translation` comes within the margin of. *>
fn bool World.cast_shape(self, Geometry g, Transform xf, Vec2 translation, Hit* hit, QueryOptions options = query_options())
	=> fx_physics_cast_shape(self, &g, xf, translation, &options, hit);

<* The shapes `g` at `xf` is within the margin of, as many as `found` holds. *>
fn Overlap[] World.overlap_shape(self, Geometry g, Transform xf, Overlap[] found, QueryOptions options = query_options())
{
	usz n = fx_physics_overlap_shape(self, &g, xf, &options, found.ptr, found.len);
	return found[:n];
}

<* Every shape whose box overlaps `box`, until `visit` returns false. *>
extern fn void World.overlap_aabb(self, Aabb box, ShapeVisitFn visit, void* context) @cname("fx_physics_overlap_aabb");
