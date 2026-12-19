// SPDX-License-Identifier: MIT OR Apache-2.0
// The C3 module against the C core: layouts, a ball on a floor, joints,
// queries, events and the three things the C core adds. Run with
// `zig build test-c3 -Dc3c=<path to c3c>`.
module fluxion::physics::tests;
import fluxion::physics;
import std::core::test;
import std::math;

// The scheduler the static library carries, made here without its module.
extern fn void fx_jobs_options_init(void* options);
extern fn CInt fx_jobs_create(void* options, void** out);
extern fn void fx_jobs_destroy(void* jobs);

const float DT = 1.0f / 60;

fn physics::Body floor_at(physics::World w, float top)
{
	physics::BodyDef d = physics::body_def();
	d.type = physics::STATIC;
	d.position = { 0, top + 0.5f };
	physics::Body f = w.add_body(d)!!;
	w.add_shape(f, physics::shape_def(physics::box(20, 0.5f)))!!;
	return f;
}

fn physics::Body ball_at(physics::World w, physics::Vec2 p, float r)
{
	physics::BodyDef d = physics::body_def();
	d.position = p;
	physics::Body b = w.add_body(d)!!;
	w.add_shape(b, physics::shape_def(physics::circle(r)))!!;
	return b;
}

fn void steps(physics::World w, int n, void* jobs = null)
{
	for (int i = 0; i < n; i++) w.step(DT, jobs)!!;
}

fn void layouts_match_the_c_core() @test
{
	assert(physics::abi_version() == physics::ABI_VERSION);
	$assert physics::Geometry::size == 136;
	$assert physics::Material::size == 20;
	$assert physics::Filter::size == 12;
	$assert physics::ShapeDef::size == 192;
	$assert physics::Settings::size == 76;
	$assert physics::BodyDef::size == 56;
	$assert physics::BodyData::size == 128;
	$assert physics::JointDef::size == 112;
	$assert physics::ContactEvent::size == 40;
	$assert physics::HitEvent::size == 56;
	$assert physics::QueryOptions::size == 32;
	$assert physics::Hit::size == 40;
	$assert physics::Overlap::size == 32;
	$assert physics::Manifold::size == 44;
}

fn void shapes_and_pairs() @test
{
	physics::Geometry b = physics::box(2, 1);
	assert(b.type == physics::POLYGON && b.polygon.count == 4);
	assert(math::abs(b.mass(2).mass - 16) < 1e-4);
	physics::Geometry hull = physics::polygon({ { 2, -1 }, { 0, 0 }, { -2, 1 }, { 2, 1 }, { -2, -1 } })!!;
	assert(hull.polygon.count == 4);
	assert(@catch(physics::polygon({ { 0, 0 }, { 1, 1 }, { 2, 2 } })) == physics::DEGENERATE);
	physics::Geometry c = physics::circle(1);
	physics::Manifold m = physics::collide(c, physics::transform({ 0, 0 }, 0), c, physics::transform({ 1.5f, 0 }, 0));
	assert(m.count == 1 && math::abs(m.points[0].separation + 0.5f) < 1e-6);
	physics::Vec2 n;
	float gap = physics::separation(c, physics::transform({ 0, 0 }, 0), c, physics::transform({ 3, 0 }, 0), &n);
	assert(math::abs(gap - 1) < 1e-5 && math::abs(n.x - 1) < 1e-5);
	assert(math::abs(physics::rot(0.5f).angle() - 0.5f) < 1e-6);
}

fn void a_ball_lands_and_a_stale_handle_finds_nothing() @test
{
	physics::World w = physics::create()!!;
	defer w.destroy();
	assert(w.gravity().y == 9.81f);
	floor_at(w, 0);
	physics::Body ball = ball_at(w, { 0, -5 }, 0.5f);
	steps(w, 180);
	assert(math::abs(w.body(ball).center.y + 0.5f) < 0.02f);
	assert(w.touching_count() == 1 && w.body_count() == 2);
	w.destroy_body(ball);
	assert(w.body(ball) == null);
	assert(w.body_count() == 1);
}

fn void the_same_with_workers_and_without() @test
{
	char[256] options;
	void* jobs;
	fx_jobs_options_init(&options);
	assert(fx_jobs_create(&options, &jobs) == 0);
	defer fx_jobs_destroy(jobs);
	float[2] xs;
	for (int run = 0; run < 2; run++)
	{
		physics::World w = physics::create()!!;
		floor_at(w, 0);
		physics::Body last;
		for (int i = 0; i < 300; i++) last = ball_at(w, { (float)(i % 30) * 0.5f - 7, -1 - (float)(i / 30) }, 0.2f);
		steps(w, 120, run == 0 ? null : jobs);
		xs[run] = w.body(last).center.x;
		w.destroy();
	}
	assert(xs[0] == xs[1]);
}

fn void joints_hold() @test
{
	physics::World w = physics::create()!!;
	defer w.destroy();
	physics::Body ground = floor_at(w, 10);
	physics::Body bob = ball_at(w, { 3, 0 }, 0.2f);
	physics::JointDef d = physics::joint_def(physics::JOINT_REVOLUTE);
	d.body_a = ground;
	d.body_b = bob;
	d.anchor_a = { 0, 0 };
	physics::Joint pin = w.add_joint(d)!!;
	steps(w, 60);
	physics::Vec2 c = w.body(bob).center;
	assert(math::abs(math::sqrt(c.x * c.x + c.y * c.y) - 3) < 0.02f);
	physics::Vec2 force;
	float torque;
	assert(w.joint_reaction(pin, &force, &torque));
	assert(w.joint_type(pin) == physics::JOINT_REVOLUTE);
	d.body_b = ground;
	assert(@catch(w.add_joint(d)) == physics::SAME_BODY);
	w.destroy_body(bob);
	assert(!w.joint_exists(pin));
}

fn void queries_find_what_is_there() @test
{
	physics::World w = physics::create()!!;
	defer w.destroy();
	physics::Body ground = floor_at(w, 0);
	physics::Hit hit;
	assert(w.cast_ray({ 0, -5 }, { 0, 10 }, &hit) && hit.body == ground);
	assert(math::abs(hit.fraction - 0.5f) < 1e-5);
	assert(w.overlap_point({ 0, 0.5f }) != physics::NONE);
	physics::QueryOptions near = physics::query_options();
	near.margin = 0.01f;
	assert(w.cast_shape(physics::box(0.25f, 0.25f), physics::transform({ 0, -3 }, 0), { 0, 5 }, &hit, near));
	physics::Overlap[4] found;
	assert(w.overlap_shape(physics::box(0.25f, 0.25f), physics::transform({ 0, -0.1f }, 0), &found, near).len == 1);
}

fn void hit_events_conveyors_and_rolling_resistance() @test
{
	physics::World w = physics::create()!!;
	defer w.destroy();
	physics::BodyDef fd = physics::body_def();
	fd.type = physics::STATIC;
	fd.position = { 0, 0.5f };
	physics::Body f = w.add_body(fd)!!;
	physics::ShapeDef sd = physics::shape_def(physics::box(20, 0.5f));
	sd.hit_events = true;
	sd.material.tangent_speed = 2;
	sd.material.friction = 1;
	sd.material.rolling_resistance = 0.3f;
	w.add_shape(f, sd)!!;
	physics::Body ball = ball_at(w, { -3, -5 }, 0.25f);
	usz hits;
	float speed;
	for (int i = 0; i < 300; i++)
	{
		w.step(DT)!!;
		foreach (h : w.hit_events())
		{
			hits++;
			speed = h.speed;
		}
	}
	assert(hits == 1 && speed > 9 && speed < 11);
	// Carried along by the belt, and not rolling away on it.
	assert(math::abs(w.body(ball).linear_velocity.x - 2) < 0.05f);
}
