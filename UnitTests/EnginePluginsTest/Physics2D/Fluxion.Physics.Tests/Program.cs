// SPDX-License-Identifier: MIT OR Apache-2.0
// The C# layer against the C core: layouts, a ball on a floor, joints, queries,
// events, the three things the C core adds, and the Zig library's pile scene
// made again from C# to the bit. Run with `zig build test-managed`.
using System.Numerics;
using System.Runtime.CompilerServices;
using Fluxion.Physics;

static class Program
{
    static int checks;
    const float Dt = 1f / 60f;

    static void Check(bool condition, string what)
    {
        checks++;
        if (!condition) throw new Exception("check failed: " + what);
    }

    static PhysicsStatus Fails(Action call)
    {
        try { call(); }
        catch (PhysicsException e) { return e.Status; }
        return PhysicsStatus.Ok;
    }

    static Body Floor(World w, float top)
    {
        var f = w.CreateBody(BodyDef.Of(BodyType.Static, new(0, top + 0.5f)));
        w.AddShape(f, Geometry.Box(20, 0.5f));
        return f;
    }

    static Body Ball(World w, Vector2 at, float radius)
    {
        var b = w.CreateBody(BodyDef.Of(BodyType.Dynamic, at));
        w.AddShape(b, Geometry.CircleOf(radius));
        return b;
    }

    static void Steps(World w, int n, Scheduler? jobs = null)
    {
        for (var i = 0; i < n; i++) w.Step(Dt, jobs);
    }

    static void Layouts()
    {
        Check(World.AbiVersion == 1, "the ABI");
        Check(Unsafe.SizeOf<Geometry>() == 136 && Unsafe.SizeOf<Material>() == 20 && Unsafe.SizeOf<Filter>() == 12, "shape layouts");
        Check(Unsafe.SizeOf<ShapeDef>() == 192 && Unsafe.SizeOf<Settings>() == 76 && Unsafe.SizeOf<BodyDef>() == 56, "definition layouts");
        Check(Unsafe.SizeOf<BodyData>() == 128 && Unsafe.SizeOf<JointDef>() == 112, "body and joint layouts");
        Check(Unsafe.SizeOf<ContactEvent>() == 40 && Unsafe.SizeOf<HitEvent>() == 56 && Unsafe.SizeOf<QueryOptions>() == 32, "event layouts");
        Check(Unsafe.SizeOf<Hit>() == 40 && Unsafe.SizeOf<Overlap>() == 32 && Unsafe.SizeOf<Manifold>() == 44, "query layouts");
        var s = Settings.Default;
        Check(s.EnableSleep && s.EnableContinuous && s.Substeps == 4 && s.UnitsPerMetre == 1 && s.HitEventThreshold == 1, "the default settings");
    }

    static void Shapes()
    {
        var box = Geometry.Box(2, 1);
        Check(box.Type == GeometryType.Polygon && box.Polygon.Count == 4 && MathF.Abs(box.Mass(2).Mass - 16) < 1e-4f, "a box");
        var hull = Geometry.Hull([new(2, -1), new(0, 0), new(-2, 1), new(2, 1), new(-2, -1)]);
        Check(hull.Polygon.Count == 4, "a hull with a point inside");
        Check(Fails(() => Geometry.Hull([new(0, 0), new(1, 1), new(2, 2)])) == PhysicsStatus.Degenerate, "points on a line");
        var c = Geometry.CircleOf(1);
        var m = Manifold.Of(c, new(Vector2.Zero, 0), c, new(new Vector2(1.5f, 0), 0));
        Check(m.Count == 1 && MathF.Abs(m.Points[0].Separation + 0.5f) < 1e-6f, "two circles touching");
        var gap = Manifold.Separation(c, new(Vector2.Zero, 0), c, new(new Vector2(3, 0), 0), out var n);
        Check(MathF.Abs(gap - 1) < 1e-5f && MathF.Abs(n.X - 1) < 1e-5f, "the gap between them");
        Check(MathF.Abs(Rot.FromAngle(0.5f).Angle - 0.5f) < 1e-6f, "a turn and back");
        Check(!Filter.Default.ShouldCollide(new Filter { Category = 2, Mask = 0 }), "a filter that asks for nothing");
    }

    static void ABallLands()
    {
        using var w = new World();
        Check(w.Gravity.Y == 9.81f, "gravity down the screen");
        Floor(w, 0);
        var ball = Ball(w, new(0, -5), 0.5f);
        Steps(w, 180);
        Check(MathF.Abs(w.Get(ball).Center.Y + 0.5f) < 0.02f && w.TouchingCount == 1, "a ball lands on the floor and stays");
        w.Get(ball).ApplyImpulse(new(1, 0), w.Get(ball).Center);
        Check(w.Get(ball).LinearVelocity.X > 0, "an impulse through the reference");
        w.DestroyBody(ball);
        Check(Unsafe.IsNullRef(ref w.Get(ball)) && !w.Exists(ball) && w.BodyCount == 1, "a stale handle finds nothing");
        Check(Fails(() => w.AddShape(ball, Geometry.Box(1, 1))) == PhysicsStatus.NoSuchBody, "a shape on no body");
    }

    static void Joints()
    {
        using var w = new World();
        var ground = Floor(w, 10);
        var bob = Ball(w, new(3, 0), 0.2f);
        var pin = w.CreateJoint(JointDef.Of(JointType.Revolute, ground, bob, Vector2.Zero));
        Steps(w, 60);
        Check(MathF.Abs(w.Get(bob).Center.Length() - 3) < 0.02f, "a pendulum keeps its length");
        Check(w.Reaction(pin) is not null && w.TypeOf(pin) == JointType.Revolute && w.JointCount == 1, "its reaction and type");
        var bad = JointDef.Of(JointType.Weld, bob, bob, Vector2.Zero);
        Check(Fails(() => w.CreateJoint(bad)) == PhysicsStatus.SameBody, "a body with itself");
        var wheel = Ball(w, new(8, 0), 0.5f);
        var motor = JointDef.Of(JointType.Revolute, ground, wheel, new(8, 0));
        motor.HasMotor = true;
        motor.MotorSpeed = 3;
        motor.MaxMotor = 1000;
        var m = w.CreateJoint(motor);
        Steps(w, 30);
        Check(MathF.Abs(w.Get(wheel).AngularVelocity - 3) < 0.01f, "a motor at its speed");
        w.SetMotor(m, true, -2, 1000);
        Steps(w, 30);
        Check(MathF.Abs(w.Get(wheel).AngularVelocity + 2) < 0.01f, "the motor told another speed");
        w.DestroyBody(bob);
        Check(!w.Exists(pin) && w.Exists(m), "a body takes its joints with it");
    }

    static void Queries()
    {
        using var w = new World();
        var ground = Floor(w, 0);
        Check(w.CastRay(new(0, -5), new(0, 10)) is { } hit && hit.Body == ground && MathF.Abs(hit.Fraction - 0.5f) < 1e-5f, "a ray down to the floor");
        Check(w.CastRay(new(0, -5), new(0, -5)) is null, "a ray away from everything");
        Check(!w.OverlapPoint(new(0, 0.5f)).IsNone && w.OverlapPoint(new(0, -5)).IsNone, "a point in the floor and above it");
        var near = QueryOptions.Default;
        near.Margin = 0.01f;
        var cast = w.CastShape(Geometry.Box(0.25f, 0.25f), new(new Vector2(0, -3), 0), new(0, 5), near);
        Check(cast is { } c && MathF.Abs(c.Fraction * 5 - (2.75f - 0.01f)) < 0.01f, "a box cast down stops short of the floor");
        Span<Overlap> found = stackalloc Overlap[4];
        Check(w.OverlapShape(Geometry.Box(0.25f, 0.25f), new(new Vector2(0, -0.1f), 0), found, near) == 1 && found[0].Body == ground, "a box sunk into the floor");
        Check(w.OverlapAabb(new(new(-30, -30), new(30, 30))).Count == 1, "every box in a box");
    }

    static void Events()
    {
        using var w = new World();
        Floor(w, 0);
        var area = w.CreateBody(BodyDef.Of(BodyType.Static, new(0, -3)));
        var trigger = ShapeDef.Of(Geometry.Box(1, 1));
        trigger.Sensor = true;
        var sensor = w.AddShape(area, trigger);
        Ball(w, new(0, -6), 0.25f);
        int began = 0, ended = 0;
        for (var i = 0; i < 120; i++)
        {
            w.Step(Dt);
            foreach (var e in w.BeginEvents) if (e.Sensor && (e.ShapeA == sensor || e.ShapeB == sensor)) began++;
            foreach (var e in w.EndEvents) if (e.Sensor && (e.ShapeA == sensor || e.ShapeB == sensor)) ended++;
        }
        Check(began == 1 && ended == 1, "a ball falls into a sensor and out of it");
    }

    static void WhatTheCCoreAdds()
    {
        using var w = new World();
        var belt = w.CreateBody(BodyDef.Of(BodyType.Static, new(0, 0.5f)));
        var surface = ShapeDef.Of(Geometry.Box(20, 0.5f));
        surface.HitEvents = true;
        surface.Material.TangentSpeed = 2;
        surface.Material.Friction = 1;
        surface.Material.RollingResistance = 0.3f;
        var shape = w.AddShape(belt, surface);
        var ball = Ball(w, new(-3, -5), 0.25f);
        int hits = 0;
        float speed = 0;
        for (var i = 0; i < 300; i++)
        {
            w.Step(Dt);
            foreach (var h in w.HitEvents) { hits++; speed = h.Speed; }
        }
        Check(hits == 1 && speed > 9 && speed < 11, "one hit, at the speed it fell");
        Check(MathF.Abs(w.Get(ball).LinearVelocity.X - 2) < 0.05f, "carried by the belt, not rolling on it");
        w.Get(shape).Material.TangentSpeed = -2;
        Steps(w, 120);
        Check(MathF.Abs(w.Get(ball).LinearVelocity.X + 2) < 0.05f, "the belt turned back");
    }

    static void SettingsChanged()
    {
        using var w = new World(Settings.Default with { Gravity = Vector2.Zero, HasGravity = true });
        var bullet = Ball(w, new(0, 0), 0.5f);
        w.Get(bullet).LinearVelocity = new(1000, 0);
        Steps(w, 1);
        Check(MathF.Abs(w.Get(bullet).LinearVelocity.X - 400) < 0.01f, "no faster than the most");
        w.Settings = w.Settings with { UnitsPerMetre = 100, Substeps = 2, Gravity = new(0, 50) };
        w.Get(bullet).LinearVelocity = new(1000, 0);
        Steps(w, 1);
        Check(w.Get(bullet).LinearVelocity.X == 1000 && w.Get(bullet).LinearVelocity.Y == 0, "another length, and with it another most, in a world with a body in it");
        Check(w.Settings is { UnitsPerMetre: 100, Substeps: 2, Gravity: { X: 0, Y: 0 } } && w.Gravity == Vector2.Zero, "the gravity stays what it is");
    }

    static void SameWithWorkers()
    {
        using var jobs = new Scheduler();
        float[] xs = new float[2];
        for (var run = 0; run < 2; run++)
        {
            using var w = new World();
            Floor(w, 0);
            Body last = default;
            for (var i = 0; i < 300; i++) last = Ball(w, new((i % 30) * 0.5f - 7, -1 - i / 30), 0.2f);
            Steps(w, 120, run == 0 ? null : jobs);
            xs[run] = w.Get(last).Center.X;
        }
        Check(xs[0] == xs[1], "the same to the bit with workers and without");
    }

    // ---- The Zig library's pile, from C# ------------------------------------------------------

    static uint rng;

    static float Rnd()
    {
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        return (rng >> 8) * (1f / 16777216f);
    }

    static void ThePileToTheBit(string trace)
    {
        var want = File.ReadAllBytes(trace);
        var words = new List<uint>();
        void Put(uint word) => words.Add(word);
        void PutF(float f) => Put(BitConverter.SingleToUInt32Bits(f));

        rng = 0x1234567;
        using var w = new World();
        var bodies = new List<Body>();
        var ground = w.CreateBody(BodyDef.Of(BodyType.Static, Vector2.Zero));
        bodies.Add(ground);
        w.AddShape(ground, Geometry.OffsetBox(20, 0.5f, new(0, 10), 0));
        w.AddShape(ground, Geometry.OffsetBox(0.5f, 10, new(-20, 0), 0));
        w.AddShape(ground, Geometry.OffsetBox(0.5f, 10, new(20, 0), 0));
        w.AddShape(ground, Geometry.OffsetBox(5, 0.3f, new(5, 4), 0.3f));
        for (var i = 0; i < 120; i++)
        {
            float fi = i;
            var x = -15 + Rnd() * 30;
            var d = BodyDef.Of(BodyType.Dynamic, new(x, -2 - fi * 0.4f));
            d.Angle = Rnd() * 6;
            var b = w.CreateBody(d);
            bodies.Add(b);
            switch (i % 5)
            {
                case 0:
                    var ball = ShapeDef.Of(Geometry.CircleOf(0.2f + Rnd() * 0.3f));
                    ball.Material.Restitution = 0.3f;
                    w.AddShape(b, ball);
                    break;
                case 1:
                    var hw = 0.2f + Rnd() * 0.3f;
                    var hh = 0.2f + Rnd() * 0.3f;
                    w.AddShape(b, Geometry.Box(hw, hh));
                    break;
                case 2:
                    w.AddShape(b, Geometry.CapsuleOf(new(-0.3f, 0), new(0.3f, 0), 0.15f + Rnd() * 0.1f));
                    break;
                case 3:
                    var a = 0.2f + Rnd() * 0.2f;
                    var c = 0.2f + Rnd() * 0.2f;
                    w.AddShape(b, Geometry.Hull([new(-a, -c), new(a, -c), new(1.3f * a, 0.2f * c), new(0.3f * a, c), new(-a, 0.6f * c), new(0, 0)]));
                    break;
                default:
                    var plank = ShapeDef.Of(Geometry.Box(0.3f, 0.1f));
                    plank.Material.Friction = 0.2f;
                    plank.Material.Density = 2;
                    w.AddShape(b, plank);
                    var knob = ShapeDef.Of(Geometry.CircleAt(new(0.3f, 0), 0.15f));
                    knob.Material.Friction = 0.2f;
                    knob.Material.Density = 2;
                    w.AddShape(b, knob);
                    break;
            }
        }
        uint begins = 0, ends = 0;
        for (var f = 1; f <= 300; f++)
        {
            w.Step(Dt);
            begins += (uint)w.BeginEvents.Length;
            ends += (uint)w.EndEvents.Length;
            if (f % 50 != 0) continue;
            Put((uint)(1000 + f / 50));
            Put((uint)w.BodyCount);
            Put((uint)w.TouchingCount);
            Put((uint)w.AwakeCount);
            Put((uint)w.ColourCount);
            Put(begins);
            Put(ends);
            foreach (var id in bodies)
            {
                ref var b = ref w.Get(id);
                PutF(b.Center.X);
                PutF(b.Center.Y);
                PutF(b.Angle);
                PutF(b.LinearVelocity.X);
                PutF(b.LinearVelocity.Y);
                PutF(b.AngularVelocity);
                Put(b.Awake ? 1u : 0u);
            }
        }
        Check(want.Length >= words.Count * 4, "the trace holds the pile");
        var first = -1;
        for (var i = 0; i < words.Count && first < 0; i++)
            if (BitConverter.ToUInt32(want, i * 4) != words[i]) first = i;
        Check(first < 0, $"the pile is the Zig library's to the bit (first difference at word {first})");
    }

    static int Main(string[] args)
    {
        Layouts();
        Shapes();
        ABallLands();
        Joints();
        Queries();
        Events();
        WhatTheCCoreAdds();
        SettingsChanged();
        SameWithWorkers();
        if (args.Length > 0) ThePileToTheBit(args[0]);
        Console.WriteLine($"Fluxion.Physics: all {checks} checks passed");
        return 0;
    }
}
