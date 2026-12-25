// SPDX-License-Identifier: MIT OR Apache-2.0
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Fluxion.Physics;

/// <summary>Rigid bodies in the plane: bodies with shapes, joints between them, a step that moves them, and
/// queries. Down is +y, as on a screen. Not thread-safe: one thread at a time, and a step spreads itself over
/// a <see cref="Scheduler"/>'s workers.</summary>
public sealed unsafe class World : IDisposable
{
    private void* _core;

    /// <summary>The version of the C ABI the library speaks.</summary>
    public static uint AbiVersion => Native.AbiVersionOf();

    /// <summary>An empty world with these settings, or the defaults.</summary>
    public World(Settings? settings = null)
    {
        if (Native.AbiVersionOf() != Native.AbiVersion) throw new InvalidOperationException("fluxion_physics ABI mismatch");
        var s = settings ?? Settings.Default;
        void* core;
        PhysicsException.Check(Native.WorldCreate(&s, &core));
        _core = core;
    }

    internal void* Core => _core != null ? _core : throw new ObjectDisposedException(nameof(World));

    /// <summary>Gives the world's memory back; every body, shape and joint goes with it.</summary>
    public void Dispose()
    {
        if (_core == null) return;
        Native.WorldDestroy(_core);
        _core = null;
    }

    /// <summary>What it steps with; set, all of it but the gravity holds from the next step on, and what is in the world stays
    /// in it: <c>world.Settings = world.Settings with { Substeps = 8 }</c>.</summary>
    public Settings Settings
    {
        get => *Native.WorldSettings(Core);
        set => Native.WorldSetSettings(Core, &value);
    }

    public Vector2 Gravity
    {
        get => Native.WorldGravity(Core);
        set => Native.WorldSetGravity(Core, value);
    }

    /// <summary>One step of <paramref name="dt"/> seconds, on the scheduler's workers and this thread, or on
    /// this thread alone. The same numbers either way.</summary>
    public void Step(float dt, Scheduler? jobs = null) => PhysicsException.Check(Native.WorldStep(Core, dt, jobs is null ? null : jobs.Core));

    public int BodyCount => (int)Native.BodyCount(Core);
    public int ShapeCount => (int)Native.ShapeCount(Core);
    public int JointCount => (int)Native.JointCount(Core);
    /// <summary>Dynamic bodies awake.</summary>
    public int AwakeCount => (int)Native.AwakeCount(Core);
    /// <summary>Pairs of shapes touching after the last step, sleeping ones included.</summary>
    public int TouchingCount => (int)Native.TouchingCount(Core);
    /// <summary>How many colours the last step's contacts took.</summary>
    public int ColourCount => (int)Native.ColourCount(Core);
    public ulong StepCount => Native.StepCount(Core);

    // ---- Bodies ---------------------------------------------------------------------------------

    public Body CreateBody(in BodyDef def)
    {
        Body b;
        fixed (BodyDef* d = &def) PhysicsException.Check(Native.BodyCreate(Core, d, &b));
        return b;
    }

    /// <summary>Its shapes, its joints and its exceptions go with it.</summary>
    public void DestroyBody(Body body) => Native.BodyDestroy(Core, body);

    /// <summary>The body as it is, to read and write in place; good until the next body is made or destroyed.
    /// A null reference when the handle is stale (see <see cref="Unsafe.IsNullRef{T}(ref readonly T)"/>).</summary>
    public ref BodyData Get(Body body) => ref Unsafe.AsRef<BodyData>(Native.BodyGet(Core, body));

    public bool Exists(Body body) => Native.BodyGet(Core, body) != null;

    /// <summary>Every body alive, in slot order.</summary>
    public List<Body> Bodies()
    {
        var all = new List<Body>(BodyCount);
        nuint cursor = 0;
        Body b;
        while (Native.BodyNext(Core, &cursor, &b)) all.Add(b);
        return all;
    }

    /// <summary>Its mass again from its shapes, after one was changed in place.</summary>
    public void UpdateMass(Body body) => Native.BodyUpdateMass(Core, body);

    // ---- Shapes ---------------------------------------------------------------------------------

    public Shape AddShape(Body body, in ShapeDef def)
    {
        Shape s;
        fixed (ShapeDef* d = &def) PhysicsException.Check(Native.ShapeAdd(Core, body, d, &s));
        return s;
    }

    public Shape AddShape(Body body, Geometry geometry) => AddShape(body, ShapeDef.Of(geometry));

    public void RemoveShape(Shape shape) => Native.ShapeRemove(Core, shape);

    /// <summary>The shape's definition, written to in place (a friction, a filter, a conveyor's speed). A null
    /// reference when the handle is stale.</summary>
    public ref ShapeDef Get(Shape shape) => ref Unsafe.AsRef<ShapeDef>(Native.ShapeGet(Core, shape));

    public Body BodyOf(Shape shape) => Native.ShapeBody(Core, shape);

    /// <summary>The shapes on a body.</summary>
    /// <summary>The shape after <paramref name="shape"/> on its body, or none: from a body's <c>FirstShape</c>, every one
    /// of its shapes without a list.</summary>
    public Shape NextShapeOnBody(Shape shape) => Native.ShapeNextOnBody(Core, shape);

    public List<Shape> ShapesOf(Body body)
    {
        var all = new List<Shape>();
        ref var b = ref Get(body);
        if (Unsafe.IsNullRef(ref b)) return all;
        for (var s = b.FirstShape; !s.IsNone; s = Native.ShapeNextOnBody(Core, s)) all.Add(s);
        return all;
    }

    // ---- Joints ---------------------------------------------------------------------------------

    public Joint CreateJoint(in JointDef def)
    {
        Joint j;
        fixed (JointDef* d = &def) PhysicsException.Check(Native.JointCreate(Core, d, &j));
        return j;
    }

    public void DestroyJoint(Joint joint) => Native.JointDestroy(Core, joint);
    public bool Exists(Joint joint) => Native.JointExists(Core, joint);
    public JointType TypeOf(Joint joint) => Native.JointTypeOf(Core, joint);

    /// <summary>Its two anchors where the bodies are now (a mouse joint's: its target and the point held).</summary>
    public (Vector2 A, Vector2 B) Anchors(Joint joint)
    {
        Vector2 a, b;
        Native.JointAnchors(Core, joint, &a, &b);
        return (a, b);
    }

    /// <summary>The force and torque it held the bodies together with over the last step; null when gone.</summary>
    public (Vector2 Force, float Torque)? Reaction(Joint joint)
    {
        Vector2 force;
        float torque;
        return Native.JointReaction(Core, joint, &force, &torque) ? (force, torque) : null;
    }

    public void SetTarget(Joint joint, Vector2 target) => Native.JointSetTarget(Core, joint, target);
    public void SetMotor(Joint joint, bool on, float speed, float maxMotor) => Native.JointSetMotor(Core, joint, on, speed, maxMotor);
    public void SetSpring(Joint joint, bool on, Spring spring) => Native.JointSetSpring(Core, joint, on, spring);
    public void SetLimit(Joint joint, bool on, float lower, float upper) => Native.JointSetLimit(Core, joint, on, lower, upper);
    public void SetLength(Joint joint, float length) => Native.JointSetLength(Core, joint, length);

    /// <summary>Two bodies kept apart whatever their filters say. Counted: added twice, removed twice.</summary>
    public void AddException(Body a, Body b) => PhysicsException.Check(Native.ExceptionAdd(Core, a, b));
    public void RemoveException(Body a, Body b) => Native.ExceptionRemove(Core, a, b);
    public bool HasException(Body a, Body b) => Native.ExceptionHas(Core, a, b);

    // ---- What a step reports -----------------------------------------------------------------------

    /// <summary>The pairs that started touching in the last step; good until the next step.</summary>
    public ReadOnlySpan<ContactEvent> BeginEvents
    {
        get
        {
            nuint n;
            var e = Native.BeginEvents(Core, &n);
            return new(e, (int)n);
        }
    }

    /// <summary>The pairs that stopped touching in the last step; good until the next step.</summary>
    public ReadOnlySpan<ContactEvent> EndEvents
    {
        get
        {
            nuint n;
            var e = Native.EndEvents(Core, &n);
            return new(e, (int)n);
        }
    }

    /// <summary>What struck a shape with hit events on harder than the threshold in the last step.</summary>
    public ReadOnlySpan<HitEvent> HitEvents
    {
        get
        {
            nuint n;
            var e = Native.HitEvents(Core, &n);
            return new(e, (int)n);
        }
    }

    // ---- Queries ------------------------------------------------------------------------------------

    /// <summary>The first shape along origin + t * translation, t in [0, 1]; null if nothing.</summary>
    public Hit? CastRay(Vector2 origin, Vector2 translation, QueryOptions? options = null)
    {
        var o = options ?? QueryOptions.Default;
        Hit h;
        return Native.CastRay(Core, origin, translation, &o, &h) ? h : null;
    }

    /// <summary>A shape under the point, or none.</summary>
    public Shape OverlapPoint(Vector2 point) => Native.OverlapPoint(Core, point);

    /// <summary>The first shape <paramref name="geometry"/> at <paramref name="xf"/>, carried along
    /// <paramref name="translation"/>, comes within the margin of: what a character moves by.</summary>
    public Hit? CastShape(Geometry geometry, Transform xf, Vector2 translation, QueryOptions? options = null)
    {
        var o = options ?? QueryOptions.Default;
        Hit h;
        return Native.CastShape(Core, &geometry, xf, translation, &o, &h) ? h : null;
    }

    /// <summary>The shapes <paramref name="geometry"/> at <paramref name="xf"/> is within the margin of, with the
    /// way out of each, as many as <paramref name="found"/> holds; how many.</summary>
    public int OverlapShape(Geometry geometry, Transform xf, Span<Overlap> found, QueryOptions? options = null)
    {
        var o = options ?? QueryOptions.Default;
        fixed (Overlap* f = found) return (int)Native.OverlapShape(Core, &geometry, xf, &o, f, (nuint)found.Length);
    }

    /// <summary>Every shape whose box overlaps <paramref name="box"/>.</summary>
    public List<Shape> OverlapAabb(Aabb box)
    {
        var found = new List<Shape>();
        var handle = GCHandle.Alloc(found);
        try
        {
            Native.OverlapAabb(Core, box, &Collect, (void*)GCHandle.ToIntPtr(handle));
        }
        finally
        {
            handle.Free();
        }
        return found;
    }

    [UnmanagedCallersOnly(CallConvs = [typeof(CallConvCdecl)])]
    private static byte Collect(void* context, Shape shape)
    {
        var list = (List<Shape>)GCHandle.FromIntPtr((nint)context).Target!;
        list.Add(shape);
        return 1;
    }
}

/// <summary>A Fluxion Jobs scheduler from the same library, for <see cref="World.Step"/> to spread over.</summary>
public sealed unsafe class Scheduler : IDisposable
{
    private void* _core;

    /// <summary>A scheduler with <paramref name="workers"/> threads: null for one fewer than the CPUs, 0 for
    /// none (the caller does everything).</summary>
    public Scheduler(int? workers = null)
    {
        Native.JobOptions options;
        Native.JobOptionsInit(&options);
        if (workers is { } count) options.Workers = (uint)count;
        void* core;
        if (Native.JobsCreate(&options, &core) != 0) throw new PhysicsException(PhysicsStatus.OutOfMemory);
        _core = core;
    }

    internal void* Core => _core != null ? _core : throw new ObjectDisposedException(nameof(Scheduler));

    /// <summary>The worker threads.</summary>
    public int WorkerCount => (int)Native.JobsWorkerCount(Core);

    /// <summary>Stops the workers and gives the scheduler back.</summary>
    public void Dispose()
    {
        if (_core == null) return;
        Native.JobsDestroy(_core);
        _core = null;
    }
}
