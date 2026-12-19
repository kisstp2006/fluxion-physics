// SPDX-License-Identifier: MIT OR Apache-2.0
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

// Every struct here crosses into the C core as it lies in memory: a bool is the C core's one byte.
[assembly: DisableRuntimeMarshalling]

namespace Fluxion.Physics;

/// <summary>What a call into the C core reports. The numbers are the C ABI's.</summary>
public enum PhysicsStatus
{
    /// <summary>It worked.</summary>
    Ok = 0,
    /// <summary>The world's memory could not be had.</summary>
    OutOfMemory = 1,
    /// <summary>A body handle that is stale or was never given.</summary>
    NoSuchBody = 2,
    /// <summary>A joint or an exception between a body and itself.</summary>
    SameBody = 3,
    /// <summary>Points with no area between them.</summary>
    Degenerate = 4,
    /// <summary>A hull of more than eight corners.</summary>
    TooManyVertices = 5,
    /// <summary>Anything else that cannot be.</summary>
    InvalidArgument = 6,
}

/// <summary>A call into the world failed.</summary>
public sealed class PhysicsException(PhysicsStatus status) : Exception(status switch
{
    PhysicsStatus.OutOfMemory => "out of memory",
    PhysicsStatus.NoSuchBody => "no such body",
    PhysicsStatus.SameBody => "a body with itself",
    PhysicsStatus.Degenerate => "points with no area between them",
    PhysicsStatus.TooManyVertices => "more than eight corners",
    _ => $"fluxion_physics status {(int)status}",
})
{
    /// <summary>The core's status.</summary>
    public PhysicsStatus Status { get; } = status;

    internal static void Check(PhysicsStatus status)
    {
        if (status != PhysicsStatus.Ok) throw new PhysicsException(status);
    }
}

/// <summary>A body: an index and a generation, so a handle to one destroyed finds nothing. Default: none.</summary>
public readonly record struct Body(ulong Value)
{
    /// <summary>Whether this is no body.</summary>
    public bool IsNone => Value == 0;
}

/// <summary>A shape on a body. Default: none.</summary>
public readonly record struct Shape(ulong Value)
{
    /// <summary>Whether this is no shape.</summary>
    public bool IsNone => Value == 0;
}

/// <summary>A joint between two bodies. Default: none.</summary>
public readonly record struct Joint(ulong Value)
{
    /// <summary>Whether this is no joint.</summary>
    public bool IsNone => Value == 0;
}

/// <summary>A turn, as its cosine and sine.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct Rot(float c, float s)
{
    public float C = c, S = s;

    /// <summary>The turn of this many radians, by the core's own sine and cosine: the same bits everywhere.</summary>
    public static Rot FromAngle(float radians) => Native.RotFromAngle(radians);

    /// <summary>The angle back, in [-pi, pi].</summary>
    public readonly float Angle => Native.RotAngle(this);
}

/// <summary>Where a body's origin is and how it is turned.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct Transform(Vector2 p, Rot q)
{
    public Vector2 P = p;
    public Rot Q = q;

    public Transform(Vector2 p, float radians) : this(p, Rot.FromAngle(radians)) { }

    /// <summary>A local point in the world.</summary>
    public readonly Vector2 Apply(Vector2 v) => new Vector2(Q.C * v.X - Q.S * v.Y, Q.S * v.X + Q.C * v.Y) + P;
}

[StructLayout(LayoutKind.Sequential)]
public struct Aabb(Vector2 min, Vector2 max)
{
    public Vector2 Min = min, Max = max;
}

public enum GeometryType : uint { Circle = 0, Polygon = 1, Capsule = 2 }

[StructLayout(LayoutKind.Sequential)]
public struct Circle
{
    public Vector2 Center;
    public float Radius;
}

[StructLayout(LayoutKind.Sequential)]
public struct Capsule
{
    public Vector2 Center1, Center2;
    public float Radius;
}

/// <summary>Eight corners or normals.</summary>
[InlineArray(8)]
public struct Corners
{
    private Vector2 _first;
}

/// <summary>Convex, wound positively, with outward normals.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct Polygon
{
    public uint Count;
    public Corners Vertices, Normals;
}

/// <summary>A circle, a polygon or a capsule: what a shape is.</summary>
[StructLayout(LayoutKind.Explicit, Size = 136)]
public struct Geometry
{
    [FieldOffset(0)] public GeometryType Type;
    [FieldOffset(4)] public Circle Circle;
    [FieldOffset(4)] public Polygon Polygon;
    [FieldOffset(4)] public Capsule Capsule;

    public static Geometry CircleOf(float radius) => Native.CircleGeometry(Vector2.Zero, radius);
    public static Geometry CircleAt(Vector2 center, float radius) => Native.CircleGeometry(center, radius);
    public static Geometry CapsuleOf(Vector2 center1, Vector2 center2, float radius) => Native.CapsuleGeometry(center1, center2, radius);
    /// <summary>A box of half extents, centred on the body's origin.</summary>
    public static Geometry Box(float halfWidth, float halfHeight) => Native.Box(halfWidth, halfHeight);
    public static Geometry OffsetBox(float halfWidth, float halfHeight, Vector2 center, float radians) => Native.OffsetBox(halfWidth, halfHeight, center, radians);

    /// <summary>The convex hull of up to 64 points, in any order.</summary>
    public static unsafe Geometry Hull(ReadOnlySpan<Vector2> points)
    {
        Geometry g;
        fixed (Vector2* p = points) PhysicsException.Check(Native.PolygonFromPoints(p, (nuint)points.Length, &g));
        return g;
    }

    public readonly unsafe MassData Mass(float density)
    {
        var g = this;
        return Native.GeometryMass(&g, density);
    }

    public readonly unsafe Aabb Bounds(Transform xf)
    {
        var g = this;
        return Native.GeometryAabb(&g, xf);
    }
}

[StructLayout(LayoutKind.Sequential)]
public struct MassData
{
    public float Mass;
    public Vector2 Center;
    public float Inertia;
}

/// <summary>How a pair makes one friction or restitution from its two shapes'.</summary>
public enum Mix : uint { GeometricMean = 0, Minimum = 1, Maximum = 2, SumClamped = 3 }

[StructLayout(LayoutKind.Sequential)]
public struct Material
{
    public float Friction, Restitution, Density;
    /// <summary>Against rolling: the pair takes the larger, and the torque against rolling is it times the
    /// normal force times the rounder shape's radius. 0: none.</summary>
    public float RollingResistance;
    /// <summary>A conveyor: the surface moves along its outline at this speed, clockwise on the screen. The
    /// pair's is the sum. 0: still.</summary>
    public float TangentSpeed;
}

/// <summary>Thirty-two category bits, a mask, and a group.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct Filter
{
    public uint Category, Mask;
    public short Group;

    public static Filter Default => new() { Category = 1, Mask = uint.MaxValue };
    public readonly bool ShouldCollide(Filter other) => Native.FilterShouldCollide(this, other);
    public readonly bool ShouldSense(Filter other) => Native.FilterShouldSense(this, other);
}

public enum FilterRule : uint { Both = 0, Either = 1 }

[StructLayout(LayoutKind.Sequential)]
public struct ShapeDef
{
    public Geometry Geometry;
    public Material Material;
    public Filter Filter;
    public bool Sensor, OneWay, HitEvents;
    public Vector2 OneWayDirection;
    public ulong UserData;

    /// <summary>The defaults: friction 0.6, density 1, every mask bit, held from above if one-way.</summary>
    public static unsafe ShapeDef Of(Geometry geometry)
    {
        ShapeDef d;
        Native.ShapeDefInit(&d, geometry);
        return d;
    }
}

[StructLayout(LayoutKind.Sequential)]
public struct Settings
{
    public Vector2 Gravity;
    public bool HasGravity, EnableSleep, EnableContinuous;
    public float UnitsPerMetre;
    public uint Substeps;
    public float LinearSlop, RestitutionThreshold, MaxPushSpeed;
    public float ContactHertz, ContactDampingRatio, JointHertz, JointDampingRatio;
    public float MaxSpeed, SleepThreshold, TimeToSleep, HitEventThreshold;
    public FilterRule FilterRule;
    public Mix FrictionMix, RestitutionMix;

    public static unsafe Settings Default
    {
        get
        {
            Settings s;
            Native.SettingsInit(&s);
            return s;
        }
    }
}

public enum BodyType : uint { Static = 0, Kinematic = 1, Dynamic = 2 }

[StructLayout(LayoutKind.Sequential)]
public struct BodyDef
{
    public BodyType Type;
    public Vector2 Position;
    public float Angle;
    public Vector2 LinearVelocity;
    public float AngularVelocity;
    public float LinearDamping, AngularDamping, GravityScale;
    public bool FixedRotation, AllowSleep, Bullet;
    public ulong UserData;

    public static unsafe BodyDef Of(BodyType type, Vector2 position)
    {
        BodyDef d;
        Native.BodyDefInit(&d);
        d.Type = type;
        d.Position = position;
        return d;
    }
}

/// <summary>A body as it is, written to in place through <see cref="World.Get"/>.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct BodyData
{
    public Transform Transform;
    public Vector2 Center;
    public float Angle, AngularVelocity;
    public Vector2 LinearVelocity;
    public float InvMass, InvInertia, Extent, MinExtent;
    public byte Type;
    public bool FixedRotation, AllowSleep, Bullet, Awake, Teleported, StoppedShort;
    public byte Reserved;
    public Vector2 Force;
    public float Torque, Mass, Inertia;
    public Vector2 LocalCenter;
    public float LinearDamping, AngularDamping, GravityScale, SleepTime;
    public uint ShapeCount;
    public Shape FirstShape;
    public ulong UserData;

    public unsafe void SetTransform(Vector2 position, float radians) { fixed (BodyData* b = &this) Native.BodySetTransform(b, position, radians); }
    public unsafe void Wake() { fixed (BodyData* b = &this) Native.BodyWake(b); }
    public unsafe void ApplyForce(Vector2 force) { fixed (BodyData* b = &this) Native.BodyApplyForce(b, force); }
    public unsafe void ApplyForceAt(Vector2 force, Vector2 point) { fixed (BodyData* b = &this) Native.BodyApplyForceAt(b, force, point); }
    public unsafe void ApplyTorque(float torque) { fixed (BodyData* b = &this) Native.BodyApplyTorque(b, torque); }
    public unsafe void ApplyImpulse(Vector2 impulse, Vector2 point) { fixed (BodyData* b = &this) Native.BodyApplyImpulse(b, impulse, point); }
    public unsafe void ApplyAngularImpulse(float impulse) { fixed (BodyData* b = &this) Native.BodyApplyAngularImpulse(b, impulse); }
    public unsafe readonly Vector2 VelocityAt(Vector2 point) { fixed (BodyData* b = &this) return Native.BodyVelocityAt(b, point); }
    public unsafe readonly float KineticEnergy { get { fixed (BodyData* b = &this) return Native.BodyKineticEnergy(b); } }
}

public enum JointType : uint { Distance = 0, Revolute = 1, Prismatic = 2, Weld = 3, Mouse = 4, Wheel = 5 }

[StructLayout(LayoutKind.Sequential)]
public struct Spring(float hertz, float dampingRatio)
{
    public float Hertz = hertz, DampingRatio = dampingRatio;
}

/// <summary>Every joint's definition in one; <see cref="Of"/> gives each type its defaults. Anchors are in
/// the world: <see cref="AnchorA"/> is the hinge, slider or weld point, a distance joint's anchor on A and a
/// mouse joint's target.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct JointDef
{
    public JointType Type;
    public Body BodyA, BodyB;
    public Vector2 AnchorA, AnchorB, Axis;
    public float Length, MinLength, MaxLength;
    public Spring Spring, AngularSpring;
    public float Lower, Upper, MotorSpeed, MaxMotor, MaxForce;
    public bool HasLength, HasSpring, HasAngularSpring, HasLimit, HasMotor, HasMaxForce;
    public bool CollideConnected;
    public ulong UserData;

    public static unsafe JointDef Of(JointType type, Body a, Body b, Vector2 anchor)
    {
        JointDef d;
        Native.JointDefInit(&d, type);
        d.BodyA = a;
        d.BodyB = b;
        d.AnchorA = anchor;
        return d;
    }
}

[StructLayout(LayoutKind.Sequential)]
public struct ContactEvent
{
    public Shape ShapeA, ShapeB;
    public Body BodyA, BodyB;
    public bool Sensor;
}

/// <summary>Something struck a shape with hit events on faster than the threshold.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct HitEvent
{
    public Shape ShapeA, ShapeB;
    public Body BodyA, BodyB;
    public Vector2 Point, Normal;
    public float Speed;
}

[StructLayout(LayoutKind.Sequential)]
public struct QueryOptions
{
    public Filter Filter;
    public Body Ignore;
    public float Margin;
    public bool Sensors;

    public static unsafe QueryOptions Default
    {
        get
        {
            QueryOptions o;
            Native.QueryOptionsInit(&o);
            return o;
        }
    }
}

[StructLayout(LayoutKind.Sequential)]
public struct Hit
{
    public Shape Shape;
    public Body Body;
    public Vector2 Point, Normal;
    public float Fraction;
}

[StructLayout(LayoutKind.Sequential)]
public struct Overlap
{
    public Shape Shape;
    public Body Body;
    public Vector2 Normal;
    public float Depth;
}

[StructLayout(LayoutKind.Sequential)]
public struct ManifoldPoint
{
    public Vector2 Point;
    public float Separation;
    public ushort Id;
}

[InlineArray(2)]
public struct ManifoldPoints
{
    private ManifoldPoint _first;
}

[StructLayout(LayoutKind.Sequential)]
public struct Manifold
{
    public Vector2 Normal;
    public ManifoldPoints Points;
    public uint Count;

    /// <summary>Where two shapes touch, or are within <paramref name="margin"/> of touching.</summary>
    public static unsafe Manifold Of(Geometry a, Transform xa, Geometry b, Transform xb, float margin = 0) =>
        Native.Collide(&a, xa, &b, xb, margin);

    /// <summary>How far apart (negative: how deep), and the way from A to B.</summary>
    public static unsafe float Separation(Geometry a, Transform xa, Geometry b, Transform xb, out Vector2 normal)
    {
        Vector2 n;
        var gap = Native.Separation(&a, xa, &b, xb, &n);
        normal = n;
        return gap;
    }
}
