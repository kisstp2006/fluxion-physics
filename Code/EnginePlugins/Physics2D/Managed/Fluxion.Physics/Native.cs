// SPDX-License-Identifier: MIT OR Apache-2.0
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Fluxion.Physics;

/// <summary>The C core's API, as Code/EnginePlugins/Physics2D/fluxion_physics.h declares it, and the scheduler
/// the same library carries (fluxion_jobs.h).</summary>
internal static unsafe partial class Native
{
    private const string Library = "fluxion_physics";
    internal const uint AbiVersion = 1;

    [LibraryImport(Library, EntryPoint = "fx_physics_abi_version")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial uint AbiVersionOf();

    [LibraryImport(Library, EntryPoint = "fx_physics_rot_from_angle")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial Rot RotFromAngle(float radians);

    [LibraryImport(Library, EntryPoint = "fx_physics_rot_angle")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial float RotAngle(Rot q);

    // ---- Geometry

    [LibraryImport(Library, EntryPoint = "fx_physics_circle_geometry")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial Geometry CircleGeometry(Vector2 center, float radius);

    [LibraryImport(Library, EntryPoint = "fx_physics_capsule_geometry")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial Geometry CapsuleGeometry(Vector2 center1, Vector2 center2, float radius);

    [LibraryImport(Library, EntryPoint = "fx_physics_box")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial Geometry Box(float halfWidth, float halfHeight);

    [LibraryImport(Library, EntryPoint = "fx_physics_offset_box")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial Geometry OffsetBox(float halfWidth, float halfHeight, Vector2 center, float radians);

    [LibraryImport(Library, EntryPoint = "fx_physics_polygon_from_points")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial PhysicsStatus PolygonFromPoints(Vector2* points, nuint count, Geometry* output);

    [LibraryImport(Library, EntryPoint = "fx_physics_geometry_mass")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial MassData GeometryMass(Geometry* g, float density);

    [LibraryImport(Library, EntryPoint = "fx_physics_geometry_aabb")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial Aabb GeometryAabb(Geometry* g, Transform xf);

    [LibraryImport(Library, EntryPoint = "fx_physics_filter_should_collide")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    [return: MarshalAs(UnmanagedType.U1)]
    internal static partial bool FilterShouldCollide(Filter a, Filter b);

    [LibraryImport(Library, EntryPoint = "fx_physics_filter_should_sense")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    [return: MarshalAs(UnmanagedType.U1)]
    internal static partial bool FilterShouldSense(Filter a, Filter b);

    [LibraryImport(Library, EntryPoint = "fx_physics_collide")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial Manifold Collide(Geometry* a, Transform xa, Geometry* b, Transform xb, float margin);

    [LibraryImport(Library, EntryPoint = "fx_physics_separation")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial float Separation(Geometry* a, Transform xa, Geometry* b, Transform xb, Vector2* normal);

    // ---- Definitions

    [LibraryImport(Library, EntryPoint = "fx_physics_shape_def_init")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void ShapeDefInit(ShapeDef* def, Geometry geometry);

    [LibraryImport(Library, EntryPoint = "fx_physics_settings_init")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void SettingsInit(Settings* settings);

    [LibraryImport(Library, EntryPoint = "fx_physics_body_def_init")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyDefInit(BodyDef* def);

    [LibraryImport(Library, EntryPoint = "fx_physics_joint_def_init")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void JointDefInit(JointDef* def, JointType type);

    [LibraryImport(Library, EntryPoint = "fx_physics_query_options_init")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void QueryOptionsInit(QueryOptions* options);

    // ---- The world

    [LibraryImport(Library, EntryPoint = "fx_physics_world_create")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial PhysicsStatus WorldCreate(Settings* settings, void** output);

    [LibraryImport(Library, EntryPoint = "fx_physics_world_destroy")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void WorldDestroy(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics_world_settings")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial Settings* WorldSettings(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics_world_set_settings")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void WorldSetSettings(void* world, Settings* settings);

    [LibraryImport(Library, EntryPoint = "fx_physics_world_gravity")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial Vector2 WorldGravity(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics_world_set_gravity")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void WorldSetGravity(void* world, Vector2 gravity);

    [LibraryImport(Library, EntryPoint = "fx_physics_world_step")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial PhysicsStatus WorldStep(void* world, float dt, void* jobs);

    [LibraryImport(Library, EntryPoint = "fx_physics_body_count")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint BodyCount(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics_shape_count")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint ShapeCount(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics_joint_count")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint JointCount(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics_awake_count")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint AwakeCount(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics_touching_count")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint TouchingCount(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics_colour_count")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint ColourCount(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics_step_count")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial ulong StepCount(void* world);

    // ---- Bodies

    [LibraryImport(Library, EntryPoint = "fx_physics_body_create")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial PhysicsStatus BodyCreate(void* world, BodyDef* def, Body* output);

    [LibraryImport(Library, EntryPoint = "fx_physics_body_destroy")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyDestroy(void* world, Body body);

    [LibraryImport(Library, EntryPoint = "fx_physics_body_get")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial BodyData* BodyGet(void* world, Body body);

    [LibraryImport(Library, EntryPoint = "fx_physics_body_next")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    [return: MarshalAs(UnmanagedType.U1)]
    internal static partial bool BodyNext(void* world, nuint* cursor, Body* output);

    [LibraryImport(Library, EntryPoint = "fx_physics_body_update_mass")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyUpdateMass(void* world, Body body);

    [LibraryImport(Library, EntryPoint = "fx_physics_body_set_transform")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodySetTransform(BodyData* body, Vector2 position, float radians);

    [LibraryImport(Library, EntryPoint = "fx_physics_body_wake")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyWake(BodyData* body);

    [LibraryImport(Library, EntryPoint = "fx_physics_body_apply_force")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyApplyForce(BodyData* body, Vector2 force);

    [LibraryImport(Library, EntryPoint = "fx_physics_body_apply_force_at")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyApplyForceAt(BodyData* body, Vector2 force, Vector2 point);

    [LibraryImport(Library, EntryPoint = "fx_physics_body_apply_torque")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyApplyTorque(BodyData* body, float torque);

    [LibraryImport(Library, EntryPoint = "fx_physics_body_apply_impulse")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyApplyImpulse(BodyData* body, Vector2 impulse, Vector2 point);

    [LibraryImport(Library, EntryPoint = "fx_physics_body_apply_angular_impulse")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyApplyAngularImpulse(BodyData* body, float impulse);

    [LibraryImport(Library, EntryPoint = "fx_physics_body_velocity_at")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial Vector2 BodyVelocityAt(BodyData* body, Vector2 point);

    [LibraryImport(Library, EntryPoint = "fx_physics_body_kinetic_energy")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial float BodyKineticEnergy(BodyData* body);

    // ---- Shapes

    [LibraryImport(Library, EntryPoint = "fx_physics_shape_add")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial PhysicsStatus ShapeAdd(void* world, Body body, ShapeDef* def, Shape* output);

    [LibraryImport(Library, EntryPoint = "fx_physics_shape_remove")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void ShapeRemove(void* world, Shape shape);

    [LibraryImport(Library, EntryPoint = "fx_physics_shape_get")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial ShapeDef* ShapeGet(void* world, Shape shape);

    [LibraryImport(Library, EntryPoint = "fx_physics_shape_body")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial Body ShapeBody(void* world, Shape shape);

    [LibraryImport(Library, EntryPoint = "fx_physics_shape_next_on_body")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial Shape ShapeNextOnBody(void* world, Shape shape);

    // ---- Joints

    [LibraryImport(Library, EntryPoint = "fx_physics_joint_create")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial PhysicsStatus JointCreate(void* world, JointDef* def, Joint* output);

    [LibraryImport(Library, EntryPoint = "fx_physics_joint_destroy")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void JointDestroy(void* world, Joint joint);

    [LibraryImport(Library, EntryPoint = "fx_physics_joint_exists")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    [return: MarshalAs(UnmanagedType.U1)]
    internal static partial bool JointExists(void* world, Joint joint);

    [LibraryImport(Library, EntryPoint = "fx_physics_joint_get_type")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial JointType JointTypeOf(void* world, Joint joint);

    [LibraryImport(Library, EntryPoint = "fx_physics_joint_anchors")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void JointAnchors(void* world, Joint joint, Vector2* a, Vector2* b);

    [LibraryImport(Library, EntryPoint = "fx_physics_joint_reaction")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    [return: MarshalAs(UnmanagedType.U1)]
    internal static partial bool JointReaction(void* world, Joint joint, Vector2* force, float* torque);

    [LibraryImport(Library, EntryPoint = "fx_physics_joint_set_target")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void JointSetTarget(void* world, Joint joint, Vector2 target);

    [LibraryImport(Library, EntryPoint = "fx_physics_joint_set_motor")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void JointSetMotor(void* world, Joint joint, [MarshalAs(UnmanagedType.U1)] bool on, float speed, float maxMotor);

    [LibraryImport(Library, EntryPoint = "fx_physics_joint_set_spring")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void JointSetSpring(void* world, Joint joint, [MarshalAs(UnmanagedType.U1)] bool on, Spring spring);

    [LibraryImport(Library, EntryPoint = "fx_physics_joint_set_limit")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void JointSetLimit(void* world, Joint joint, [MarshalAs(UnmanagedType.U1)] bool on, float lower, float upper);

    [LibraryImport(Library, EntryPoint = "fx_physics_joint_set_length")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void JointSetLength(void* world, Joint joint, float length);

    [LibraryImport(Library, EntryPoint = "fx_physics_collision_exception_add")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial PhysicsStatus ExceptionAdd(void* world, Body a, Body b);

    [LibraryImport(Library, EntryPoint = "fx_physics_collision_exception_remove")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void ExceptionRemove(void* world, Body a, Body b);

    [LibraryImport(Library, EntryPoint = "fx_physics_collision_exception_has")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    [return: MarshalAs(UnmanagedType.U1)]
    internal static partial bool ExceptionHas(void* world, Body a, Body b);

    // ---- Events and queries

    [LibraryImport(Library, EntryPoint = "fx_physics_begin_events")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial ContactEvent* BeginEvents(void* world, nuint* count);

    [LibraryImport(Library, EntryPoint = "fx_physics_end_events")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial ContactEvent* EndEvents(void* world, nuint* count);

    [LibraryImport(Library, EntryPoint = "fx_physics_hit_events")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial HitEvent* HitEvents(void* world, nuint* count);

    [LibraryImport(Library, EntryPoint = "fx_physics_cast_ray")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    [return: MarshalAs(UnmanagedType.U1)]
    internal static partial bool CastRay(void* world, Vector2 origin, Vector2 translation, QueryOptions* options, Hit* output);

    [LibraryImport(Library, EntryPoint = "fx_physics_overlap_point")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial Shape OverlapPoint(void* world, Vector2 point);

    [LibraryImport(Library, EntryPoint = "fx_physics_cast_shape")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    [return: MarshalAs(UnmanagedType.U1)]
    internal static partial bool CastShape(void* world, Geometry* g, Transform xf, Vector2 translation, QueryOptions* options, Hit* output);

    [LibraryImport(Library, EntryPoint = "fx_physics_overlap_shape")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint OverlapShape(void* world, Geometry* g, Transform xf, QueryOptions* options, Overlap* output, nuint capacity);

    [LibraryImport(Library, EntryPoint = "fx_physics_overlap_aabb")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void OverlapAabb(void* world, Aabb box, delegate* unmanaged[Cdecl]<void*, Shape, byte> visit, void* context);

    // ---- The scheduler a step runs on, from the same library

    [StructLayout(LayoutKind.Sequential)]
    internal struct JobOptions
    {
        internal uint Workers, Capacity, Edges, Flags, SpinUs, Reserved;
        internal nuint StackSize;
        internal void* Alloc, FreeFn, Context;
    }

    [LibraryImport(Library, EntryPoint = "fx_jobs_options_init")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void JobOptionsInit(JobOptions* options);

    [LibraryImport(Library, EntryPoint = "fx_jobs_create")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial int JobsCreate(JobOptions* options, void** jobs);

    [LibraryImport(Library, EntryPoint = "fx_jobs_destroy")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void JobsDestroy(void* jobs);

    [LibraryImport(Library, EntryPoint = "fx_jobs_worker_count")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial uint JobsWorkerCount(void* jobs);
}
