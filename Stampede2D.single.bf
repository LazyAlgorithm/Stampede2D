// Stampede2D - single-file amalgamation.
// Generated from src/ (74 files) by tools/amalgamate.py. Do not edit.
// Copy this file into another Beef project's src/ folder to use Stampede2D.

using System;
using System.Collections;
using Stampede2D.Colliders;
using Stampede2D.Globals;
using Stampede2D.Joints;
using Stampede2D.Bodies;
using Stampede2D;
using Stampede2D.Collision;
using System.Threading;
using System.Diagnostics;
using Stampede2D.Serialization;
using Stampede2D.Threading;
using System.Reflection;

// ---------------------------------------------------------------------------
// src/Bodies/BodyId.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Bodies;

public enum BodyStatus2D : uint32
{
	Sleeping = 1,
	Continuous = 2,
	Dynamic = 4,
	Kinematic = 8,
	Static = 16,
	OutOfWorld = 32
}

// Lightweight handle into the SoA body storage. The generation invalidates
// handles to slots that have since been destroyed and reused.
public struct BodyId
{
	public uint32 index;
	public uint32 generation;

	public this(uint32 index, uint32 generation)
	{
		this.index = index;
		this.generation = generation;
	}

	public bool IsValid => generation != 0 && index != uint32.MaxValue;

	public static BodyId Invalid => .(uint32.MaxValue, 0);

	public bool Equals(BodyId other)
	{
		return index == other.index && generation == other.generation;
	}

	public int GetHashCode()
	{
		uint64 hash = ((uint64)generation << 32) | (uint64)index;
		return (int)(hash ^ (hash >> 32));
	}

	public static bool operator==(BodyId lhs, BodyId rhs)
	{
		return lhs.index == rhs.index && lhs.generation == rhs.generation;
	}

	public static bool operator!=(BodyId lhs, BodyId rhs)
	{
		return !(lhs == rhs);
	}
}

// Lightweight handle into ShapeStorage. The index addresses the shared ShapeMeta
// slot, while the generation invalidates handles whose shape has been removed,
// including when that slot is later reused by an unrelated shape.
public struct ShapeId
{
	public uint32 index;
	public uint32 generation;

	public this(uint32 index, uint32 generation)
	{
		this.index = index;
		this.generation = generation;
	}

	public bool IsValid => generation != 0 && index != uint32.MaxValue;

	public static ShapeId Invalid => .(uint32.MaxValue, 0);

	public bool Equals(ShapeId other)
	{
		return index == other.index && generation == other.generation;
	}

	public int GetHashCode()
	{
		uint64 hash = ((uint64)generation << 32) | (uint64)index;
		return (int)(hash ^ (hash >> 32));
	}

	public static bool operator==(ShapeId lhs, ShapeId rhs)
	{
		return lhs.index == rhs.index && lhs.generation == rhs.generation;
	}

	public static bool operator!=(ShapeId lhs, ShapeId rhs)
	{
		return !(lhs == rhs);
	}
}


// ---------------------------------------------------------------------------
// src/Bodies/BodyStorage.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Bodies;

public enum BodyFlags : uint8
{
	None = 0,
	IsStatic = 1,
	FreezeRotation = 2,
	IsSleeping = 4,
	// Past PhysicsWorld.maxCoordinate (or non-finite): frozen out of the solve.
	OutOfWorld = 8,
	// Per-axis position locks: that velocity component is zeroed every tick.
	LockX = 16,
	LockY = 32,
	// Continuous collision against other dynamic bodies too (see SolveContinuous).
	Continuous = 64
}

// Per-body mass overrides and speed caps (0 = off). massOverrides bit 0 keeps
// centersOfMass authoritative, bit 1 keeps inertias authoritative.
[System.Reflect(.NonStaticFields)]
public struct BodyExtras
{
	public float additionalMass;
	public float maxLinearSpeed;
	public float maxAngularSpeed;
	public uint8 massOverrides;
	// Sleep policy; 0 thresholds mean the PhysicsSettings defaults.
	public bool disallowSleep;
	public float sleepLinearSpeed;
	public float sleepAngularSpeed;
	public float sleepTime;
	// Inverted effector mask, so the zero default accepts every layer.
	public uint32 ignoredEffectors;
	// Ticks left after the current one before a kinematic target is reached.
	public int32 targetDelay;
}

// How a body's mass is chosen. Explicit uses the mass passed to Create/SetMass
// and shares it across shapes by area * density. Density derives the total mass
// from the attached shapes (sum of area * density), Box2D-style; SetMass switches
// the body back to Explicit so a hand-picked mass is never overwritten.
public enum MassMode : uint8
{
	Explicit = 0,
	Density = 1
}

// Motion model. Static/Dynamic mirror BodyFlags.IsStatic (kept as a compatibility
// view); Kinematic bodies have infinite mass, ignore forces and contacts, and are
// moved only by velocity or by a kinematic target.
public enum BodyMotion : uint8
{
	Static = 0,
	Kinematic = 1,
	Dynamic = 2
}

public struct BodyTransform
{
	public Vector2D position;
	public float rotation;

	public this(Vector2D position, float rotation)
	{
		this.position = position;
		this.rotation = rotation;
	}
}

// Structure of Arrays body storage. Slots are indexed by BodyId.index and reused
// through a free list, so the simulation data stays contiguous and cache friendly.
// Collider shapes live in ShapeStorage and are linked per body through an
// intrusive shape list; this class owns the compound mass, damping, force and
// AABB state derived from them.
public class BodyStorage
{
	public ShapeStorage shapes;

	public List<Vector2D> positions = new .() ~ delete _;
	public List<Vector2D> prevPositions = new .() ~ delete _;
	public List<Vector2D> velocities = new .() ~ delete _;
	public List<float> rotations = new .() ~ delete _;
	public List<float> prevRotations = new .() ~ delete _;
	public List<float> angularVelocities = new .() ~ delete _;
	public List<float> masses = new .() ~ delete _;
	public List<float> invMasses = new .() ~ delete _;
	public List<float> inertias = new .() ~ delete _;
	public List<float> invInertias = new .() ~ delete _;
	public List<Vector2D> centersOfMass = new .() ~ delete _;
	public List<float> gravityScales = new .() ~ delete _;
	public List<float> linearDampings = new .() ~ delete _;
	public List<float> angularDampings = new .() ~ delete _;
	public List<BodyExtras> extras = new .() ~ delete _;
	public List<Vector2D> forces = new .() ~ delete _;
	public List<float> torques = new .() ~ delete _;
	public List<float> sleepTimers = new .() ~ delete _;
	public List<AABB> bodyAABBs = new .() ~ delete _;
	public List<BodyFlags> flags = new .() ~ delete _;
	public List<MassMode> massModes = new .() ~ delete _;
	public List<BodyMotion> motions = new .() ~ delete _;
	public List<bool> hasTargets = new .() ~ delete _;
	public List<Vector2D> targetPositions = new .() ~ delete _;
	public List<float> targetRotations = new .() ~ delete _;
	public List<ColliderType> colliderTypes = new .() ~ delete _;
	public List<uint32> generations = new .() ~ delete _;
	// World-scoped never-reused token per slot (valid while active).
	public List<uint32> tokens = new .() ~ delete _;
	public List<bool> active = new .() ~ delete _;

	// Head of the per-body intrusive joint list maintained by JointStorage
	// (-1 when the body has no joints). JointStorage walks this list for
	// collideConnected broadphase rejection and for sleep-island joint edges.
	public List<int> firstJointIndices = new .() ~ delete _;

	// Interpolation snapshots: backBuffer is the previous step, frontBuffer is the current step.
	public List<BodyTransform> frontBuffer = new .() ~ delete _;
	public List<BodyTransform> backBuffer = new .() ~ delete _;
	// Spawned or teleported since the last publish: that step must not interpolate.
	// Render data like the buffers: snapshotted, never hashed.
	public List<bool> teleported = new .() ~ delete _;

	public List<int> freeSlots = new .() ~ delete _;

	public this(ShapeStorage shapes)
	{
		this.shapes = shapes;
	}

	// Set by Create, cleared by Step; RefreshContacts refuses while true. Not snapshotted.
	public bool hasNewBodies;

	public BodyId Create(Vector2D position, float mass, bool isStatic, float gravityScale, bool freezeRotation, bool computeMassFromDensity = false)
	{
		int index = AllocateSlot();
		hasNewBodies = true;

		shapes.RemoveShapesOfBody(index);

		active[index] = true;
		positions[index] = position;
		prevPositions[index] = position;
		velocities[index] = .Zero;
		rotations[index] = 0.0f;
		prevRotations[index] = 0.0f;
		angularVelocities[index] = 0.0f;
		masses[index] = mass;
		invMasses[index] = 1.0f;
		inertias[index] = 0.0f;
		invInertias[index] = 0.0f;
		centersOfMass[index] = .Zero;
		gravityScales[index] = gravityScale;
		linearDampings[index] = 0.0f;
		angularDampings[index] = PhysicsSettings.DefaultAngularDamping;
		extras[index] = .();
		forces[index] = .Zero;
		torques[index] = 0.0f;
		sleepTimers[index] = 0.0f;
		bodyAABBs[index] = .(position, position);
		flags[index] = isStatic ? BodyFlags.IsStatic : BodyFlags.None;
		if (freezeRotation)
			flags[index] = flags[index] | BodyFlags.FreezeRotation;
		massModes[index] = computeMassFromDensity ? .Density : .Explicit;
		motions[index] = isStatic ? .Static : .Dynamic;
		hasTargets[index] = false;
		targetPositions[index] = position;
		targetRotations[index] = 0.0f;
		colliderTypes[index] = .None;
		firstJointIndices[index] = -1;
		frontBuffer[index] = .(position, 0.0f);
		backBuffer[index] = .(position, 0.0f);
		teleported[index] = true;

		RecalculateMassData(index);
		return .((uint32)index, generations[index]);
	}

	public void Destroy(BodyId id)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		shapes.RemoveShapesOfBody(index);
		colliderTypes[index] = .None;
		firstJointIndices[index] = -1;
		active[index] = false;
		generations[index]++;
		if (generations[index] == 0)
			generations[index] = 1;
		freeSlots.Add(index);
	}

	// Legacy single-shape API: replaces every shape on the body with one circle.
	public void SetCircleShape(BodyId id, CircleShape shape, float density = 1.0f)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		shapes.RemoveShapesOfBody(index);
		shapes.AddCircle(index, shape, CollisionFilter.Default, density);
		AfterShapesChanged(index);
	}

	// Legacy single-shape API: replaces every shape on the body with one box.
	public void SetBoxShape(BodyId id, BoxShape shape, float density = 1.0f)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		shapes.RemoveShapesOfBody(index);
		shapes.AddBox(index, shape, CollisionFilter.Default, density);
		AfterShapesChanged(index);
	}

	public ShapeId AddCircleShape(BodyId id, CircleShape shape, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return ShapeId.Invalid;

		ShapeId shapeId = shapes.AddCircle(index, shape, filter, density);
		AfterShapesChanged(index);
		return shapeId;
	}

	public ShapeId AddBoxShape(BodyId id, BoxShape shape, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return ShapeId.Invalid;

		ShapeId shapeId = shapes.AddBox(index, shape, filter, density);
		AfterShapesChanged(index);
		return shapeId;
	}

	public ShapeId AddCapsuleShape(BodyId id, CapsuleShape shape, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return ShapeId.Invalid;

		ShapeId shapeId = shapes.AddCapsule(index, shape, filter, density);
		AfterShapesChanged(index);
		return shapeId;
	}

	// Adds a polygon built by PolygonShape.TryCreate/FromPoints (keeps its radius).
	public ShapeId AddPolygonShape(BodyId id, PolygonShape shape, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		int index;
		if (!TryGetIndex(id, out index) || !shape.IsValid())
			return ShapeId.Invalid;

		ShapeId shapeId = shapes.AddPolygon(index, shape, filter, density);
		AfterShapesChanged(index);
		return shapeId;
	}

	// Validates the vertex list first; invalid polygons (too few/many vertices,
	// non-convex, collinear, duplicated) leave the body untouched.
	public ShapeId AddPolygonShape(BodyId id, Span<Vector2D> vertices, float restitution = 0.5f, float friction = 0.4f, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return ShapeId.Invalid;

		PolygonShape shape;
		if (!PolygonShape.TryCreate(vertices, out shape, restitution, friction))
			return ShapeId.Invalid;

		ShapeId shapeId = shapes.AddPolygon(index, shape, filter, density);
		AfterShapesChanged(index);
		return shapeId;
	}

	public ShapeId AddSegmentShape(BodyId id, SegmentShape shape, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return ShapeId.Invalid;

		ShapeId shapeId = shapes.AddSegment(index, shape, filter, density);
		AfterShapesChanged(index);
		return shapeId;
	}

	public ShapeId AddChainShape(BodyId id, Span<Vector2D> vertices, bool loop = false, float restitution = 0.5f, float friction = 0.4f, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f, bool isTwoSided = false)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return ShapeId.Invalid;

		ShapeId shapeId = shapes.AddChain(index, vertices, loop, restitution, friction, filter, density, isTwoSided);
		if (!shapeId.IsValid)
			return ShapeId.Invalid;

		AfterShapesChanged(index);
		return shapeId;
	}

	// Adds a collider described by desc, centred at `centre` and rotated by
	// localAngle about that centre (body-local frame). Local rotation is baked
	// into the stored geometry; a rotated box is stored as a 4-vertex polygon.
	public ShapeId AddCollider(BodyId id, ColliderDesc desc, Vector2D centre, ColliderSettings settings, float localAngle)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return ShapeId.Invalid;

		float c = PhysicsMath.Cos(localAngle);
		float s = PhysicsMath.Sin(localAngle);
		bool rotated = localAngle != 0.0f;

		ShapeId shapeId = ShapeId.Invalid;
		switch (desc.type)
		{
		case .Circle:
			shapeId = shapes.AddCircle(index, CircleShape(desc.radius, settings.restitution, settings.friction, centre), settings.filter, settings.density);
		case .Box:
			if (!rotated)
				shapeId = shapes.AddBox(index, BoxShape(desc.halfExtents.x * 2.0f, desc.halfExtents.y * 2.0f, settings.restitution, settings.friction, centre), settings.filter, settings.density);
			else
			{
				Vector2D[4] corners = .(.(-desc.halfExtents.x, -desc.halfExtents.y), .(desc.halfExtents.x, -desc.halfExtents.y), .(desc.halfExtents.x, desc.halfExtents.y), .(-desc.halfExtents.x, desc.halfExtents.y));
				for (int i = 0; i < 4; i++)
					corners[i] = centre + .(corners[i].x * c - corners[i].y * s, corners[i].x * s + corners[i].y * c);
				PolygonShape poly;
				if (PolygonShape.TryCreate(corners, out poly, settings.restitution, settings.friction))
					shapeId = shapes.AddPolygon(index, poly, settings.filter, settings.density);
			}
		case .Capsule:
			{
				float h = desc.halfLength;
				Vector2D a = centre + .(-h * c, -h * s);
				Vector2D b = centre + .(h * c, h * s);
				shapeId = shapes.AddCapsule(index, CapsuleShape(a, b, desc.radius, settings.restitution, settings.friction), settings.filter, settings.density);
			}
		case .Polygon:
			{
				Vector2D[PolygonShape.MaxVertices] pts = default;
				for (int i = 0; i < desc.vertexCount; i++)
				{
					Vector2D v = desc.vertices[i];
					pts[i] = centre + .(v.x * c - v.y * s, v.x * s + v.y * c);
				}
				PolygonShape poly;
				if (PolygonShape.TryCreate(Span<Vector2D>(&pts[0], desc.vertexCount), out poly, settings.restitution, settings.friction))
					shapeId = shapes.AddPolygon(index, poly, settings.filter, settings.density);
			}
		default:
		}

		if (!shapeId.IsValid)
			return ShapeId.Invalid;

		int metaIndex;
		if (shapes.TryGetMeta(shapeId, out metaIndex))
			shapes.metas[metaIndex].localRotation = localAngle;
		AfterShapesChanged(index);
		return shapeId;
	}

	public ShapeId GetColliderShape(BodyId id, int colliderIndex)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return ShapeId.Invalid;
		return shapes.FindCollider(index, colliderIndex);
	}

	public bool RemoveShape(ShapeId shapeId)
	{
		int metaIndex;
		if (!shapes.TryGetMeta(shapeId, out metaIndex))
			return false;

		int bodyIndex = shapes.metas[metaIndex].bodyIndex;
		if (bodyIndex < 0 || bodyIndex >= active.Count || !active[bodyIndex])
			return false;

		if (!shapes.RemoveShape(shapeId))
			return false;

		AfterShapesChanged(bodyIndex);
		return true;
	}

	public bool RemoveShape(BodyId bodyId, ShapeId shapeId)
	{
		int bodyIndex;
		if (!TryGetIndex(bodyId, out bodyIndex))
			return false;

		int metaIndex;
		if (!shapes.TryGetMeta(shapeId, out metaIndex))
			return false;
		if (shapes.metas[metaIndex].bodyIndex != bodyIndex)
			return false;

		return RemoveShape(shapeId);
	}

	public bool IsShapeValid(ShapeId shapeId)
	{
		return shapes.IsShapeValid(shapeId);
	}

	// Sensor shapes generate overlap events but are skipped by the solver.
	public bool SetShapeSensor(ShapeId shapeId, bool isSensor) => ApplyShapeSetting(shapeId, .Sensor, 0.0f, default, isSensor, .Average);
	public bool SetShapeFriction(ShapeId shapeId, float value) => ApplyShapeSetting(shapeId, .Friction, value, default, false, .Average);
	public bool SetShapeRestitution(ShapeId shapeId, float value) => ApplyShapeSetting(shapeId, .Restitution, value, default, false, .Average);
	public bool SetShapeCollisionFilter(ShapeId shapeId, CollisionFilter filter) => ApplyShapeSetting(shapeId, .Filter, 0.0f, filter, false, .Average);
	public bool SetShapeFrictionCombine(ShapeId shapeId, CombineRule rule) => ApplyShapeSetting(shapeId, .FrictionCombine, 0.0f, default, false, rule);
	public bool SetShapeRestitutionCombine(ShapeId shapeId, CombineRule rule) => ApplyShapeSetting(shapeId, .RestitutionCombine, 0.0f, default, false, rule);

	// Per-body variants set every collider of the body. All-or-nothing on validity
	// (the value is checked on the first collider); a body with no colliders or a
	// stale id returns false.
	public bool SetBodyFriction(BodyId id, float value) => ApplyBodySetting(id, .Friction, value, default, false, .Average);
	public bool SetBodyRestitution(BodyId id, float value) => ApplyBodySetting(id, .Restitution, value, default, false, .Average);
	public bool SetBodyCollisionFilter(BodyId id, CollisionFilter filter) => ApplyBodySetting(id, .Filter, 0.0f, filter, false, .Average);
	public bool SetBodySensor(BodyId id, bool isSensor) => ApplyBodySetting(id, .Sensor, 0.0f, default, isSensor, .Average);
	public bool SetBodyFrictionCombine(BodyId id, CombineRule rule) => ApplyBodySetting(id, .FrictionCombine, 0.0f, default, false, rule);
	public bool SetBodyRestitutionCombine(BodyId id, CombineRule rule) => ApplyBodySetting(id, .RestitutionCombine, 0.0f, default, false, rule);

	private enum ShapeProp { Friction, Restitution, Filter, Sensor, FrictionCombine, RestitutionCombine }

	// Pairs are rebuilt from storage every step, so a changed value only needs
	// the owner awake; a same-value call touches nothing (sleep state, timers).
	private bool ApplyShapeSetting(ShapeId shapeId, ShapeProp prop, float f, CollisionFilter filter, bool flag, CombineRule rule)
	{
		int metaIndex;
		if (!shapes.TryGetMeta(shapeId, out metaIndex))
			return false;
		int bodyIndex = shapes.metas[metaIndex].bodyIndex;

		bool changed;
		bool ok;
		switch (prop)
		{
		case .Friction: ok = shapes.SetFriction(shapeId, f, out changed);
		case .Restitution: ok = shapes.SetRestitution(shapeId, f, out changed);
		case .Filter: ok = shapes.SetFilter(shapeId, filter, out changed);
		case .Sensor: ok = shapes.SetSensor(shapeId, flag, out changed);
		case .FrictionCombine: ok = shapes.SetFrictionCombine(shapeId, rule, out changed);
		case .RestitutionCombine: ok = shapes.SetRestitutionCombine(shapeId, rule, out changed);
		}
		if (ok && changed && bodyIndex >= 0 && bodyIndex < active.Count && active[bodyIndex])
			WakeBody(bodyIndex);
		return ok;
	}

	private bool ApplyBodySetting(BodyId id, ShapeProp prop, float f, CollisionFilter filter, bool flag, CombineRule rule)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return false;

		bool any = false;
		for (int shapeIndex = shapes.GetFirstShapeIndex(index); shapeIndex >= 0; shapeIndex = shapes.GetNextShapeIndex(shapeIndex))
		{
			ShapeId shapeId = .((uint32)shapeIndex, shapes.metas[shapeIndex].generation);
			if (!ApplyShapeSetting(shapeId, prop, f, filter, flag, rule))
				return false;
			any = true;
		}
		return any;
	}

	public CombineRule GetFrictionCombine(int index)
	{
		int shapeIndex = shapes.GetFirstShapeIndex(index);
		return shapeIndex >= 0 ? shapes.metas[shapeIndex].frictionCombine : .Average;
	}

	public CombineRule GetRestitutionCombine(int index)
	{
		int shapeIndex = shapes.GetFirstShapeIndex(index);
		return shapeIndex >= 0 ? shapes.metas[shapeIndex].restitutionCombine : .Average;
	}

	public bool IsShapeSensor(ShapeId shapeId)
	{
		return shapes.IsSensor(shapeId);
	}

	public bool IsBodySensor(int index)
	{
		return shapes.IsFirstShapeSensor(index);
	}

	public int GetShapeCount(BodyId id)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return 0;
		return shapes.GetShapeCount(index);
	}

	public int GetPrimaryShapeIndex(int index)
	{
		return shapes.GetFirstShapeIndex(index);
	}

	public bool TryGetPrimaryCircle(int index, out CircleShape shape)
	{
		return shapes.TryGetCircleAt(shapes.GetFirstShapeIndex(index), out shape);
	}

	public bool TryGetPrimaryBox(int index, out BoxShape shape)
	{
		return shapes.TryGetBoxAt(shapes.GetFirstShapeIndex(index), out shape);
	}

	public bool TryGetPrimaryCapsule(int index, out CapsuleShape shape)
	{
		return shapes.TryGetCapsuleAt(shapes.GetFirstShapeIndex(index), out shape);
	}

	public bool TryGetPrimaryPolygon(int index, out PolygonShape shape)
	{
		return shapes.TryGetPolygonAt(shapes.GetFirstShapeIndex(index), out shape);
	}

	public bool TryGetPrimarySegment(int index, out SegmentShape shape)
	{
		return shapes.TryGetSegmentAt(shapes.GetFirstShapeIndex(index), out shape);
	}

	public bool TryGetPrimaryChain(int index, out ChainShape shape)
	{
		return shapes.TryGetChainAt(shapes.GetFirstShapeIndex(index), out shape);
	}

	public void SetRotation(BodyId id, float rotation)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		rotations[index] = rotation;
		prevRotations[index] = rotation;
		teleported[index] = true;
		frontBuffer[index] = .(positions[index], rotation);
		backBuffer[index] = .(positions[index], rotation);
		ResetSleepTimer(index);
	}

	public void SetPosition(BodyId id, Vector2D position)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		positions[index] = position;
		prevPositions[index] = position;
		teleported[index] = true;
		frontBuffer[index] = .(position, rotations[index]);
		backBuffer[index] = .(position, rotations[index]);
		ResetSleepTimer(index);
	}

	public void SetVelocity(BodyId id, Vector2D velocity)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		velocities[index] = velocity;
		ResetSleepTimer(index);
	}

	public void SetAngularVelocity(BodyId id, float angularVelocity)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		angularVelocities[index] = angularVelocity;
		ResetSleepTimer(index);
	}

	// Explicit mass assignment. This also leaves Density mode, so later shape
	// edits keep the chosen mass instead of recomputing it from area * density.
	public void SetMass(BodyId id, float mass)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		masses[index] = mass;
		massModes[index] = .Explicit;
		RecalculateMassData(index);
		ResetSleepTimer(index);
	}

	// Explicit mass, centre of mass (body-local) and inertia (about the body
	// origin). All three stay authoritative until SetMassFromDensity.
	public void SetMassProperties(BodyId id, float mass, Vector2D centreOfMass, float inertia)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		masses[index] = mass;
		massModes[index] = .Explicit;
		centersOfMass[index] = centreOfMass;
		inertias[index] = inertia;
		extras[index].massOverrides = 3;
		RecalculateMassData(index);
		ResetSleepTimer(index);
	}

	public void SetCentreOfMass(BodyId id, Vector2D centreOfMass)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		centersOfMass[index] = centreOfMass;
		extras[index].massOverrides |= 1;
		RecalculateMassData(index);
		ResetSleepTimer(index);
	}

	// Extra mass added on top of the shape/explicit mass (a point mass at the
	// centre of mass); it never changes the base mass property.
	public void SetAdditionalMass(BodyId id, float additionalMass)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		extras[index].additionalMass = Math.Max(0.0f, additionalMass);
		RecalculateMassData(index);
		ResetSleepTimer(index);
	}

	public void SetSpeedLimits(BodyId id, float maxLinearSpeed, float maxAngularSpeed)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		extras[index].maxLinearSpeed = Math.Max(0.0f, maxLinearSpeed);
		extras[index].maxAngularSpeed = Math.Max(0.0f, maxAngularSpeed);
		ResetSleepTimer(index);
	}

	// Same value = no-op. Disallowing sleep wakes a sleeping body (it can never rest again).
	public void SetAllowSleep(BodyId id, bool allowSleep)
	{
		int index;
		if (!TryGetIndex(id, out index) || extras[index].disallowSleep == !allowSleep)
			return;

		extras[index].disallowSleep = !allowSleep;
		if (!allowSleep)
			WakeBody(index);
	}

	// Invalid (negative/NaN) values are ignored per field; 0 restores the default. Never wakes.
	public void SetSleepThresholds(BodyId id, float linearSpeed, float angularSpeed, float timeToSleep)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		if (linearSpeed >= 0.0f)
			extras[index].sleepLinearSpeed = linearSpeed;
		if (angularSpeed >= 0.0f)
			extras[index].sleepAngularSpeed = angularSpeed;
		if (timeToSleep >= 0.0f)
			extras[index].sleepTime = timeToSleep;
	}

	public void SetPositionLocks(BodyId id, bool lockX, bool lockY)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		BodyFlags value = (BodyFlags)((uint8)flags[index] & ~(uint8)(BodyFlags.LockX | BodyFlags.LockY));
		if (lockX)
			value = value | .LockX;
		if (lockY)
			value = value | .LockY;
		flags[index] = value;
		ResetSleepTimer(index);
	}

	public bool TryGetExtras(BodyId id, out BodyExtras value)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			value = .();
			return false;
		}
		value = extras[index];
		return true;
	}

	// Velocity of the body point at a world position (rotation pivots on the body origin).
	public bool TryGetVelocityAtPoint(BodyId id, Vector2D worldPoint, out Vector2D velocity)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			velocity = .Zero;
			return false;
		}
		velocity = velocities[index] + Vector2D.Cross(angularVelocities[index], worldPoint - positions[index]);
		return true;
	}

	// Caps a velocity pair; called from both integration passes (no allocation).
	public static void ClampSpeeds(BodyExtras limits, ref Vector2D velocity, ref float angularVelocity)
	{
		if (limits.maxLinearSpeed > 0.0f && velocity.LengthSquared > limits.maxLinearSpeed * limits.maxLinearSpeed)
			velocity = velocity * (limits.maxLinearSpeed / Math.Sqrt(velocity.LengthSquared));
		if (limits.maxAngularSpeed > 0.0f)
			angularVelocity = Math.Clamp(angularVelocity, -limits.maxAngularSpeed, limits.maxAngularSpeed);
	}

	// Switches the body to Density mode and recomputes its mass, centroid and
	// inertia from the attached shapes' area * density.
	public void SetMassFromDensity(BodyId id)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		massModes[index] = .Density;
		extras[index].massOverrides = 0;
		RecalculateMassData(index);
		ResetSleepTimer(index);
	}

	public bool TryGetMassMode(BodyId id, out MassMode mode)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			mode = .Explicit;
			return false;
		}
		mode = massModes[index];
		return true;
	}

	// Per-shape density changes the body's mass properties in both modes: it
	// re-weights an explicit mass, and re-derives a Density-mode mass.
	public bool SetShapeDensity(ShapeId shapeId, float density)
	{
		int metaIndex;
		if (!shapes.TryGetMeta(shapeId, out metaIndex))
			return false;

		int bodyIndex = shapes.metas[metaIndex].bodyIndex;
		if (bodyIndex < 0 || bodyIndex >= active.Count || !active[bodyIndex])
			return false;

		if (!shapes.SetDensity(shapeId, density))
			return false;

		RecalculateMassData(bodyIndex);
		ResetSleepTimer(bodyIndex);
		return true;
	}

	public bool TryGetShapeDensity(ShapeId shapeId, out float density)
	{
		return shapes.TryGetDensity(shapeId, out density);
	}

	public void SetGravityScale(BodyId id, float gravityScale)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		gravityScales[index] = gravityScale;
		ResetSleepTimer(index);
	}

	public void SetLinearDamping(BodyId id, float damping)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		linearDampings[index] = Math.Max(0.0f, damping);
		ResetSleepTimer(index);
	}

	public void SetAngularDamping(BodyId id, float damping)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		angularDampings[index] = Math.Max(0.0f, damping);
		ResetSleepTimer(index);
	}

	public bool TryGetLinearDamping(BodyId id, out float damping)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			damping = 0.0f;
			return false;
		}

		damping = linearDampings[index];
		return true;
	}

	public bool TryGetAngularDamping(BodyId id, out float damping)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			damping = 0.0f;
			return false;
		}

		damping = angularDampings[index];
		return true;
	}

	// Force/torque accumulators are consumed and cleared by the next Step().
	public void ApplyForce(BodyId id, Vector2D force)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;
		if (flags[index].HasFlag(.IsStatic) || motions[index] == .Kinematic)
			return;

		forces[index] += force;
		ResetSleepTimer(index);
	}

	public void ApplyTorque(BodyId id, float torque)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;
		if (flags[index].HasFlag(.IsStatic) || motions[index] == .Kinematic)
			return;

		torques[index] += torque;
		ResetSleepTimer(index);
	}

	public void ApplyForceAtPoint(BodyId id, Vector2D force, Vector2D worldPoint)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;
		if (flags[index].HasFlag(.IsStatic) || motions[index] == .Kinematic)
			return;

		Vector2D lever = worldPoint - positions[index];
		forces[index] += force;
		torques[index] += Vector2D.Cross(lever, force);
		ResetSleepTimer(index);
	}

	public void ClearForces(BodyId id)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		forces[index] = .Zero;
		torques[index] = 0.0f;
	}

	// Instant velocity changes, applied through invMass/invInertia so the
	// resulting state is independent of how the body's mass was configured.
	public void ApplyImpulse(BodyId id, Vector2D impulse)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;
		if (flags[index].HasFlag(.IsStatic) || motions[index] == .Kinematic)
			return;

		velocities[index] += impulse * invMasses[index];
		ResetSleepTimer(index);
	}

	// Same lever convention as ApplyForceAtPoint: rotation pivots on the body origin.
	public void ApplyImpulseAtPoint(BodyId id, Vector2D impulse, Vector2D worldPoint)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;
		if (flags[index].HasFlag(.IsStatic) || motions[index] == .Kinematic)
			return;

		ResetSleepTimer(index);
		velocities[index] += impulse * invMasses[index];
		angularVelocities[index] += Vector2D.Cross(worldPoint - positions[index], impulse) * invInertias[index];
	}

	public void ApplyAngularImpulse(BodyId id, float angularImpulse)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;
		if (flags[index].HasFlag(.IsStatic) || motions[index] == .Kinematic)
			return;

		angularVelocities[index] += angularImpulse * invInertias[index];
		ResetSleepTimer(index);
	}

	// Waking clears the sleeping flag and the rest timer. Every external mutation
	// that can change a body's motion routes through ResetSleepTimer, which is
	// what makes commands wake sleeping bodies.
	public void WakeBody(BodyId id)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;
		WakeBody(index);
	}

	public void WakeBody(int index)
	{
		if (index < 0 || index >= generations.Count)
			return;

		if (flags[index].HasFlag(.IsSleeping))
		{
			flags[index] = (BodyFlags)((uint8)flags[index] & ~(uint8)BodyFlags.IsSleeping);

			// Freezing kept the body on its last position; make the interpolation
			// pair match so waking never produces a visible snap.
			prevPositions[index] = positions[index];
			prevRotations[index] = rotations[index];
		}

		sleepTimers[index] = 0.0f;
	}

	// Puts a dynamic body to sleep: the body keeps its transform but stops
	// integrating, and its velocity/force accumulators are cleared so waking is
	// always a cold start.
	public void SleepBody(int index)
	{
		if (index < 0 || index >= generations.Count || !active[index])
			return;
		if (flags[index].HasFlag(.IsStatic) || motions[index] == .Kinematic)
			return;

		flags[index] = (BodyFlags)((uint8)flags[index] | (uint8)BodyFlags.IsSleeping);
		velocities[index] = .Zero;
		angularVelocities[index] = 0.0f;
		forces[index] = .Zero;
		torques[index] = 0.0f;
		prevPositions[index] = positions[index];
		prevRotations[index] = rotations[index];
	}

	// A sleeping body is frozen, so contacts treat it as immovable: an awake
	// neighbour must not sink into it or leak impulse into its stored velocity.
	public float SolverInvMass(int index)
	{
		return flags[index].HasFlag(.IsSleeping) ? 0.0f : invMasses[index];
	}

	public float SolverInvInertia(int index)
	{
		return flags[index].HasFlag(.IsSleeping) ? 0.0f : invInertias[index];
	}

	public bool IsSleeping(int index)
	{
		return index >= 0 && index < flags.Count
			&& active[index]
			&& flags[index].HasFlag(.IsSleeping);
	}

	public bool IsSleeping(BodyId id)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return false;
		return flags[index].HasFlag(.IsSleeping);
	}

	public bool TryGetSleepTimer(BodyId id, out float seconds)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			seconds = 0.0f;
			return false;
		}

		seconds = sleepTimers[index];
		return true;
	}

	// Accumulates rest time for one body. Island-level sleep in
	// PhysicsWorld.SleepIslands() is the only place that calls SleepBody, so an
	// entire contact island transitions at the same tick instead of one body
	// sleeping early and being re-woken by its still-awake neighbours.
	// Evaluated after the solver so the final velocity of the tick decides, not
	// the pre-collision integrated velocity.
	public void UpdateSleepTimer(int index, float deltaTime,
		float defaultLinear = PhysicsSettings.LinearSleepTolerance, float defaultAngular = PhysicsSettings.AngularSleepTolerance)
	{
		if (index < 0 || index >= generations.Count || !active[index])
			return;
		if (flags[index].HasFlag(.IsStatic) || motions[index] == .Kinematic || flags[index].HasFlag(.IsSleeping))
			return;

		BodyExtras extra = extras[index];
		float linearTolerance = extra.sleepLinearSpeed > 0.0f ? extra.sleepLinearSpeed : defaultLinear;
		float angularTolerance = extra.sleepAngularSpeed > 0.0f ? extra.sleepAngularSpeed : defaultAngular;
		bool isResting = velocities[index].LengthSquared <= linearTolerance * linearTolerance
			&& Math.Abs(angularVelocities[index]) <= angularTolerance;

		if (isResting)
		{
			sleepTimers[index] += deltaTime;
			return;
		}

		// Bleed the timer instead of erasing it: a single noisy contact tick no
		// longer throws away all the accumulated rest, while sustained motion still
		// drains it to zero. This lets a body that is visibly still but stuck in a
		// low-amplitude contact churn settle instead of resetting forever.
		float timer = sleepTimers[index] - deltaTime * PhysicsSettings.SleepTimerDecay;
		sleepTimers[index] = timer > 0.0f ? timer : 0.0f;
	}

	public void ResetSleepTimer(int index)
	{
		WakeBody(index);
	}

	public void SetStatic(BodyId id, bool isStatic)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		ApplyMotion(index, isStatic ? .Static : .Dynamic);
	}

	// Tallow-style transition: same type is a no-op; otherwise velocity, angular
	// velocity, forces, torque and the target are cleared while pose, identity,
	// shapes and joints are kept. Dynamic recomputes mass/inertia.
	public bool SetMotion(BodyId id, BodyMotion motion)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return false;
		ApplyMotion(index, motion);
		return true;
	}

	public bool TryGetMotion(BodyId id, out BodyMotion motion)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			motion = .Static;
			return false;
		}
		motion = motions[index];
		return true;
	}

	// Only kinematic bodies accept a target; it is consumed each step until reached.
	// ticks > 1 spreads the motion evenly and lands on the last one.
	public bool SetKinematicTarget(BodyId id, Vector2D position, float rotation, int32 ticks = 1)
	{
		int index;
		if (!TryGetIndex(id, out index) || motions[index] != .Kinematic)
			return false;

		hasTargets[index] = true;
		targetPositions[index] = position;
		targetRotations[index] = rotation;
		extras[index].targetDelay = Math.Clamp(ticks, 1, 1 << 20) - 1;
		WakeBody(index);
		return true;
	}

	// Step motion: same target data on a dynamic body.
	public bool SetStepTarget(BodyId id, Vector2D position, float rotation)
	{
		int index;
		if (!TryGetIndex(id, out index) || motions[index] != .Dynamic)
			return false;

		hasTargets[index] = true;
		targetPositions[index] = position;
		targetRotations[index] = rotation;
		extras[index].targetDelay = 0;
		WakeBody(index);
		return true;
	}

	private void ApplyMotion(int index, BodyMotion motion)
	{
		if (motions[index] == motion)
			return;

		motions[index] = motion;
		SetFlags(index, motion == .Static, flags[index].HasFlag(.FreezeRotation));
		velocities[index] = .Zero;
		angularVelocities[index] = 0.0f;
		forces[index] = .Zero;
		torques[index] = 0.0f;
		hasTargets[index] = false;
		RecalculateMassData(index);
		ResetSleepTimer(index);
	}

	public void SetFreezeRotation(BodyId id, bool freezeRotation)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		SetFlags(index, flags[index].HasFlag(.IsStatic), freezeRotation);
		RecalculateMassData(index);
		ResetSleepTimer(index);
	}

	public bool IsValid(BodyId id)
	{
		int index;
		return TryGetIndex(id, out index);
	}

	public bool TryGetPosition(BodyId id, out Vector2D position)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			position = .Zero;
			return false;
		}

		position = positions[index];
		return true;
	}

	public bool TryGetRotation(BodyId id, out float rotation)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			rotation = 0.0f;
			return false;
		}

		rotation = rotations[index];
		return true;
	}

	public bool TryGetVelocity(BodyId id, out Vector2D velocity)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			velocity = .Zero;
			return false;
		}

		velocity = velocities[index];
		return true;
	}

	public bool TryGetAngularVelocity(BodyId id, out float angularVelocity)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			angularVelocity = 0.0f;
			return false;
		}

		angularVelocity = angularVelocities[index];
		return true;
	}

	public bool TryGetMass(BodyId id, out float mass)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			mass = 0.0f;
			return false;
		}

		mass = masses[index];
		return true;
	}

	public bool TryGetInertia(BodyId id, out float inertia)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			inertia = 0.0f;
			return false;
		}

		inertia = inertias[index];
		return true;
	}

	public bool TryGetCenterOfMass(BodyId id, out Vector2D centerOfMass)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			centerOfMass = .Zero;
			return false;
		}

		centerOfMass = centersOfMass[index];
		return true;
	}

	public bool TryGetGravityScale(BodyId id, out float gravityScale)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			gravityScale = 0.0f;
			return false;
		}

		gravityScale = gravityScales[index];
		return true;
	}

	public bool IsStatic(BodyId id)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return false;
		return flags[index].HasFlag(.IsStatic);
	}

	public bool IsRotationFrozen(BodyId id)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return false;
		return flags[index].HasFlag(.FreezeRotation);
	}

	public bool TryGetIndex(BodyId id, out int index)
	{
		index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= generations.Count)
			return false;
		if (!active[index] || generations[index] != id.generation)
			return false;
		return true;
	}

	public BodyId GetId(int index)
	{
		return .((uint32)index, generations[index]);
	}

	public bool TryGetRenderTransform(BodyId id, float alpha, out Vector2D outPos, out float outRotation)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			outPos = .Zero;
			outRotation = 0.0f;
			return false;
		}

		BodyTransform previous = backBuffer[index];
		BodyTransform current = frontBuffer[index];
		// Endpoints are returned as stored: a + (b - a) * 1 need not equal b.
		if (alpha >= 1.0f)
		{
			outPos = current.position;
			outRotation = current.rotation;
		}
		else
		{
			float t = alpha > 0.0f ? alpha : 0.0f;
			outPos = Vector2D.Lerp(previous.position, current.position, t);
			outRotation = Math.Lerp(previous.rotation, current.rotation, t);
		}
		return true;
	}

	public float GetRestitution(int index)
	{
		int shapeIndex = shapes.GetFirstShapeIndex(index);
		if (shapeIndex >= 0)
			return shapes.metas[shapeIndex].restitution;
		return 0.5f;
	}

	public float GetFriction(int index)
	{
		int shapeIndex = shapes.GetFirstShapeIndex(index);
		if (shapeIndex >= 0)
			return shapes.metas[shapeIndex].friction;
		return 0.4f;
	}

	// Broadphase-level filter: the body collides with a body-level filter derived
	// from its first shape. Per-shape filters still apply inside narrowphase;
	// this is the conservative body gate the SAP sweep uses.
	public CollisionFilter GetCollisionFilter(int index)
	{
		int shapeIndex = shapes.GetFirstShapeIndex(index);
		if (shapeIndex >= 0)
			return shapes.metas[shapeIndex].filter.Normalized;
		return CollisionFilter.Default;
	}

	// Union of every shape's world AABB. Circle offsets rotate with the body, so
	// rotated bodies report the true swept position of offset colliders.
	public AABB ComputeAABB(int index)
	{
		Vector2D position = positions[index];
		AABB result = .(position, position);
		bool hasShape = false;

		for (int shapeIndex = shapes.GetFirstShapeIndex(index); shapeIndex >= 0; shapeIndex = shapes.GetNextShapeIndex(shapeIndex))
		{
			AABB shapeAABB;
			if (!shapes.TryComputeShapeAABB(shapeIndex, position, rotations[index], out shapeAABB))
				continue;

			result = hasShape ? result.Combined(shapeAABB) : shapeAABB;
			hasShape = true;
		}

		return result;
	}

	public void UpdateAABBs()
	{
		for (int i = 0; i < generations.Count; i++)
		{
			if (!active[i])
				continue;
			bodyAABBs[i] = ComputeAABB(i);
		}
	}

	// Writes the current simulation state into the back buffer and swaps it to the
	// front, leaving front = current step and back = previous step for interpolation.
	public void PublishRenderState()
	{
		for (int i = 0; i < generations.Count; i++)
		{
			if (!active[i])
				continue;
			backBuffer[i] = .(positions[i], rotations[i]);
			if (teleported[i])
			{
				// The swap below makes this the previous pose, so both ends match.
				frontBuffer[i] = backBuffer[i];
				teleported[i] = false;
			}
		}

		var previousFront = frontBuffer;
		frontBuffer = backBuffer;
		backBuffer = previousFront;
	}

	private void SetFlags(int index, bool isStatic, bool freezeRotation)
	{
		BodyFlags value = (BodyFlags)((uint8)flags[index] & (uint8)(BodyFlags.LockX | BodyFlags.LockY | BodyFlags.Continuous));
		if (isStatic)
			value = value | BodyFlags.IsStatic;
		if (freezeRotation)
			value = value | BodyFlags.FreezeRotation;
		flags[index] = value;
	}

	// Compound mass properties. In Density mode the total mass is the sum of each
	// shape's area * density; in Explicit mode it is the mass passed to Create or
	// SetMass. Either way every shape receives a share proportional to
	// area * density, the body-local centroid is the mass-weighted average of the
	// shape centroids, and inertia is taken about the body origin with the
	// parallel axis theorem: I = sum(I_cm + m * |d|^2).
	public void RecalculateMassData(int index)
	{
		bool isStatic = flags[index].HasFlag(.IsStatic);
		bool freezeRotation = flags[index].HasFlag(.FreezeRotation);
		bool densityMode = massModes[index] == .Density;

		int firstShapeIndex = shapes.GetFirstShapeIndex(index);
		float totalWeight = 0.0f;
		for (int shapeIndex = firstShapeIndex; shapeIndex >= 0; shapeIndex = shapes.GetNextShapeIndex(shapeIndex))
			totalWeight += shapes.GetShapeMassWeight(shapeIndex);

		float mass = densityMode ? totalWeight : masses[index];
		if (densityMode)
			masses[index] = mass;

		float inertia = 0.0f;
		Vector2D centerOfMass = .Zero;

		if (mass > 0.0f && totalWeight > 0.0f)
		{
			float weightedX = 0.0f;
			float weightedY = 0.0f;

			for (int shapeIndex = firstShapeIndex; shapeIndex >= 0; shapeIndex = shapes.GetNextShapeIndex(shapeIndex))
			{
				float shapeMass = mass * shapes.GetShapeMassWeight(shapeIndex) / totalWeight;
				Vector2D centroid = shapes.GetShapeCentroid(shapeIndex);

				weightedX += centroid.x * shapeMass;
				weightedY += centroid.y * shapeMass;
				inertia += shapes.GetShapeInertia(shapeIndex, shapeMass) + shapeMass * centroid.LengthSquared;
			}

			centerOfMass = .(weightedX / mass, weightedY / mass);
		}

		BodyExtras extra = extras[index];
		if (extra.additionalMass > 0.0f)
		{
			// Point mass at the centre of mass, folded into the inertia about the origin.
			Vector2D pointAt = (extra.massOverrides & 1) != 0 ? centersOfMass[index] : centerOfMass;
			inertia += extra.additionalMass * pointAt.LengthSquared;
			mass += extra.additionalMass;
		}

		if ((extra.massOverrides & 2) == 0)
			inertias[index] = inertia;
		else
			inertia = inertias[index];
		if ((extra.massOverrides & 1) == 0)
			centersOfMass[index] = centerOfMass;

		if (isStatic || motions[index] == .Kinematic || mass <= 0.0f)
		{
			invMasses[index] = 0.0f;
			invInertias[index] = 0.0f;
			return;
		}

		invMasses[index] = 1.0f / mass;

		if (freezeRotation || inertia <= 0.00001f)
		{
			invInertias[index] = 0.0f;
			return;
		}

		invInertias[index] = 1.0f / inertia;
	}

	private void AfterShapesChanged(int index)
	{
		colliderTypes[index] = shapes.GetFirstShapeType(index);
		RecalculateMassData(index);
		ResetSleepTimer(index);
	}

	// Snapshot restore: resizes every per-body SoA list to the given slot count.
	// The caller overwrites the contents afterwards from the snapshot bytes.
	public void ResizeSlotCount(int slotCount)
	{
		int count = slotCount < 0 ? 0 : slotCount;

		positions.Resize(count);
		prevPositions.Resize(count);
		velocities.Resize(count);
		rotations.Resize(count);
		prevRotations.Resize(count);
		angularVelocities.Resize(count);
		masses.Resize(count);
		invMasses.Resize(count);
		inertias.Resize(count);
		invInertias.Resize(count);
		centersOfMass.Resize(count);
		gravityScales.Resize(count);
		linearDampings.Resize(count);
		angularDampings.Resize(count);
		extras.Resize(count);
		forces.Resize(count);
		torques.Resize(count);
		sleepTimers.Resize(count);
		bodyAABBs.Resize(count);
		flags.Resize(count);
		massModes.Resize(count);
		motions.Resize(count);
		hasTargets.Resize(count);
		targetPositions.Resize(count);
		targetRotations.Resize(count);
		colliderTypes.Resize(count);
		generations.Resize(count);
		tokens.Resize(count);
		active.Resize(count);
		firstJointIndices.Resize(count);
		frontBuffer.Resize(count);
		backBuffer.Resize(count);
		teleported.Resize(count);
		shapes.EnsureBodyCapacity(count);
	}

	private int AllocateSlot()
	{
		int index;
		if (freeSlots.Count > 0)
			index = freeSlots.PopBack();
		else
			index = generations.Count;

		EnsureSlot(index);
		generations[index]++;
		if (generations[index] == 0)
			generations[index] = 1;
		tokens[index] = TokenSource.Next();
		return index;
	}

	private void EnsureSlot(int index)
	{
		while (positions.Count <= index)
		{
			positions.Add(.Zero);
			prevPositions.Add(.Zero);
			velocities.Add(.Zero);
			rotations.Add(0.0f);
			prevRotations.Add(0.0f);
			angularVelocities.Add(0.0f);
			masses.Add(1.0f);
			invMasses.Add(1.0f);
			inertias.Add(0.0f);
			invInertias.Add(0.0f);
			centersOfMass.Add(.Zero);
			gravityScales.Add(1.0f);
			linearDampings.Add(0.0f);
			angularDampings.Add(0.0f);
			extras.Add(.());
			forces.Add(.Zero);
			torques.Add(0.0f);
			sleepTimers.Add(0.0f);
			bodyAABBs.Add(.(.Zero, .Zero));
			flags.Add(.None);
			massModes.Add(.Explicit);
			motions.Add(.Dynamic);
			hasTargets.Add(false);
			targetPositions.Add(.Zero);
			targetRotations.Add(0.0f);
			colliderTypes.Add(.None);
			generations.Add(0);
			tokens.Add(0);
			active.Add(false);
			firstJointIndices.Add(-1);
			frontBuffer.Add(BodyTransform(.Zero, 0.0f));
			backBuffer.Add(BodyTransform(.Zero, 0.0f));
			teleported.Add(false);
		}

		shapes.EnsureBodyCapacity(index + 1);
	}
}


// ---------------------------------------------------------------------------
// src/Bodies/CommandQueue.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Bodies;

// Kind of mutation carried by a PhysicsCommand. Shape topology creation is not
// queued: AddCircleShape/AddBoxShape must hand back a ShapeId to the caller, so
// the plan lets them reserve that handle synchronously. Everything that only
// changes simulation state, including body destruction and shape removal, goes
// through the queue.
public enum PhysicsCommandType : uint8
{
	None = 0,
	SetPosition,
	SetRotation,
	SetVelocity,
	SetAngularVelocity,
	SetMass,
	SetGravityScale,
	SetStatic,
	SetFreezeRotation,
	SetLinearDamping,
	SetAngularDamping,
	ApplyForce,
	ApplyTorque,
	ApplyForceAtPoint,
	ApplyImpulse,
	ApplyAngularImpulse,
	ClearForces,
	WakeBody,
	DestroyBody,
	RemoveShape,
	CreateJoint,
	DestroyJoint,
	SetJointEnabled,
	SetJointBreakThresholds,
	SetJointMotor,
	SetJointLimits,
	SetJointTarget,
	WakeJoint,
	CreateRevoluteJoint,
	CreateMouseJoint,
	CreateDampedRotarySpring,
	CreateRotaryLimit,
	CreateSimpleMotor,
	CreatePrismaticJoint,
	CreateWheelJoint,
	SetJointSuspension,
	CreateWeldJoint,
	CreateFrictionJoint,
	CreateMotorJoint,
	SetJointWeldSoftness,
	SetJointFrictionLimits,
	SetJointMotorTarget,
	SetJointMotorLimits,
	CreatePulleyJoint,
	CreateGearJoint,
	CreateGrooveJoint,
	CreateRatchetJoint,
	CreateGenericJoint,
	ConfigureJoint,
	SetMassFromDensity,
	SetShapeDensity,
	SetMotion,
	SetKinematicTarget,
	SetStepTarget,
	SetMassProperties,
	SetCentreOfMass,
	SetAdditionalMass,
	SetSpeedLimits,
	SetPositionLocks,
	SleepBody,
	SetAllowSleep,
	SetSleepThresholds,
	SetPose,
	SetJointAnchors,
	SetJointAxis,
	SetJointFrames,
	ApplyImpulseAtPoint
}

// One tagged external mutation. (targetTick, sequenceId) is the deterministic
// sort key: targetTick is the first tick the command must be applied for, and
// sequenceId is assigned by the sender in lockstep/rollback code (or by the
// owning PhysicsWorld for local calls). Senders must keep the pair unique; that
// is what makes shuffled network arrival orders produce the same state.
public struct PhysicsCommand
{
	public PhysicsCommandType type;
	public uint64 targetTick;
	public uint32 sequenceId;
	public BodyId body;
	public ShapeId shape;
	public JointId joint;
	public Vector2D vector;
	public Vector2D point;
	public float scalar;
	public float scalar2;
	public bool boolValue;

	// CreateJoint carries the pre-assigned id plus the full typed definition, so
	// a lockstep peer can reproduce the joint deterministically without relying
	// on local allocation order. Revolute/Mouse use their own typed defs so every
	// command stays a fixed-size value that can be queued and replayed. The three
	// angular-only types share the compact AuxJointDef payload.
	public DistanceJointDef jointDef;
	public RevoluteJointDef revoluteDef;
	public PrismaticJointDef prismaticDef;
	public WheelJointDef wheelDef;
	public MouseJointDef mouseDef;
	public AuxJointDef auxDef;
	public WeldJointDef weldDef;
	public FrictionJointDef frictionDef;
	public MotorJointDef motorDef;
	public PulleyJointDef pulleyDef;
	public GearJointDef gearDef;
	public GrooveJointDef grooveDef;
	public RatchetJointDef ratchetDef;
	public GenericJointDef genericDef;
	public JointControls jointControls;

	public static int CompareOrder(PhysicsCommand lhs, PhysicsCommand rhs)
	{
		if (lhs.targetTick < rhs.targetTick)
			return -1;
		if (lhs.targetTick > rhs.targetTick)
			return 1;
		if (lhs.sequenceId < rhs.sequenceId)
			return -1;
		if (lhs.sequenceId > rhs.sequenceId)
			return 1;
		return 0;
	}

	public static PhysicsCommand SetPosition(BodyId body, Vector2D position, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetPosition;
		command.body = body;
		command.vector = position;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetRotation(BodyId body, float rotation, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetRotation;
		command.body = body;
		command.scalar = rotation;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	// Teleport: vector = position, scalar = rotation.
	public static PhysicsCommand SetPose(BodyId body, Vector2D position, float rotation, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetPose;
		command.body = body;
		command.vector = position;
		command.scalar = rotation;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetVelocity(BodyId body, Vector2D velocity, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetVelocity;
		command.body = body;
		command.vector = velocity;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetAngularVelocity(BodyId body, float angularVelocity, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetAngularVelocity;
		command.body = body;
		command.scalar = angularVelocity;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetMass(BodyId body, float mass, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetMass;
		command.body = body;
		command.scalar = mass;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	// vector = centre of mass, scalar = mass, scalar2 = inertia. A command with
	// boolValue false carries only the centre of mass (SetCentreOfMass).
	public static PhysicsCommand SetMassProperties(BodyId body, float mass, Vector2D centreOfMass, float inertia)
	{
		PhysicsCommand command = .();
		command.type = .SetMassProperties;
		command.body = body;
		command.scalar = mass;
		command.vector = centreOfMass;
		command.scalar2 = inertia;
		return command;
	}

	public static PhysicsCommand Simple(PhysicsCommandType type, BodyId body, float scalar, float scalar2 = 0.0f, Vector2D vector = .Zero)
	{
		PhysicsCommand command = .();
		command.type = type;
		command.body = body;
		command.scalar = scalar;
		command.scalar2 = scalar2;
		command.vector = vector;
		return command;
	}

	public static PhysicsCommand SetMassFromDensity(BodyId body, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetMassFromDensity;
		command.body = body;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetShapeDensity(ShapeId shape, float density, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetShapeDensity;
		command.shape = shape;
		command.scalar = density;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetGravityScale(BodyId body, float gravityScale, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetGravityScale;
		command.body = body;
		command.scalar = gravityScale;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetStatic(BodyId body, bool isStatic, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetStatic;
		command.body = body;
		command.boolValue = isStatic;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetMotion(BodyId body, BodyMotion motion, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetMotion;
		command.body = body;
		command.scalar = (float)(int)motion;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetKinematicTarget(BodyId body, Vector2D position, float rotation, uint64 targetTick = 0, uint32 sequenceId = 0, int32 ticks = 1)
	{
		PhysicsCommand command = .();
		command.type = .SetKinematicTarget;
		command.body = body;
		command.vector = position;
		command.scalar = rotation;
		command.scalar2 = Math.Clamp(ticks, 1, 1 << 20) - 1;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetStepTarget(BodyId body, Vector2D position, float rotation, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = SetKinematicTarget(body, position, rotation, targetTick, sequenceId);
		command.type = .SetStepTarget;
		return command;
	}

	public static PhysicsCommand SetFreezeRotation(BodyId body, bool freezeRotation, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetFreezeRotation;
		command.body = body;
		command.boolValue = freezeRotation;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetLinearDamping(BodyId body, float damping, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetLinearDamping;
		command.body = body;
		command.scalar = damping;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetAngularDamping(BodyId body, float damping, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetAngularDamping;
		command.body = body;
		command.scalar = damping;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand ApplyForce(BodyId body, Vector2D force, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .ApplyForce;
		command.body = body;
		command.vector = force;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand ApplyTorque(BodyId body, float torque, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .ApplyTorque;
		command.body = body;
		command.scalar = torque;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand ApplyForceAtPoint(BodyId body, Vector2D force, Vector2D worldPoint, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .ApplyForceAtPoint;
		command.body = body;
		command.vector = force;
		command.point = worldPoint;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand ApplyImpulse(BodyId body, Vector2D impulse, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .ApplyImpulse;
		command.body = body;
		command.vector = impulse;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand ApplyImpulseAtPoint(BodyId body, Vector2D impulse, Vector2D worldPoint, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = ApplyImpulse(body, impulse, targetTick, sequenceId);
		command.type = .ApplyImpulseAtPoint;
		command.point = worldPoint;
		return command;
	}

	public static PhysicsCommand ApplyAngularImpulse(BodyId body, float angularImpulse, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .ApplyAngularImpulse;
		command.body = body;
		command.scalar = angularImpulse;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand ClearForces(BodyId body, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .ClearForces;
		command.body = body;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand WakeBody(BodyId body, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .WakeBody;
		command.body = body;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand DestroyBody(BodyId body, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .DestroyBody;
		command.body = body;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand RemoveShape(ShapeId shape, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .RemoveShape;
		command.shape = shape;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand CreateJoint(DistanceJointDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreateJoint;
		command.joint = id;
		command.jointDef = def;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand CreateRevoluteJoint(RevoluteJointDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreateRevoluteJoint;
		command.joint = id;
		command.revoluteDef = def;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand CreateMouseJoint(MouseJointDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreateMouseJoint;
		command.joint = id;
		command.mouseDef = def;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand CreateDampedRotarySpring(DampedRotarySpringDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreateDampedRotarySpring;
		command.joint = id;
		command.auxDef = AuxJointDef.FromDampedRotarySpring(def);
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand CreateRotaryLimit(RotaryLimitDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreateRotaryLimit;
		command.joint = id;
		command.auxDef = AuxJointDef.FromRotaryLimit(def);
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand CreateSimpleMotor(SimpleMotorDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreateSimpleMotor;
		command.joint = id;
		command.auxDef = AuxJointDef.FromSimpleMotor(def);
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand CreatePrismaticJoint(PrismaticJointDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreatePrismaticJoint;
		command.joint = id;
		command.prismaticDef = def;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand CreateWheelJoint(WheelJointDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreateWheelJoint;
		command.joint = id;
		command.wheelDef = def;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand CreateWeldJoint(WeldJointDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreateWeldJoint;
		command.joint = id;
		command.weldDef = def;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand CreateFrictionJoint(FrictionJointDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreateFrictionJoint;
		command.joint = id;
		command.frictionDef = def;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand CreateMotorJoint(MotorJointDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreateMotorJoint;
		command.joint = id;
		command.motorDef = def;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand CreatePulleyJoint(PulleyJointDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreatePulleyJoint;
		command.joint = id;
		command.pulleyDef = def;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	// Gear references travel as JointIds inside the def, so a lockstep peer
	// resolves the same two joints without any local lookup.
	public static PhysicsCommand CreateGearJoint(GearJointDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreateGearJoint;
		command.joint = id;
		command.gearDef = def;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand CreateGrooveJoint(GrooveJointDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreateGrooveJoint;
		command.joint = id;
		command.grooveDef = def;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand CreateRatchetJoint(RatchetJointDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreateRatchetJoint;
		command.joint = id;
		command.ratchetDef = def;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand CreateGenericJoint(GenericJointDef def, JointId id, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .CreateGenericJoint;
		command.joint = id;
		command.genericDef = def;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	// Soft-weld tune. stiffness 0 makes the weld rigid again.
	public static PhysicsCommand ConfigureJoint(JointId joint, JointControls controls, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .ConfigureJoint;
		command.joint = joint;
		command.jointControls = controls;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetJointWeldSoftness(JointId joint, float stiffness, float damping, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetJointWeldSoftness;
		command.joint = joint;
		command.scalar = stiffness;
		command.scalar2 = damping;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	// Friction impulse caps.
	public static PhysicsCommand SetJointFrictionLimits(JointId joint, float maxForce, float maxTorque, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetJointFrictionLimits;
		command.joint = joint;
		command.scalar = maxForce;
		command.scalar2 = maxTorque;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	// Motor pose target: linearOffset in body A's local frame, angularOffset in
	// radians and the correction factor in [0, 1].
	public static PhysicsCommand SetJointMotorTarget(JointId joint, Vector2D linearOffset, float angularOffset, float correctionFactor, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetJointMotorTarget;
		command.joint = joint;
		command.vector = linearOffset;
		command.scalar = angularOffset;
		command.scalar2 = correctionFactor;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	// Motor force/torque caps.
	public static PhysicsCommand SetJointMotorLimits(JointId joint, float maxForce, float maxTorque, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetJointMotorLimits;
		command.joint = joint;
		command.scalar = maxForce;
		command.scalar2 = maxTorque;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	// Wheel suspension tune. frequency 0 makes the suspension rigid.
	public static PhysicsCommand SetJointSuspension(JointId joint, float frequency, float dampingRatio, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetJointSuspension;
		command.joint = joint;
		command.scalar = frequency;
		command.scalar2 = dampingRatio;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand DestroyJoint(JointId joint, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .DestroyJoint;
		command.joint = joint;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetJointEnabled(JointId joint, bool enabled, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetJointEnabled;
		command.joint = joint;
		command.boolValue = enabled;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetJointBreakThresholds(JointId joint, float force, float torque, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetJointBreakThresholds;
		command.joint = joint;
		command.scalar = force;
		command.scalar2 = torque;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	// Motor/limit setters are part of the shared command surface. Distance
	// joints have neither, so they only wake the connected bodies; later types
	// consume the same payload.
	public static PhysicsCommand SetJointMotor(JointId joint, bool enabled, float speed, float maxMagnitude, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetJointMotor;
		command.joint = joint;
		command.boolValue = enabled;
		command.scalar = speed;
		command.scalar2 = maxMagnitude;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetJointLimits(JointId joint, bool enabled, float lower, float upper, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetJointLimits;
		command.joint = joint;
		command.boolValue = enabled;
		command.scalar = lower;
		command.scalar2 = upper;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand SetJointTarget(JointId joint, Vector2D target, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .SetJointTarget;
		command.joint = joint;
		command.vector = target;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}

	public static PhysicsCommand WakeJoint(JointId joint, uint64 targetTick = 0, uint32 sequenceId = 0)
	{
		PhysicsCommand command = .();
		command.type = .WakeJoint;
		command.joint = joint;
		command.targetTick = targetTick;
		command.sequenceId = sequenceId;
		return command;
	}
}

// Buffers external mutations until the tick they target. At the start of
// PhysicsWorld.Step() every due command is extracted, sorted by
// (targetTick, sequenceId) with an allocation-free stable insertion sort, and
// applied before any physics runs. Both lists keep their capacity across ticks,
// so draining a steady-state queue does not touch the heap.
public class CommandQueue
{
	private List<PhysicsCommand> pending = new .() ~ delete _;
	private List<PhysicsCommand> due = new .() ~ delete _;
	private uint32 nextSequenceId = 1;

	public int Count => pending.Count;

	// Sum of the reusable list capacities, used by the zero-allocation check.
	public int GetBufferCapacity()
	{
		return pending.Capacity + due.Capacity;
	}

	public uint32 NextSequenceId()
	{
		uint32 result = nextSequenceId;
		nextSequenceId++;
		if (nextSequenceId == 0)
			nextSequenceId = 1;
		return result;
	}

	public void Enqueue(PhysicsCommand command)
	{
		pending.Add(command);
	}

	// Removes every command whose targetTick has arrived and returns them sorted.
	// The returned list is owned by the queue and stays valid only until the next
	// ExtractDue call.
	public List<PhysicsCommand> ExtractDue(uint64 tickCount)
	{
		due.Clear();

		// Compact the pending list in place: due commands move to "due", the rest
		// shift down to stay buffered for a later tick. O(n), no allocation.
		int writeIndex = 0;
		for (int readIndex = 0; readIndex < pending.Count; readIndex++)
		{
			PhysicsCommand command = pending[readIndex];
			if (command.targetTick <= tickCount)
				due.Add(command);
			else
			{
				pending[writeIndex] = command;
				writeIndex++;
			}
		}
		if (writeIndex != pending.Count)
			pending.Resize(writeIndex);

		for (int i = 1; i < due.Count; i++)
		{
			PhysicsCommand value = due[i];
			int j = i - 1;
			while (j >= 0 && PhysicsCommand.CompareOrder(due[j], value) > 0)
			{
				due[j + 1] = due[j];
				j--;
			}
			due[j + 1] = value;
		}

		return due;
	}

	// Drops solver-generated break destroys (boolValue) still waiting in the queue.
	public void RemoveJointBreaks()
	{
		for (int i = pending.Count - 1; i >= 0; i--)
		{
			if (pending[i].type == .DestroyJoint && pending[i].boolValue)
				pending.RemoveAt(i);
		}
	}

	// Drops everything except solver-generated joint breaks, which restore re-derives.
	public void RemoveHostCommands()
	{
		for (int i = pending.Count - 1; i >= 0; i--)
		{
			if (pending[i].type != .DestroyJoint || !pending[i].boolValue)
				pending.RemoveAt(i);
		}
	}

	// Independent of arrival order. Break destroys skip sequenceId: its counter is
	// not rewound by restore.
	// shortcut: typed joint definitions and controls are not hashed, only the common
	// fields; add them if peers can disagree on a joint-creation payload.
	public uint64 ComputeHash()
	{
		uint64 sum = (uint64)pending.Count;
		for (let command in pending)
		{
			uint64 hash = PhysicsMath.FnvOffsetBasis;
			hash = PhysicsMath.Fnv1aHash(hash, (uint8)command.type);
			hash = PhysicsMath.Fnv1aHash(hash, command.targetTick);
			if (command.type != .DestroyJoint || !command.boolValue)
				hash = PhysicsMath.Fnv1aHash(hash, command.sequenceId);
			hash = PhysicsMath.Fnv1aHash(hash, (uint32)command.body.index);
			hash = PhysicsMath.Fnv1aHash(hash, (uint32)command.body.generation);
			hash = PhysicsMath.Fnv1aHash(hash, (uint32)command.shape.index);
			hash = PhysicsMath.Fnv1aHash(hash, (uint32)command.shape.generation);
			hash = PhysicsMath.Fnv1aHash(hash, (uint32)command.joint.index);
			hash = PhysicsMath.Fnv1aHash(hash, (uint32)command.joint.generation);
			hash = PhysicsMath.Fnv1aHash(hash, command.vector.x);
			hash = PhysicsMath.Fnv1aHash(hash, command.vector.y);
			hash = PhysicsMath.Fnv1aHash(hash, command.point.x);
			hash = PhysicsMath.Fnv1aHash(hash, command.point.y);
			hash = PhysicsMath.Fnv1aHash(hash, command.scalar);
			hash = PhysicsMath.Fnv1aHash(hash, command.scalar2);
			hash = PhysicsMath.Fnv1aHash(hash, command.boolValue ? (uint8)1 : (uint8)0);
			sum &+= hash;
		}
		return sum;
	}

	public void Clear()
	{
		pending.Clear();
		due.Clear();
	}
}


// ---------------------------------------------------------------------------
// src/Bodies/Rigidbody.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Bodies;

// Lightweight engine-style handle to a body. It stores no simulation state; all
// data lives in the PhysicsWorld SoA storage and is reached through BodyId.
public struct Rigidbody
{
	public PhysicsWorld world;
	public BodyId id;

	public this(PhysicsWorld world, BodyId id)
	{
		this.world = world;
		this.id = id;
	}

	public bool IsValid => world != null && world.IsBodyValid(id);

	public BodyId bodyId => id;

	public Vector2D position
	{
		get
		{
			Vector2D result;
			if (world != null && world.TryGetPosition(id, out result))
				return result;
			return .Zero;
		}
		set
		{
			if (world != null)
				world.SetPosition(id, value);
		}
	}

	public float rotation
	{
		get
		{
			float result;
			if (world != null && world.TryGetRotation(id, out result))
				return result;
			return 0.0f;
		}
		set
		{
			if (world != null)
				world.SetRotation(id, value);
		}
	}

	public Vector2D velocity
	{
		get
		{
			Vector2D result;
			if (world != null && world.TryGetVelocity(id, out result))
				return result;
			return .Zero;
		}
		set
		{
			if (world != null)
				world.SetVelocity(id, value);
		}
	}

	public float angularVelocity
	{
		get
		{
			float result;
			if (world != null && world.TryGetAngularVelocity(id, out result))
				return result;
			return 0.0f;
		}
		set
		{
			if (world != null)
				world.SetAngularVelocity(id, value);
		}
	}

	public float mass
	{
		get
		{
			float result;
			if (world != null && world.TryGetMass(id, out result))
				return result;
			return 0.0f;
		}
		set
		{
			if (world != null)
				world.SetMass(id, value);
		}
	}

	// True while the body derives its total mass from the attached shapes'
	// area * density. Assigning mass (the property above) switches it off.
	public bool usesDensityMass
	{
		get
		{
			MassMode mode;
			if (world != null && world.TryGetMassMode(id, out mode))
				return mode == .Density;
			return false;
		}
	}

	// Switches the body to density-derived mass and recalculates its mass,
	// center of mass and inertia from the attached shapes.
	public void SetMassFromDensity()
	{
		if (world != null)
			world.SetMassFromDensity(id);
	}

	// Compound rotational inertia about the body origin.
	public float inertia
	{
		get
		{
			float result;
			if (world != null && world.TryGetInertia(id, out result))
				return result;
			return 0.0f;
		}
	}

	// Compound body-local center of mass.
	public Vector2D centerOfMass
	{
		get
		{
			Vector2D result;
			if (world != null && world.TryGetCenterOfMass(id, out result))
				return result;
			return .Zero;
		}
	}

	// Explicit mass, centre of mass and inertia; authoritative until SetMassFromDensity.
	public void SetMassProperties(float mass, Vector2D centreOfMass, float inertia)
	{
		if (world != null)
			world.SetMassProperties(id, mass, centreOfMass, inertia);
	}

	public void SetMass(float value)
	{
		mass = value;
	}

	public void SetCentreOfMass(Vector2D centreOfMass)
	{
		if (world != null)
			world.SetCentreOfMass(id, centreOfMass);
	}

	public void SetAdditionalMass(float additionalMass)
	{
		if (world != null)
			world.SetAdditionalMass(id, additionalMass);
	}

	public float GetInertia() => inertia;

	public void SetGravityScale(float value)
	{
		gravityScale = value;
	}

	public void SetLinearDamping(float value)
	{
		linearDamping = value;
	}

	public void SetAngularDamping(float value)
	{
		angularDamping = value;
	}

	public void SetFreezeRotation(bool value)
	{
		freezeRotation = value;
	}

	public void SetPositionLocks(bool lockX, bool lockY)
	{
		if (world != null)
			world.SetPositionLocks(id, lockX, lockY);
	}

	// 0 disables a cap (default).
	public void SetSpeedLimits(float maxLinearSpeed, float maxAngularSpeed)
	{
		if (world != null)
			world.SetSpeedLimits(id, maxLinearSpeed, maxAngularSpeed);
	}

	public Vector2D GetVelocityAtPoint(Vector2D worldPoint)
	{
		Vector2D result = .Zero;
		if (world != null)
			world.TryGetVelocityAtPoint(id, worldPoint, out result);
		return result;
	}

	public float gravityScale
	{
		get
		{
			float result;
			if (world != null && world.TryGetGravityScale(id, out result))
				return result;
			return 1.0f;
		}
		set
		{
			if (world != null)
				world.SetGravityScale(id, value);
		}
	}

	// Alias for gravityScale: this body's multiplier on the world gravity vector.
	// Zero makes the body weightless; negative values flip it.
	public float gravityMultiplier
	{
		get
		{
			return gravityScale;
		}
		set
		{
			gravityScale = value;
		}
	}

	public float linearDamping
	{
		get
		{
			float result;
			if (world != null && world.TryGetLinearDamping(id, out result))
				return result;
			return 0.0f;
		}
		set
		{
			if (world != null)
				world.SetLinearDamping(id, value);
		}
	}

	public float angularDamping
	{
		get
		{
			float result;
			if (world != null && world.TryGetAngularDamping(id, out result))
				return result;
			return 0.0f;
		}
		set
		{
			if (world != null)
				world.SetAngularDamping(id, value);
		}
	}

	public BodyMotion motion
	{
		get
		{
			BodyMotion result = .Static;
			if (world != null)
				world.TryGetMotion(id, out result);
			return result;
		}
		set
		{
			if (world != null)
				world.SetMotion(id, value);
		}
	}

	public void SetKinematicTarget(Vector2D position, float rotation, int32 ticks = 1)
	{
		if (world != null)
			world.SetKinematicTarget(id, position, rotation, ticks);
	}

	public void SetStepTarget(Vector2D position, float rotation)
	{
		if (world != null)
			world.SetStepTarget(id, position, rotation);
	}

	public bool isStatic
	{
		get => world != null && world.IsStatic(id);
		set
		{
			if (world != null)
				world.SetStatic(id, value);
		}
	}

	public bool freezeRotation
	{
		get => world != null && world.IsRotationFrozen(id);
		set
		{
			if (world != null)
				world.SetFreezeRotation(id, value);
		}
	}

	public int shapeCount => world != null ? world.GetShapeCount(id) : 0;

	public AABB GetAABB()
	{
		if (world != null)
			return world.GetBodyAABB(id);
		return .(.Zero, .Zero);
	}

	public void SetCircleShape(float radius, float restitution = 0.6f, float friction = 0.4f, Vector2D offset = .Zero, float density = 1.0f)
	{
		if (world != null)
			world.SetCircleShape(id, radius, restitution, friction, offset, density);
	}

	public void SetBoxShape(float width, float height, float restitution = 0.5f, float friction = 0.4f, Vector2D offset = .Zero, float density = 1.0f)
	{
		if (world != null)
			world.SetBoxShape(id, width, height, restitution, friction, offset, density);
	}

	public ShapeId AddCircleShape(float radius, float restitution = 0.6f, float friction = 0.4f, Vector2D offset = .Zero, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		if (world != null)
			return world.AddCircleShape(id, radius, restitution, friction, offset, filter, density);
		return ShapeId.Invalid;
	}

	public ShapeId AddBoxShape(float width, float height, float restitution = 0.5f, float friction = 0.4f, Vector2D offset = .Zero, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		if (world != null)
			return world.AddBoxShape(id, width, height, restitution, friction, offset, filter, density);
		return ShapeId.Invalid;
	}

	public ShapeId AddCapsuleShape(float halfLength, float radius, float restitution = 0.6f, float friction = 0.4f, Vector2D offset = .Zero, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		if (world != null)
			return world.AddCapsuleShape(id, halfLength, radius, restitution, friction, offset, filter, density);
		return ShapeId.Invalid;
	}

	public ShapeId AddPolygonShape(PolygonShape shape, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		if (world != null)
			return world.AddPolygonShape(id, shape, filter, density);
		return ShapeId.Invalid;
	}

	public ShapeId AddPolygonShape(Span<Vector2D> vertices, float restitution = 0.5f, float friction = 0.4f, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		if (world != null)
			return world.AddPolygonShape(id, vertices, restitution, friction, filter, density);
		return ShapeId.Invalid;
	}

	public ShapeId AddSegmentShape(Vector2D p1, Vector2D p2, float restitution = 0.5f, float friction = 0.4f, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f, bool isTwoSided = false)
	{
		if (world != null)
			return world.AddSegmentShape(id, p1, p2, restitution, friction, filter, density, isTwoSided);
		return ShapeId.Invalid;
	}

	public ShapeId AddChainShape(Span<Vector2D> vertices, bool loop = false, float restitution = 0.5f, float friction = 0.4f, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f, bool isTwoSided = false)
	{
		if (world != null)
			return world.AddChainShape(id, vertices, loop, restitution, friction, filter, density, isTwoSided);
		return ShapeId.Invalid;
	}

	public bool RemoveShape(ShapeId shapeId)
	{
		return world != null && world.RemoveShape(shapeId);
	}

	// Distance joint from this body to another body, anchored at two world points.
	public JointId AddDistanceJoint(Rigidbody other, Vector2D worldAnchorA, Vector2D worldAnchorB, float length = -1.0f, bool collideConnected = false)
	{
		if (world != null)
			return world.AddDistanceJoint(id, other.id, worldAnchorA, worldAnchorB, length, collideConnected);
		return JointId.Invalid;
	}

	// Distance joint from this body's center to a fixed world point.
	public JointId AddDistanceJointToWorld(Vector2D worldAnchor, float length = -1.0f, bool collideConnected = false)
	{
		if (world != null)
			return world.AddDistanceJoint(id, worldAnchor, length, collideConnected);
		return JointId.Invalid;
	}

	public JointId AddSpringJoint(Rigidbody other, Vector2D worldAnchorA, Vector2D worldAnchorB, float restLength, float frequency, float dampingRatio, bool collideConnected = false)
	{
		if (world != null)
			return world.AddSpringJoint(id, other.id, worldAnchorA, worldAnchorB, restLength, frequency, dampingRatio, collideConnected);
		return JointId.Invalid;
	}

	public JointId AddSpringJointToWorld(Vector2D worldAnchor, float restLength, float frequency, float dampingRatio, bool collideConnected = false)
	{
		if (world != null)
			return world.AddSpringJoint(id, worldAnchor, restLength, frequency, dampingRatio, collideConnected);
		return JointId.Invalid;
	}

	// Revolute hinge from this body to another, sharing one world anchor.
	public JointId AddRevoluteJoint(Rigidbody other, Vector2D worldAnchor, bool collideConnected = false)
	{
		if (world != null)
			return world.AddRevoluteJoint(id, other.id, worldAnchor, collideConnected);
		return JointId.Invalid;
	}

	// Revolute hinge pinned to a fixed world point.
	public JointId AddRevoluteJointToWorld(Vector2D worldAnchor, bool collideConnected = false)
	{
		if (world != null)
			return world.AddRevoluteJoint(id, worldAnchor, collideConnected);
		return JointId.Invalid;
	}

	// Slider between this body and another, sharing one world anchor.
	public JointId AddPrismaticJoint(Rigidbody other, Vector2D worldAnchor, Vector2D worldAxis, bool collideConnected = false)
	{
		if (world != null)
			return world.AddPrismaticJoint(id, other.id, worldAnchor, worldAxis, collideConnected);
		return JointId.Invalid;
	}

	// Slider pinned to a fixed world anchor.
	public JointId AddPrismaticJointToWorld(Vector2D worldAnchor, Vector2D worldAxis)
	{
		if (world != null)
			return world.AddPrismaticJoint(id, worldAnchor, worldAxis);
		return JointId.Invalid;
	}

	// Wheel joint between this body (chassis) and a wheel body.
	public JointId AddWheelJoint(Rigidbody other, Vector2D worldAnchor, Vector2D worldAxis, bool collideConnected = false)
	{
		if (world != null)
			return world.AddWheelJoint(id, other.id, worldAnchor, worldAxis, collideConnected);
		return JointId.Invalid;
	}

	// Wheel joint between this body and a fixed world anchor.
	public JointId AddWheelJointToWorld(Vector2D worldAnchor, Vector2D worldAxis)
	{
		if (world != null)
			return world.AddWheelJoint(id, worldAnchor, worldAxis);
		return JointId.Invalid;
	}

	// Rigid weld between this body and another, sharing one world anchor.
	public JointId AddWeldJoint(Rigidbody other, Vector2D worldAnchor, bool collideConnected = false)
	{
		if (world != null)
			return world.AddWeldJoint(id, other.id, worldAnchor, collideConnected);
		return JointId.Invalid;
	}

	// Rigid weld pinning this body to a fixed world point.
	public JointId AddWeldJointToWorld(Vector2D worldAnchor)
	{
		if (world != null)
			return world.AddWeldJoint(id, worldAnchor);
		return JointId.Invalid;
	}

	// Relative velocity damper between this body and another, sharing one world
	// anchor; maxForce/maxTorque cap each linear row and the angular row.
	public JointId AddFrictionJoint(Rigidbody other, Vector2D worldAnchor, float maxForce, float maxTorque, bool collideConnected = false)
	{
		if (world != null)
			return world.AddFrictionJoint(id, other.id, worldAnchor, maxForce, maxTorque, collideConnected);
		return JointId.Invalid;
	}

	// Relative velocity damper between this body and a fixed world point.
	public JointId AddFrictionJointToWorld(Vector2D worldAnchor, float maxForce, float maxTorque)
	{
		if (world != null)
			return world.AddFrictionJoint(id, worldAnchor, maxForce, maxTorque);
		return JointId.Invalid;
	}

	// Box2D-style motor joint driving the other body toward this body's origin
	// plus linearOffset (this body's local frame) and the requested relative
	// angle.
	public JointId AddMotorJoint(Rigidbody other, Vector2D linearOffset, float angularOffset, float maxForce = 1.0f, float maxTorque = 1.0f)
	{
		if (world != null)
			return world.AddMotorJoint(id, other.id, linearOffset, angularOffset, maxForce, maxTorque);
		return JointId.Invalid;
	}

	// Drag joint pulling this body towards a world target.
	public JointId AddMouseJoint(Vector2D target, float maxForce = 1000.0f, float frequency = 5.0f, float dampingRatio = 0.7f)
	{
		if (world != null)
			return world.AddMouseJoint(id, target, maxForce, frequency, dampingRatio);
		return JointId.Invalid;
	}

	// Pulley joint between this body and another. Each body anchor is pulled
	// toward its own fixed ground anchor; ratio > 1 gives the other body the
	// mechanical advantage.
	public JointId AddPulleyJoint(Rigidbody other, Vector2D groundAnchorA, Vector2D groundAnchorB,
		Vector2D worldAnchorA, Vector2D worldAnchorB, float ratio = 1.0f, bool collideConnected = false)
	{
		if (world != null)
			return world.AddPulleyJoint(id, other.id, groundAnchorA, groundAnchorB, worldAnchorA, worldAnchorB, ratio, collideConnected);
		return JointId.Invalid;
	}

	// Soft angular spring between this body and another.
	public JointId AddDampedRotarySpring(Rigidbody other, float restAngle, float frequency, float dampingRatio, bool collideConnected = false)
	{
		if (world != null)
			return world.AddDampedRotarySpring(id, other.id, restAngle, frequency, dampingRatio, collideConnected);
		return JointId.Invalid;
	}

	// Soft angular spring between this body and the fixed world orientation.
	public JointId AddDampedRotarySpringToWorld(float restAngle, float frequency, float dampingRatio)
	{
		if (world != null)
			return world.AddDampedRotarySpring(id, restAngle, frequency, dampingRatio);
		return JointId.Invalid;
	}

	// Angle-range limit between this body and another, without anchoring.
	public JointId AddRotaryLimit(Rigidbody other, float lowerAngle, float upperAngle, bool collideConnected = false)
	{
		if (world != null)
			return world.AddRotaryLimit(id, other.id, lowerAngle, upperAngle, collideConnected);
		return JointId.Invalid;
	}

	// Angle-range limit between this body and the fixed world orientation.
	public JointId AddRotaryLimitToWorld(float lowerAngle, float upperAngle)
	{
		if (world != null)
			return world.AddRotaryLimit(id, lowerAngle, upperAngle);
		return JointId.Invalid;
	}

	// Constant relative angular velocity between this body and another.
	public JointId AddSimpleMotor(Rigidbody other, float motorSpeed, float maxMotorTorque, bool collideConnected = false)
	{
		if (world != null)
			return world.AddSimpleMotor(id, other.id, motorSpeed, maxMotorTorque, collideConnected);
		return JointId.Invalid;
	}

	// Constant angular velocity of this body relative to the fixed world.
	public JointId AddSimpleMotorToWorld(float motorSpeed, float maxMotorTorque)
	{
		if (world != null)
			return world.AddSimpleMotor(id, motorSpeed, maxMotorTorque);
		return JointId.Invalid;
	}

	public bool SetShapeSensor(ShapeId shapeId, bool isSensor)
	{
		return world != null && world.SetShapeSensor(shapeId, isSensor);
	}

	public bool SetShapeFriction(ShapeId shapeId, float value) => world != null && world.SetShapeFriction(shapeId, value);

	// Sets every collider of this body.
	public bool SetFriction(float value) => world != null && world.SetBodyFriction(id, value);

	public bool SetShapeRestitution(ShapeId shapeId, float value) => world != null && world.SetShapeRestitution(shapeId, value);

	// Sets every collider of this body.
	public bool SetRestitution(float value) => world != null && world.SetBodyRestitution(id, value);

	public bool SetShapeCollisionFilter(ShapeId shapeId, CollisionFilter filter) => world != null && world.SetShapeCollisionFilter(shapeId, filter);

	// Sets every collider of this body.
	public bool SetCollisionFilter(CollisionFilter filter) => world != null && world.SetBodyCollisionFilter(id, filter);

	public bool SetShapeFrictionCombine(ShapeId shapeId, CombineRule rule) => world != null && world.SetShapeFrictionCombine(shapeId, rule);

	// Sets every collider of this body.
	public bool SetFrictionCombine(CombineRule rule) => world != null && world.SetBodyFrictionCombine(id, rule);

	public bool SetShapeRestitutionCombine(ShapeId shapeId, CombineRule rule) => world != null && world.SetShapeRestitutionCombine(shapeId, rule);

	// Sets every collider of this body.
	public bool SetRestitutionCombine(CombineRule rule) => world != null && world.SetBodyRestitutionCombine(id, rule);

	public bool SetSensor(bool isSensor) => world != null && world.SetBodySensor(id, isSensor);

	// Per-shape mass density. The change is queued and applied on the next step,
	// where the owning body's mass properties are recalculated.
	public bool SetShapeDensity(ShapeId shapeId, float density)
	{
		return world != null && world.SetShapeDensity(shapeId, density);
	}

	public bool TryGetShapeDensity(ShapeId shapeId, out float density)
	{
		if (world != null)
			return world.TryGetShapeDensity(shapeId, out density);

		density = 1.0f;
		return false;
	}

	public void ApplyForce(Vector2D force)
	{
		if (world != null)
			world.ApplyForce(id, force);
	}

	public void ApplyTorque(float torque)
	{
		if (world != null)
			world.ApplyTorque(id, torque);
	}

	public void ApplyForceAtPoint(Vector2D force, Vector2D worldPoint)
	{
		if (world != null)
			world.ApplyForceAtPoint(id, force, worldPoint);
	}

	public void ApplyImpulse(Vector2D impulse)
	{
		if (world != null)
			world.ApplyImpulse(id, impulse);
	}

	public void ApplyImpulseAtPoint(Vector2D impulse, Vector2D worldPoint)
	{
		if (world != null)
			world.ApplyImpulseAtPoint(id, impulse, worldPoint);
	}

	public void ApplyAngularImpulse(float angularImpulse)
	{
		if (world != null)
			world.ApplyAngularImpulse(id, angularImpulse);
	}

	public void Wake()
	{
		if (world != null)
			world.WakeBody(id);
	}

	public void Sleep()
	{
		if (world != null)
			world.SleepBody(id);
	}

	public void SetAllowSleep(bool allowSleep)
	{
		if (world != null)
			world.SetAllowSleep(id, allowSleep);
	}

	// 0 = default for each value.
	public void SetSleepThresholds(float linearSpeed, float angularSpeed, float timeToSleep)
	{
		if (world != null)
			world.SetSleepThresholds(id, linearSpeed, angularSpeed, timeToSleep);
	}

	public bool IsSleeping => world != null && world.IsBodySleeping(id);

	public void ClearForces()
	{
		if (world != null)
			world.ClearForces(id);
	}

	public bool TryGetRenderTransform(float alpha, out Vector2D outPos, out float outRotation)
	{
		if (world != null)
			return world.TryGetRenderTransform(id, alpha, out outPos, out outRotation);

		outPos = .Zero;
		outRotation = 0.0f;
		return false;
	}

	public bool GetInterpolatedPose(float alpha, out BodyTransform pose)
	{
		if (world != null)
			return world.GetInterpolatedPose(id, alpha, out pose);

		pose = default;
		return false;
	}

	public void Destroy()
	{
		if (world != null)
			world.DestroyBody(id);
	}
}


// ---------------------------------------------------------------------------
// src/Characters/CharacterController2D.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

// Kinematic move-and-slide for an upright capsule (+y is up), built only on
// public queries. All state is in this struct: copy it alongside the world
// snapshot to roll back. Call Move once after each Step. The caller owns the
// velocity, including gravity and jumping (zero velocity.y while grounded or on
// a ceiling hit). It is not a body; to let others see it, drive a kinematic one
// to position and put its token in bodyToken so the queries skip it.
public struct CharacterController2D
{
	private const int MaxSlides = 4;
	private const int MaxRecoveries = 8;
	private const int MaxHits = 16;
	private const float MinMove = 0.00001f;
	private static readonly Vector2D Up = .(0.0f, 1.0f);

	// Configuration.
	public float radius = 0.3f;
	public float halfLength = 0.5f;
	// Gap kept to every surface.
	public float skinWidth = 0.01f;
	// Radians from flat; steeper ground cannot be walked up or stood on.
	public float slopeLimit = PhysicsMath.Pi * 0.25f;
	// shortcut: must stay below radius; taller steps need a separate climb move.
	public float stepHeight = 0.25f;
	public float groundSnap = 0.2f;
	// Used only to share momentum with pushed dynamic bodies.
	public float mass = 80.0f;
	public uint32 mask = 0xFFFFFFFF;
	public uint32 bodyToken = 0;

	// State and outputs.
	public Vector2D position = .Zero;
	public bool grounded = false;
	public bool onWall = false;
	public bool onCeiling = false;
	public uint32 groundBody = 0;
	public Vector2D groundNormal = .Zero;
	// Pose of a kinematic ground body at the end of the last Move.
	private Vector2D groundPosition = .Zero;
	private float groundRotation = 0.0f;
	private bool riding = false;

	// Moves by velocity * deltaTime, sliding along whatever is in the way.
	// False (and no change) for non-finite input or deltaTime <= 0.
	public bool Move(PhysicsWorld world, Vector2D velocity, float deltaTime) mut
	{
		if (!(deltaTime > 0.0f && Math.Abs(velocity.x * deltaTime) <= 1e6f && Math.Abs(velocity.y * deltaTime) <= 1e6f))
			return false;

		bool wasGrounded = grounded;
		onWall = false;
		onCeiling = false;
		Carry(world);

		Vector2D side = .(velocity.x * deltaTime, 0.0f);
		Vector2D vertical = .(0.0f, velocity.y * deltaTime);
		bool rising = vertical.y > 0.0f;
		// Follow the ground without changing horizontal speed.
		if (wasGrounded && !rising && groundNormal.y > 0.0f)
			side.y = -side.x * groundNormal.x / groundNormal.y;

		uint32 pushed = 0;
		Slide(world, side, velocity, wasGrounded && !rising, false, ref pushed);
		Slide(world, vertical, velocity, false, true, ref pushed);

		if (wasGrounded && !rising)
		{
			RayHit hit;
			Vector2D normal;
			if (Cast(world, position, -Up * groundSnap, 0, out hit) && Walkable(world, hit, out normal))
				position -= Up * hit.distance;
		}

		Recover(world, wasGrounded && !rising);
		FindGround(world, rising);
		return true;
	}

	private ColliderDesc Shape(float inflate) => .Capsule(halfLength, radius + inflate);

	private float MinGroundY => PhysicsMath.Cos(slopeLimit);

	private void Carry(PhysicsWorld world) mut
	{
		BodyId id = default;
		Vector2D newPosition = .Zero;
		float newRotation = 0.0f;
		if (!riding || !world.TryGetBodyId(groundBody, out id)
			|| !world.TryGetPosition(id, out newPosition) || !world.TryGetRotation(id, out newRotation))
			return;

		Vector2D delta = newPosition + (position - groundPosition).Rotate(newRotation - groundRotation) - position;
		RayHit hit;
		// Walls still stop a rider; the platform itself must not.
		if (Cast(world, position, delta, groundBody, out hit))
			position += delta.Normalized * hit.distance;
		else
			position += delta;
	}

	private void Slide(PhysicsWorld world, Vector2D move, Vector2D velocity, bool canStep, bool isVertical, ref uint32 pushed) mut
	{
		Vector2D remaining = move;
		Vector2D previous = .Zero;
		for (int iteration = 0; iteration < MaxSlides; iteration++)
		{
			float length = remaining.Length;
			if (length <= MinMove)
				return;

			RayHit hit;
			if (!Cast(world, position, remaining, 0, out hit))
			{
				position += remaining;
				return;
			}

			position += remaining * (hit.distance / length);
			remaining = remaining * (1.0f - hit.distance / length);

			Vector2D normal = hit.normal;
			bool flat = normal.y >= MinGroundY;
			if (normal.y < -0.1f)
				onCeiling = true;
			else if (!flat)
			{
				Vector2D surface;
				bool ledge = Walkable(world, hit, out surface);
				// Landing: stay put instead of sliding off.
				if (isVertical && ledge && move.y < 0.0f)
					return;
				if (!ledge && Math.Abs(normal.y) < 0.1f)
					onWall = true;
			}
			else if (isVertical && move.y < 0.0f)
				return;

			BodyId id;
			BodyMotion motion = .Static;
			if (world.TryGetBodyId(hit.bodyToken, out id))
				world.TryGetMotion(id, out motion);
			if (motion == .Dynamic && pushed != hit.bodyToken)
			{
				pushed = hit.bodyToken;
				Push(world, id, hit, velocity);
			}

			if (!isVertical && !flat)
			{
				if (canStep && motion != .Dynamic && normal.y >= -0.1f && TryStep(world, ref remaining))
					continue;
				// A steep face blocks like a wall, so walking cannot climb it.
				if (normal.y > 0.0f && normal.x != 0.0f)
					normal = .(Math.Sign(normal.x), 0.0f);
			}

			remaining -= normal * Vector2D.Dot(remaining, normal);
			// Turning back, or into the face before this one, means a crease: stop
			// rather than bounce between faces.
			if (Vector2D.Dot(remaining, move) <= 0.0f || Vector2D.Dot(remaining, previous) < -MinMove)
				return;
			previous = normal;
		}
	}

	// Up, across, down. Succeeds only onto a walkable surface within stepHeight.
	private bool TryStep(PhysicsWorld world, ref Vector2D remaining) mut
	{
		Vector2D across = .(remaining.x, 0.0f);
		float length = Math.Abs(across.x);
		if (length <= MinMove)
			return false;

		RayHit hit;
		float lift = Cast(world, position, Up * stepHeight, 0, out hit) ? hit.distance : stepHeight;
		Vector2D raised = position + Up * lift;
		float travel = Cast(world, raised, across, 0, out hit) ? hit.distance : length;
		if (travel <= MinMove)
			return false;

		Vector2D over = raised + across * (travel / length);
		Vector2D surface = .Zero;
		float surfaceY = 0.0f;
		if (!Cast(world, over, -Up * (lift + skinWidth), 0, out hit) || !Walkable(world, hit, out surface, out surfaceY))
			return false;

		float feet = position.y - halfLength - radius - skinWidth;
		if (surfaceY - feet > stepHeight + skinWidth)
			return false;

		position = over - Up * hit.distance;
		remaining = across * (1.0f - travel / length);
		return true;
	}

	private bool Walkable(PhysicsWorld world, RayHit hit, out Vector2D surface)
	{
		float surfaceY;
		return Walkable(world, hit, out surface, out surfaceY);
	}

	// A flat enough normal, or a ledge corner low on the capsule with walkable
	// ground on top (a rounded bottom meets a step edge at a steep angle).
	private bool Walkable(PhysicsWorld world, RayHit hit, out Vector2D surface, out float surfaceY)
	{
		surface = hit.normal;
		surfaceY = hit.point.y;
		if (hit.normal.y >= MinGroundY)
			return true;
		if (hit.normal.y <= 0.0f || hit.point.y > position.y - halfLength - radius + stepHeight)
			return false;

		RayHit top = default;
		Vector2D origin = hit.point + .(-Math.Sign(hit.normal.x) * 0.01f, 0.05f);
		// Distance 0 means the ray started inside a wall.
		if (world.Raycast(origin, -Up, 0.1f, ref top, mask, bodyToken) != 1 || top.distance <= 0.0f || top.normal.y < MinGroundY)
			return false;
		surface = top.normal;
		surfaceY = origin.y - top.distance;
		return true;
	}

	// How far the capsule inflated by inflate sinks into the hit surface.
	private float Depth(RayHit hit, Vector2D at, float inflate)
	{
		float lowest = Vector2D.Dot(at, hit.normal) - halfLength * Math.Abs(hit.normal.y) - radius - inflate;
		return Vector2D.Dot(hit.point, hit.normal) - lowest;
	}

	// One-way colliders block only from their solid side, and never a capsule
	// already well inside them.
	private bool Blocks(PhysicsWorld world, RayHit hit, Vector2D at, Vector2D direction)
	{
		BodyId id;
		Vector2D solid = .Zero;
		float arcCos = 0.0f;
		if (!world.TryGetBodyId(hit.bodyToken, out id)
			|| !world.TryGetShapeOneWay(world.GetColliderShape(id, hit.colliderIndex), out solid, out arcCos))
			return true;

		return Vector2D.Dot(hit.normal, solid) >= arcCos - 0.0001f && Vector2D.Dot(direction, solid) <= 0.0f
			&& (hit.distance > 0.0f || Depth(hit, at, skinWidth) <= skinWidth * 2.0f);
	}

	// First blocking hit along delta. The cast shape carries half the skin, so a
	// capsule resting at the full gap never starts its sweep already touching.
	private bool Cast(PhysicsWorld world, Vector2D from, Vector2D delta, uint32 ignore, out RayHit result)
	{
		result = default;
		float length = delta.Length;
		if (length <= MinMove)
			return false;

		Vector2D direction = delta / length;
		RayHit[MaxHits] hits = default;
		int count = world.QueryShape(Shape(skinWidth * 0.5f), from, PhysicsMath.Pi * 0.5f, direction, length,
			.(&hits[0], MaxHits), mask, bodyToken);
		for (int i = 0; i < Math.Min(count, MaxHits); i++)
		{
			// Moving along or away from something already touched is free.
			if (hits[i].bodyToken == ignore && ignore != 0 || Vector2D.Dot(direction, hits[i].normal) >= -0.0001f)
				continue;
			// Depth is judged where the sweep starts.
			if (!Blocks(world, hits[i], from, direction))
				continue;
			result = hits[i];
			return true;
		}
		return false;
	}

	// Restores the skin gap, deepest surface first.
	private void Recover(PhysicsWorld world, bool standing) mut
	{
		for (int iteration = 0; iteration < MaxRecoveries; iteration++)
		{
			RayHit[MaxHits] hits = default;
			int count = world.QueryShape(Shape(skinWidth), position, PhysicsMath.Pi * 0.5f, .Zero, 0.0f,
				.(&hits[0], MaxHits), mask, bodyToken);
			float deepest = 0.0002f;
			int best = -1;
			for (int i = 0; i < Math.Min(count, MaxHits); i++)
			{
				float depth = Depth(hits[i], position, skinWidth);
				if (depth > deepest && Blocks(world, hits[i], position, .Zero))
				{
					deepest = depth;
					best = i;
				}
			}
			if (best < 0)
				return;

			// Straight up off walkable ground, so standing never creeps downhill, and
			// level off a steep face while standing, so pushing into it never climbs.
			Vector2D normal = hits[best].normal;
			if (normal.y >= MinGroundY)
				position += Up * (deepest / normal.y);
			else if (standing && normal.y > 0.1f && Math.Abs(normal.x) > 0.1f)
				position.x += deepest / normal.x;
			else
				position += normal * deepest;
		}
	}

	private void FindGround(PhysicsWorld world, bool rising) mut
	{
		grounded = false;
		riding = false;
		groundBody = 0;
		groundNormal = .Zero;

		RayHit hit = default;
		Vector2D surface = .Zero;
		if (rising || !Cast(world, position, -Up * (skinWidth * 2.0f), 0, out hit) || !Walkable(world, hit, out surface))
			return;

		grounded = true;
		groundBody = hit.bodyToken;
		groundNormal = surface;

		BodyId id;
		BodyMotion motion;
		if (world.TryGetBodyId(hit.bodyToken, out id) && world.TryGetMotion(id, out motion) && motion == .Kinematic)
			riding = world.TryGetPosition(id, out groundPosition) && world.TryGetRotation(id, out groundRotation);
	}

	// Perfectly inelastic share of the closing speed (reduced mass), queued like
	// any other impulse.
	private void Push(PhysicsWorld world, BodyId id, RayHit hit, Vector2D velocity)
	{
		Vector2D direction = -hit.normal;
		// Side contacts push level, so walking into a crate neither lifts nor pins it.
		if (hit.normal.y < MinGroundY && hit.normal.y > -MinGroundY)
			direction = .(Math.Sign(direction.x), 0.0f);

		float bodyMass;
		Vector2D bodyVelocity = .Zero;
		Vector2D bodyPosition = .Zero;
		if (!world.TryGetMass(id, out bodyMass) || !world.TryGetVelocityAtPoint(id, hit.point, out bodyVelocity)
			|| !world.TryGetPosition(id, out bodyPosition) || !(bodyMass > 0.0f && mass > 0.0f))
			return;

		float closing = Vector2D.Dot(velocity - bodyVelocity, direction);
		if (closing <= 0.0f)
			return;

		Vector2D impulse = direction * (closing * mass * bodyMass / (mass + bodyMass));
		world.ApplyImpulse(id, impulse);
		world.ApplyAngularImpulse(id, Vector2D.Cross(hit.point - bodyPosition, impulse));
	}
}


// ---------------------------------------------------------------------------
// src/Colliders/AABB.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Colliders;

public struct AABB
{
	public Vector2D min;
	public Vector2D max;

	public this(Vector2D min, Vector2D max)
	{
		this.min = min;
		this.max = max;
	}

	public static AABB FromCenterExtents(Vector2D center, Vector2D halfExtents)
	{
		return .(center - halfExtents, center + halfExtents);
	}

	public Vector2D Center => (min + max) * 0.5f;

	// Half-size of the box (max - min) / 2.
	public Vector2D Extents => (max - min) * 0.5f;

	public float Width => max.x - min.x;
	public float Height => max.y - min.y;
	public float Area => Width * Height;
	public float Perimeter => 2.0f * (Width + Height);

	public bool IsValid => min.x <= max.x && min.y <= max.y;

	public bool Overlaps(AABB other)
	{
		return min.x <= other.max.x && max.x >= other.min.x
			&& min.y <= other.max.y && max.y >= other.min.y;
	}

	public bool Contains(Vector2D point)
	{
		return point.x >= min.x && point.x <= max.x
			&& point.y >= min.y && point.y <= max.y;
	}

	public bool Contains(AABB other)
	{
		return other.min.x >= min.x && other.max.x <= max.x
			&& other.min.y >= min.y && other.max.y <= max.y;
	}

	public AABB Expanded(float margin)
	{
		return .(.(min.x - margin, min.y - margin), .(max.x + margin, max.y + margin));
	}

	public AABB Expanded(Vector2D margin)
	{
		return .(.(min.x - margin.x, min.y - margin.y), .(max.x + margin.x, max.y + margin.y));
	}

	public AABB Combined(AABB other)
	{
		return .(Vector2D.Min(min, other.min), Vector2D.Max(max, other.max));
	}
}


// ---------------------------------------------------------------------------
// src/Colliders/BoxShape.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Colliders;

public struct BoxShape
{
	public Vector2D halfExtents;
	public Vector2D offset;
	public float restitution;
	public float friction;

	public float Width => halfExtents.x * 2.0f;
	public float Height => halfExtents.y * 2.0f;

	public this(float width, float height, float restitution = 0.5f, float friction = 0.4f, Vector2D offset = .Zero)
	{
		this.halfExtents = .(width * 0.5f, height * 0.5f);
		this.offset = offset;
		this.restitution = restitution;
		this.friction = friction;
	}

	public Vector2D GetCenter(Vector2D bodyPosition, float rotation)
	{
		float cos = PhysicsMath.Cos(rotation);
		float sin = PhysicsMath.Sin(rotation);
		return bodyPosition + .(
			offset.x * cos - offset.y * sin,
			offset.x * sin + offset.y * cos
		);
	}

	public AABB ComputeAABB(Vector2D bodyPosition, float rotation)
	{
		Vector2D center = GetCenter(bodyPosition, rotation);

		if (Math.Abs(rotation) < 0.0001f)
			return .(center - halfExtents, center + halfExtents);

		float cos = Math.Abs(PhysicsMath.Cos(rotation));
		float sin = Math.Abs(PhysicsMath.Sin(rotation));

		float worldHalfX = halfExtents.x * cos + halfExtents.y * sin;
		float worldHalfY = halfExtents.x * sin + halfExtents.y * cos;
		Vector2D rotatedExtent = .(worldHalfX, worldHalfY);

		return .(center - rotatedExtent, center + rotatedExtent);
	}

	// Solid rectangle inertia: I = (1/12) * m * (w^2 + h^2)
	public float ComputeInertia(float mass)
	{
		float w = Width;
		float h = Height;
		return (1.0f / 12.0f) * mass * (w * w + h * h);
	}
}


// ---------------------------------------------------------------------------
// src/Colliders/CapsuleShape.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Colliders;

// A capsule is the swept disc of the local segment (p1, p2) with the given
// radius. Both endpoints are body-local, so they rotate with the body, and the
// mass centroid is their midpoint. All mass properties are analytic about that
// midpoint; compound bodies add the parallel-axis term themselves.
public struct CapsuleShape
{
	public Vector2D p1;
	public Vector2D p2;
	public float radius;
	public float restitution;
	public float friction;

	public this()
	{
		p1 = .Zero;
		p2 = .Zero;
		radius = 0.0f;
		restitution = 0.0f;
		friction = 0.0f;
	}

	public this(Vector2D p1, Vector2D p2, float radius, float restitution = 0.6f, float friction = 0.4f)
	{
		this.p1 = p1;
		this.p2 = p2;
		this.radius = radius;
		this.restitution = restitution;
		this.friction = friction;
	}

	// Convenience for a capsule aligned with the body-local X axis.
	public static CapsuleShape FromCenterHalfLength(Vector2D center, float halfLength, float radius, float restitution = 0.6f, float friction = 0.4f)
	{
		return .(center - .(halfLength, 0.0f), center + .(halfLength, 0.0f), radius, restitution, friction);
	}

	public float Length => (p2 - p1).Length;
	public float HalfLength => Length * 0.5f;

	public Vector2D GetCenter()
	{
		return (p1 + p2) * 0.5f;
	}

	// 2r * L rectangle plus the two half-disc caps.
	public float ComputeArea()
	{
		float r = Math.Max(radius, 0.0f);
		return 2.0f * r * Length + PhysicsMath.Pi * r * r;
	}

	public Vector2D ComputeCentroid()
	{
		return GetCenter();
	}

	// Inertia about the capsule midpoint. Decomposition: a 2r x L rectangle and
	// two half discs whose centroid sits 4r/(3*pi) from the flat edge.
	public float ComputeInertia(float mass)
	{
		float length = Length;
		float r = Math.Max(radius, 0.0f);
		float area = 2.0f * r * length + PhysicsMath.Pi * r * r;

		if (mass <= 0.0f)
			return 0.0f;

		if (area <= PhysicsMath.Epsilon)
		{
			// Radius zero: a thin rod about its midpoint.
			float half = length * 0.5f;
			return (1.0f / 3.0f) * mass * half * half;
		}

		float h = length * 0.5f;
		float rectArea = 4.0f * h * r;
		float capArea = PhysicsMath.Pi * r * r;
		float rectMass = mass * rectArea / area;
		float capMass = mass * capArea / area;
		float halfDiscCentroid = 4.0f * r / (3.0f * PhysicsMath.Pi);

		float rectInertia = (1.0f / 3.0f) * rectMass * (h * h + r * r);
		float capInertia = capMass * (0.5f * r * r + h * h + 2.0f * h * halfDiscCentroid);
		return rectInertia + capInertia;
	}

	public AABB ComputeAABB(Vector2D bodyPosition, float rotation)
	{
		float cos = PhysicsMath.Cos(rotation);
		float sin = PhysicsMath.Sin(rotation);

		Vector2D a = bodyPosition + .(p1.x * cos - p1.y * sin, p1.x * sin + p1.y * cos);
		Vector2D b = bodyPosition + .(p2.x * cos - p2.y * sin, p2.x * sin + p2.y * cos);
		Vector2D extent = .(Math.Max(radius, 0.0f), Math.Max(radius, 0.0f));

		return .(Vector2D.Min(a, b) - extent, Vector2D.Max(a, b) + extent);
	}
}


// ---------------------------------------------------------------------------
// src/Colliders/ChainShape.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Colliders;

// A polyline of connected segments. The vertex buffer belongs to ShapeStorage
// (shared by every chain in the world, so a chain costs no per-shape vertex
// memory) and this shape only keeps the range [start, start + count). A loop
// chain closes the last segment back onto the first vertex.
//
// Chains carry no thickness and no mass, so they are massless terrain; the
// narrowphase treats each consecutive pair as a SegmentShape and uses the
// neighbouring vertices as ghost points to keep contacts from snagging seams.
public struct ChainShape
{
	public List<Vector2D> vertices;
	public int start;
	public int count;
	public bool loop;
	// Two-sided chains collide from both faces (edge chains); default is one-sided terrain.
	public bool isTwoSided;
	public float restitution;
	public float friction;

	public this()
	{
		vertices = null;
		start = 0;
		count = 0;
		loop = false;
		isTwoSided = false;
		restitution = 0.0f;
		friction = 0.0f;
	}

	public this(List<Vector2D> vertices, int start, int count, bool loop, float restitution = 0.5f, float friction = 0.4f, bool isTwoSided = false)
	{
		this.isTwoSided = isTwoSided;
		this.vertices = vertices;
		this.start = start;
		this.count = count;
		this.loop = loop;
		this.restitution = restitution;
		this.friction = friction;
	}

	public int SegmentCount
	{
		get
		{
			if (count < 2)
				return 0;
			return loop ? count : count - 1;
		}
	}

	public Vector2D GetVertex(int index)
	{
		return vertices[start + index];
	}

	public Vector2D GetSegmentStart(int segmentIndex)
	{
		return GetVertex(segmentIndex);
	}

	public Vector2D GetSegmentEnd(int segmentIndex)
	{
		return GetVertex((segmentIndex + 1) % count);
	}

	public float ComputeArea()
	{
		return 0.0f;
	}

	public Vector2D ComputeCentroid()
	{
		if (vertices == null || count <= 0 || start < 0 || start + count > vertices.Count)
			return .Zero;

		Vector2D sum = .Zero;
		for (int i = 0; i < count; i++)
			sum += GetVertex(i);
		return sum / (float)count;
	}

	public float ComputeInertia(float mass)
	{
		return 0.0f;
	}

	public AABB ComputeAABB(Vector2D bodyPosition, float rotation)
	{
		if (vertices == null || count <= 0 || start < 0 || start + count > vertices.Count)
			return .(bodyPosition, bodyPosition);

		float cos = PhysicsMath.Cos(rotation);
		float sin = PhysicsMath.Sin(rotation);

		Vector2D local = GetVertex(0);
		Vector2D first = bodyPosition + .(local.x * cos - local.y * sin, local.x * sin + local.y * cos);
		Vector2D min = first;
		Vector2D max = first;

		for (int i = 1; i < count; i++)
		{
			local = GetVertex(i);
			Vector2D world = bodyPosition + .(local.x * cos - local.y * sin, local.x * sin + local.y * cos);
			min = Vector2D.Min(min, world);
			max = Vector2D.Max(max, world);
		}

		return .(min, max);
	}
}


// ---------------------------------------------------------------------------
// src/Colliders/CircleShape.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Colliders;

public struct CircleShape
{
	public float radius;
	public Vector2D offset;
	public float restitution;
	public float friction;

	public this(float radius, float restitution = 0.6f, float friction = 0.4f, Vector2D offset = .Zero)
	{
		this.radius = radius;
		this.offset = offset;
		this.restitution = restitution;
		this.friction = friction;
	}

	// The offset is a body-local vector, so it rotates with the body. The
	// rotation-less overload is kept for unrotated bodies and legacy callers.
	public Vector2D GetCenter(Vector2D bodyPosition)
	{
		return bodyPosition + offset;
	}

	public Vector2D GetCenter(Vector2D bodyPosition, float rotation)
	{
		return bodyPosition + offset.Rotate(rotation);
	}

	public AABB ComputeAABB(Vector2D bodyPosition)
	{
		return ComputeAABB(bodyPosition, 0.0f);
	}

	public AABB ComputeAABB(Vector2D bodyPosition, float rotation)
	{
		Vector2D center = GetCenter(bodyPosition, rotation);
		Vector2D extent = .(radius, radius);
		return .(center - extent, center + extent);
	}

	// Solid disk inertia about the shape center: I = 0.5 * m * r^2
	public float ComputeInertia(float mass)
	{
		return 0.5f * mass * radius * radius;
	}
}


// ---------------------------------------------------------------------------
// src/Colliders/ColliderDesc.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Colliders;

// Shape description for PhysicsWorld.AddCollider. Dimensions are in the
// collider's own frame; AddCollider places it at a centre and local angle.
public struct ColliderDesc
{
	public ColliderType type;
	public float radius;
	public float halfLength;
	public Vector2D halfExtents;
	public int vertexCount;
	public Vector2D[PolygonShape.MaxVertices] vertices;

	public static ColliderDesc Circle(float radius)
	{
		ColliderDesc d = default;
		d.type = .Circle;
		d.radius = radius;
		return d;
	}

	public static ColliderDesc Box(float width, float height)
	{
		ColliderDesc d = default;
		d.type = .Box;
		d.halfExtents = .(width * 0.5f, height * 0.5f);
		return d;
	}

	// Capsule along the collider-local X axis.
	public static ColliderDesc Capsule(float halfLength, float radius)
	{
		ColliderDesc d = default;
		d.type = .Capsule;
		d.halfLength = halfLength;
		d.radius = radius;
		return d;
	}

	public static ColliderDesc Polygon(Span<Vector2D> points)
	{
		ColliderDesc d = default;
		d.type = .Polygon;
		d.vertexCount = Math.Min(points.Length, PolygonShape.MaxVertices);
		for (int i = 0; i < d.vertexCount; i++)
			d.vertices[i] = points[i];
		return d;
	}
}

public struct ColliderSettings
{
	public float restitution = 0.5f;
	public float friction = 0.4f;
	public float density = 1.0f;
	public CollisionFilter filter = CollisionFilter.Default;
}


// ---------------------------------------------------------------------------
// src/Colliders/ColliderType.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Colliders;

public enum ColliderType
{
	None,
	Circle,
	Box,
	Capsule,
	Polygon,
	Segment,
	Chain
}


// ---------------------------------------------------------------------------
// src/Colliders/CollisionFilter.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Colliders;

// Box2D-style filtering: a pair collides when each side's category is present in
// the other side's mask. A non-zero groupIndex overrides the mask test and only
// lets shapes of the same group collide when the group is positive.
public struct CollisionFilter
{
	public uint32 categoryBits;
	public uint32 maskBits;
	public int32 groupIndex;

	public this(uint32 categoryBits = 0x00000001, uint32 maskBits = 0xFFFFFFFF, int32 groupIndex = 0)
	{
		this.categoryBits = categoryBits;
		this.maskBits = maskBits;
		this.groupIndex = groupIndex;
	}

	public static CollisionFilter Default => .(0x00000001, 0xFFFFFFFF, 0);

	// A zero-initialized filter would otherwise reject every pair; treat it as
	// Default so shapes created without an explicit filter still collide.
	public bool IsUnset => categoryBits == 0 && maskBits == 0 && groupIndex == 0;

	public CollisionFilter Normalized => IsUnset ? Default : this;

	public bool ShouldCollide(CollisionFilter other)
	{
		if (groupIndex != 0 && groupIndex == other.groupIndex)
			return groupIndex > 0;

		return (categoryBits & other.maskBits) != 0
			&& (other.categoryBits & maskBits) != 0;
	}
}


// ---------------------------------------------------------------------------
// src/Colliders/CombineRule.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Colliders;

// How two colliders' friction (or restitution) merge into one pair value. When
// the two sides disagree the higher-priority rule wins: Maximum > Multiply >
// Minimum > Average (the enum order below is the priority order).
public enum CombineRule : uint8
{
	Average,
	Minimum,
	Multiply,
	Maximum
}

public static class CombineRules
{
	public static float Combine(float a, CombineRule ruleA, float b, CombineRule ruleB)
	{
		CombineRule rule = (uint8)ruleA >= (uint8)ruleB ? ruleA : ruleB;
		switch (rule)
		{
		case .Minimum: return a < b ? a : b;
		case .Multiply: return a * b;
		case .Maximum: return a > b ? a : b;
		default: return (a + b) * 0.5f;
		}
	}
}


// ---------------------------------------------------------------------------
// src/Colliders/ConvexDecomposition.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Colliders;

// Splits a simple (non-self-intersecting) polygon outline into convex pieces:
// ear clipping into triangles, then Hertel-Mehlhorn merging of neighbouring
// pieces while they stay strictly convex and within PolygonShape.MaxVertices.
// Every scan runs in index order, so the result is deterministic. Setup-time
// helper (it allocates); use the pieces as compound polygon colliders.
public static class ConvexDecomposition
{
	private const float Eps = 0.000001f;

	// Appends the convex pieces to `pieces`. Returns false for fewer than 3
	// usable points or an outline that cannot be triangulated (self-intersecting).
	public static bool Decompose(Span<Vector2D> points, List<PolygonShape> pieces, float restitution = 0.5f, float friction = 0.4f)
	{
		List<Vector2D> pts = scope .(points.Length);
		for (let point in points)
			pts.Add(point);

		float doubleArea = 0.0f;
		for (int i = 0; i < pts.Count; i++)
			doubleArea += Vector2D.Cross(pts[i], pts[(i + 1) % pts.Count]);
		if (doubleArea < 0.0f)
		{
			for (int i = 0; i < pts.Count / 2; i++)
			{
				Vector2D swap = pts[i];
				pts[i] = pts[pts.Count - 1 - i];
				pts[pts.Count - 1 - i] = swap;
			}
		}

		// Drop duplicate and collinear vertices so every ring vertex is a real corner.
		bool removed = true;
		while (removed && pts.Count >= 3)
		{
			removed = false;
			for (int i = 0; i < pts.Count; i++)
			{
				Vector2D prev = pts[(i + pts.Count - 1) % pts.Count];
				Vector2D next = pts[(i + 1) % pts.Count];
				if ((pts[i] - prev).LengthSquared <= PhysicsMath.Epsilon || Math.Abs(Vector2D.Cross(pts[i] - prev, next - pts[i])) <= Eps)
				{
					pts.RemoveAt(i);
					removed = true;
					break;
				}
			}
		}
		if (pts.Count < 3)
			return false;

		List<List<int>> polys = scope .();
		defer { for (let poly in polys) delete poly; }

		// Ear clipping.
		List<int> ring = scope .();
		for (int i = 0; i < pts.Count; i++)
			ring.Add(i);
		while (ring.Count > 3)
		{
			bool clipped = false;
			for (int i = 0; i < ring.Count && !clipped; i++)
			{
				int a = ring[(i + ring.Count - 1) % ring.Count];
				int b = ring[i];
				int c = ring[(i + 1) % ring.Count];
				if (Vector2D.Cross(pts[b] - pts[a], pts[c] - pts[b]) <= Eps)
					continue;

				bool isEar = true;
				for (let other in ring)
				{
					if (other == a || other == b || other == c)
						continue;
					Vector2D p = pts[other];
					if (Vector2D.Cross(pts[b] - pts[a], p - pts[a]) >= -Eps
						&& Vector2D.Cross(pts[c] - pts[b], p - pts[b]) >= -Eps
						&& Vector2D.Cross(pts[a] - pts[c], p - pts[c]) >= -Eps)
					{
						isEar = false;
						break;
					}
				}
				if (!isEar)
					continue;

				List<int> triangle = new .();
				triangle.Add(a);
				triangle.Add(b);
				triangle.Add(c);
				polys.Add(triangle);
				ring.RemoveAt(i);
				clipped = true;
			}
			if (!clipped)
				return false;
		}
		List<int> last = new .();
		for (let index in ring)
			last.Add(index);
		polys.Add(last);

		// Hertel-Mehlhorn: merge across a shared edge while both joints stay convex.
		bool merged = true;
		while (merged)
		{
			merged = false;
			for (int p = 0; p < polys.Count && !merged; p++)
			{
				for (int q = p + 1; q < polys.Count && !merged; q++)
					merged = TryMerge(pts, polys, p, q);
			}
		}

		for (let poly in polys)
		{
			Vector2D[PolygonShape.MaxVertices] corners = default;
			for (int i = 0; i < poly.Count; i++)
				corners[i] = pts[poly[i]];
			PolygonShape shape;
			if (!PolygonShape.TryCreate(Span<Vector2D>(&corners[0], poly.Count), out shape, restitution, friction))
				return false;
			pieces.Add(shape);
		}
		return true;
	}

	private static bool TryMerge(List<Vector2D> pts, List<List<int>> polys, int p, int q)
	{
		List<int> polyP = polys[p];
		List<int> polyQ = polys[q];
		int np = polyP.Count;
		int nq = polyQ.Count;
		if (np + nq - 2 > PolygonShape.MaxVertices)
			return false;

		for (int i = 0; i < np; i++)
		{
			int a = polyP[i];
			int b = polyP[(i + 1) % np];
			for (int j = 0; j < nq; j++)
			{
				if (polyQ[j] != b || polyQ[(j + 1) % nq] != a)
					continue;

				Vector2D prevA = pts[polyP[(i + np - 1) % np]];
				Vector2D nextA = pts[polyQ[(j + 2) % nq]];
				Vector2D prevB = pts[polyQ[(j + nq - 1) % nq]];
				Vector2D nextB = pts[polyP[(i + 2) % np]];
				if (Vector2D.Cross(pts[a] - prevA, nextA - pts[a]) <= Eps
					|| Vector2D.Cross(pts[b] - prevB, nextB - pts[b]) <= Eps)
					return false;

				List<int> result = new .();
				for (int k = 1; k <= np; k++)
					result.Add(polyP[(i + k) % np]);
				for (int k = 2; k < nq; k++)
					result.Add(polyQ[(j + k) % nq]);

				polys[p] = result;
				polys.RemoveAt(q);
				delete polyP;
				delete polyQ;
				return true;
			}
		}
		return false;
	}
}


// ---------------------------------------------------------------------------
// src/Colliders/PolygonShape.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Colliders;

// Strictly convex polygon primitive. Vertices are body-local and stored in
// counter-clockwise order; TryCreate enforces that invariant (a clockwise input
// is auto-reversed) and precomputes one outward unit normal per edge so the
// narrowphase and the SAT test never recompute them.
public struct PolygonShape
{
	public const int MaxVertices = 64;
	public const int MinVertices = 3;

	// Strict convexity rejects any collinear triple. The tolerance keeps float
	// noise on unit-scale shapes from creating false rejections.
	private const float WindingEpsilon = 0.000001f;

	public int count;
	public Vector2D[MaxVertices] vertices;
	public Vector2D[MaxVertices] normals;
	public float restitution;
	public float friction;
	// Corner radius: the shape is the convex core inflated by this distance.
	// shortcut: mass, inertia and capsule/ray/cast queries use the sharp core, upgrade if rounded mass matters.
	public float radius;

	// Deterministic convex hull of any point set (monotone chain, points sorted by
	// x then y, duplicates and collinear points dropped, CCW from the lowest-left
	// point). Fails for fewer than 3 hull vertices or more than MaxVertices.
	// Allocates scratch, so call it at setup time only.
	public static bool FromPoints(Span<Vector2D> points, out PolygonShape shape, float restitution = 0.5f, float friction = 0.4f, float radius = 0.0f)
	{
		shape = default;
		if (points.Length < MinVertices)
			return false;

		List<Vector2D> sorted = scope .(points.Length);
		for (let point in points)
			sorted.Add(point);
		sorted.Sort(scope (a, b) =>
		{
			if (a.x != b.x)
				return a.x < b.x ? -1 : 1;
			if (a.y != b.y)
				return a.y < b.y ? -1 : 1;
			return 0;
		});

		List<Vector2D> hull = scope .(sorted.Count * 2);
		for (int pass = 0; pass < 2; pass++)
		{
			int floor = pass == 0 ? 2 : hull.Count + 1;
			for (int n = 0; n < sorted.Count; n++)
			{
				Vector2D point = pass == 0 ? sorted[n] : sorted[sorted.Count - 1 - n];
				if (hull.Count > 0 && (point - hull.Back).LengthSquared <= PhysicsMath.Epsilon)
					continue;
				while (hull.Count >= floor
					&& Vector2D.Cross(hull[hull.Count - 1] - hull[hull.Count - 2], point - hull[hull.Count - 2]) <= WindingEpsilon)
					hull.PopBack();
				hull.Add(point);
			}
		}
		hull.PopBack(); // the upper pass ends on the first point again

		if (hull.Count < MinVertices || hull.Count > MaxVertices)
			return false;
		return TryCreate(Span<Vector2D>(hull.Ptr, hull.Count), out shape, restitution, friction, radius);
	}

	// Validates and copies the caller's vertices. Returns false (and leaves shape
	// at its default) for degenerate, non-convex, duplicated or oversized input;
	// clockwise input is accepted and rewound to CCW.
	public static bool TryCreate(Span<Vector2D> input, out PolygonShape shape, float restitution = 0.5f, float friction = 0.4f, float radius = 0.0f)
	{
		shape = default;

		int inputCount = input.Length;
		if (inputCount < MinVertices || inputCount > MaxVertices)
			return false;

		// Duplicated adjacent vertices create zero-length edges and make the
		// winding tests ambiguous.
		for (int i = 0; i < inputCount; i++)
		{
			int next = (i + 1) % inputCount;
			if ((input[next] - input[i]).LengthSquared <= PhysicsMath.Epsilon)
				return false;
		}

		// Shoelace signed area; positive is CCW. Zero area is degenerate.
		float doubleArea = 0.0f;
		for (int i = 0; i < inputCount; i++)
		{
			int next = (i + 1) % inputCount;
			doubleArea += Vector2D.Cross(input[i], input[next]);
		}

		if (Math.Abs(doubleArea) <= PhysicsMath.Epsilon)
			return false;

		bool reverse = doubleArea < 0.0f;

		shape.count = inputCount;
		for (int i = 0; i < inputCount; i++)
			shape.vertices[i] = reverse ? input[inputCount - 1 - i] : input[i];

		// Strict convexity: once wound CCW, every turn must be a left turn with a
		// strictly positive cross product. Zero is a collinear vertex and a
		// negative cross is a reflex vertex.
		for (int i = 0; i < inputCount; i++)
		{
			int next = (i + 1) % inputCount;
			int nextNext = (i + 2) % inputCount;
			Vector2D firstEdge = shape.vertices[next] - shape.vertices[i];
			Vector2D secondEdge = shape.vertices[nextNext] - shape.vertices[next];
			if (Vector2D.Cross(firstEdge, secondEdge) <= WindingEpsilon)
			{
				// Leave the output at its default so a failed call never hands back
				// a partially copied (and still "valid" looking) polygon.
				shape = default;
				return false;
			}
		}

		shape.restitution = restitution;
		shape.friction = friction;
		shape.radius = Math.Max(radius, 0.0f);

		// Outward normals: for CCW winding the right-hand perpendicular of each
		// edge points away from the interior.
		for (int i = 0; i < inputCount; i++)
		{
			int next = (i + 1) % inputCount;
			Vector2D edge = shape.vertices[next] - shape.vertices[i];
			shape.normals[i] = .(edge.y, -edge.x).Normalized;
		}

		return true;
	}

	public bool IsValid()
	{
		return count >= MinVertices && count <= MaxVertices;
	}

	public Vector2D GetNormal(int index)
	{
		return normals[index];
	}

	public float ComputeArea()
	{
		if (!IsValid())
			return 0.0f;

		float doubleArea = 0.0f;
		for (int i = 0; i < count; i++)
		{
			int next = (i + 1) % count;
			doubleArea += Vector2D.Cross(vertices[i], vertices[next]);
		}

		return 0.5f * doubleArea;
	}

	public Vector2D ComputeCentroid()
	{
		if (!IsValid())
			return .Zero;

		float doubleArea = 0.0f;
		float weightedX = 0.0f;
		float weightedY = 0.0f;

		for (int i = 0; i < count; i++)
		{
			int next = (i + 1) % count;
			Vector2D current = vertices[i];
			Vector2D following = vertices[next];
			float cross = Vector2D.Cross(current, following);

			doubleArea += cross;
			weightedX += (current.x + following.x) * cross;
			weightedY += (current.y + following.y) * cross;
		}

		if (Math.Abs(doubleArea) <= PhysicsMath.Epsilon)
			return .Zero;

		// 1 / (6 * area), with area = doubleArea / 2.
		float inverse = 1.0f / (3.0f * doubleArea);
		return .(weightedX * inverse, weightedY * inverse);
	}

	// Inertia about the polygon's own centroid. computed about the body origin
	// first, then shifted with the parallel axis theorem.
	public float ComputeInertia(float mass)
	{
		if (mass <= 0.0f || !IsValid())
			return 0.0f;

		float doubleArea = 0.0f;
		float secondMoment = 0.0f;

		for (int i = 0; i < count; i++)
		{
			int next = (i + 1) % count;
			Vector2D current = vertices[i];
			Vector2D following = vertices[next];
			float cross = Vector2D.Cross(current, following);

			doubleArea += cross;
			secondMoment += cross * (Vector2D.Dot(current, current)
				+ Vector2D.Dot(current, following)
				+ Vector2D.Dot(following, following));
		}

		if (doubleArea <= PhysicsMath.Epsilon)
			return 0.0f;

		// I_origin = m / (12 * area) * sum, and 12 * area = 6 * doubleArea.
		float aboutOrigin = mass * secondMoment / (6.0f * doubleArea);
		Vector2D centroid = ComputeCentroid();
		return Math.Max(aboutOrigin - mass * centroid.LengthSquared, 0.0f);
	}

	public AABB ComputeAABB(Vector2D bodyPosition, float rotation)
	{
		if (!IsValid())
			return .(bodyPosition, bodyPosition);

		float cos = PhysicsMath.Cos(rotation);
		float sin = PhysicsMath.Sin(rotation);

		Vector2D local = vertices[0];
		Vector2D first = bodyPosition + .(local.x * cos - local.y * sin, local.x * sin + local.y * cos);
		Vector2D min = first;
		Vector2D max = first;

		for (int i = 1; i < count; i++)
		{
			local = vertices[i];
			Vector2D world = bodyPosition + .(local.x * cos - local.y * sin, local.x * sin + local.y * cos);
			min = Vector2D.Min(min, world);
			max = Vector2D.Max(max, world);
		}

		return .(min - Vector2D(radius, radius), max + Vector2D(radius, radius));
	}
}


// ---------------------------------------------------------------------------
// src/Colliders/SegmentShape.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Colliders;

// A one-sided line segment between two body-local points. Segments carry no
// thickness and no mass, so they behave as massless terrain edges; a body made
// only of segments stays at zero inertia and is normally static.
//
// The one-sided surface faces the left of p1 -> p2 (the counter-clockwise
// perpendicular), so a floor authored left-to-right at y = 0 faces up. The
// optional ghost vertices are the neighbouring polyline vertices; the
// narrowphase uses them to clamp contact normals at seams so a capsule or shape
// sliding along tiled chain terrain never snags on an internal edge.
public struct SegmentShape
{
	public Vector2D p1;
	public Vector2D p2;
	public Vector2D ghostPrev;
	public Vector2D ghostNext;
	public bool hasGhostVertices;
	public bool isOneSided;
	public float restitution;
	public float friction;

	public this()
	{
		p1 = .Zero;
		p2 = .Zero;
		ghostPrev = .Zero;
		ghostNext = .Zero;
		hasGhostVertices = false;
		isOneSided = true;
		restitution = 0.0f;
		friction = 0.0f;
	}

	public this(
		Vector2D p1, Vector2D p2, float restitution = 0.5f, float friction = 0.4f,
		bool isOneSided = true, bool hasGhostVertices = false,
		Vector2D ghostPrev = .Zero, Vector2D ghostNext = .Zero)
	{
		this.p1 = p1;
		this.p2 = p2;
		this.ghostPrev = ghostPrev;
		this.ghostNext = ghostNext;
		this.hasGhostVertices = hasGhostVertices;
		this.isOneSided = isOneSided;
		this.restitution = restitution;
		this.friction = friction;
	}

	public float Length => (p2 - p1).Length;

	public Vector2D GetCenter()
	{
		return (p1 + p2) * 0.5f;
	}

	public float ComputeArea()
	{
		return 0.0f;
	}

	public Vector2D ComputeCentroid()
	{
		return GetCenter();
	}

	public float ComputeInertia(float mass)
	{
		return 0.0f;
	}

	public AABB ComputeAABB(Vector2D bodyPosition, float rotation)
	{
		float cos = PhysicsMath.Cos(rotation);
		float sin = PhysicsMath.Sin(rotation);

		Vector2D a = bodyPosition + .(p1.x * cos - p1.y * sin, p1.x * sin + p1.y * cos);
		Vector2D b = bodyPosition + .(p2.x * cos - p2.y * sin, p2.x * sin + p2.y * cos);

		return .(Vector2D.Min(a, b), Vector2D.Max(a, b));
	}
}


// ---------------------------------------------------------------------------
// src/Colliders/ShapeStorage.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Colliders;

// Per-shape metadata shared by every typed pool. Shapes of one body form an
// intrusive singly linked list (firstShapeIndices[bodyIndex] -> nextShapeIndex)
// so a body with several collider pieces costs no per-body allocation.
[System.Reflect(.NonStaticFields)]
public struct ShapeMeta
{
	public ColliderType type;
	public CollisionFilter filter;
	public float restitution;
	public float friction;
	public int bodyIndex;
	public int nextShapeIndex;
	public int poolIndex;
	public uint32 generation;
	public bool active;
	public bool isSensor;
	public CombineRule frictionCombine;
	public CombineRule restitutionCombine;

	// Mass per unit area. A body in Density mass mode derives its total mass from
	// the sum of area * density; an explicit-mass body uses density only to weigh
	// each shape's share of that mass. Zero makes a shape massless.
	public float density;

	// Stable 0-based per-body collider index (never reused until the body dies)
	// and the collider-local angle the geometry was authored with. The rotation
	// is already baked into the stored shape (box becomes a polygon), so it is
	// metadata for queries and snapshots, not applied again at runtime.
	public int colliderIndex;
	public float localRotation;

	// Contact force events: opt-in, and the total force (N) that must be exceeded.
	public bool reportContacts;
	public float forceThreshold;

	// One-way: solid face direction in the collider frame (zero = off) and the
	// cosine of the accepted arc. Conveyor: surface speed along the tangent.
	public Vector2D oneWayDirection;
	public float oneWayCos;
	public float surfaceSpeed;
	// Region effect; acts only while the shape is a sensor.
	public Effector2D effector;
}

// Structure of Arrays storage for every collider shape in the world. Each shape
// type owns a packed typed pool, while ShapeMeta indexes stay stable for ShapeId
// handles and carry the generation used to invalidate removed shapes.
public class ShapeStorage
{
	public List<CircleShape> circles = new .() ~ delete _;
	public List<BoxShape> boxes = new .() ~ delete _;
	public List<CapsuleShape> capsules = new .() ~ delete _;
	public List<PolygonShape> polygons = new .() ~ delete _;
	public List<SegmentShape> segments = new .() ~ delete _;
	public List<ChainShape> chains = new .() ~ delete _;
	public List<ShapeMeta> metas = new .() ~ delete _;

	// Set whenever a shape is added or removed; the query tree clears it on sync.
	public bool geometryChanged = true;

	// Head of each body's shape list, indexed by body slot.
	public List<int> firstShapeIndices = new .() ~ delete _;

	// Next collider index to hand out per body; reset when the body's shapes are
	// all removed (body destruction or legacy Set*Shape replacement).
	public List<int> nextColliderIndices = new .() ~ delete _;

	// Shared vertex pool used by chain shapes (segments are addressed as a range
	// inside this list). Free ranges are coalesced lazily by first-fit reuse.
	public List<Vector2D> chainVertices = new .() ~ delete _;

	public List<int> freeMetas = new .() ~ delete _;
	// World-scoped never-reused collider token per meta slot (valid while active).
	public List<uint32> tokens = new .() ~ delete _;
	public List<int> freeCircles = new .() ~ delete _;
	public List<int> freeBoxes = new .() ~ delete _;
	public List<int> freeCapsules = new .() ~ delete _;
	public List<int> freePolygons = new .() ~ delete _;
	public List<int> freeSegments = new .() ~ delete _;
	public List<int> freeChains = new .() ~ delete _;
	public List<int> freeChainStarts = new .() ~ delete _;
	public List<int> freeChainCounts = new .() ~ delete _;

	public void EnsureBodyCapacity(int bodyCount)
	{
		while (firstShapeIndices.Count < bodyCount)
			firstShapeIndices.Add(-1);
		while (nextColliderIndices.Count < bodyCount)
			nextColliderIndices.Add(0);
	}

	// ShapeId of the body's collider with the given stable index, or Invalid when
	// the index was never used or its collider has been removed (vacant).
	public ShapeId FindCollider(int bodyIndex, int colliderIndex)
	{
		for (int s = GetFirstShapeIndex(bodyIndex); s >= 0; s = metas[s].nextShapeIndex)
		{
			if (metas[s].colliderIndex == colliderIndex)
				return .((uint32)s, metas[s].generation);
		}
		return ShapeId.Invalid;
	}

	public bool IsShapeValid(ShapeId id)
	{
		int metaIndex;
		return TryGetMeta(id, out metaIndex);
	}

	public bool TryGetMeta(ShapeId id, out int metaIndex)
	{
		metaIndex = (int)id.index;
		if (!id.IsValid || metaIndex < 0 || metaIndex >= metas.Count)
			return false;
		if (!metas[metaIndex].active || metas[metaIndex].generation != id.generation)
			return false;
		return true;
	}

	public int GetFirstShapeIndex(int bodyIndex)
	{
		if (bodyIndex < 0 || bodyIndex >= firstShapeIndices.Count)
			return -1;
		return firstShapeIndices[bodyIndex];
	}

	public int GetNextShapeIndex(int shapeIndex)
	{
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return -1;
		return metas[shapeIndex].nextShapeIndex;
	}

	public ColliderType GetShapeType(int shapeIndex)
	{
		if (shapeIndex < 0 || shapeIndex >= metas.Count || !metas[shapeIndex].active)
			return .None;
		return metas[shapeIndex].type;
	}

	public ColliderType GetFirstShapeType(int bodyIndex)
	{
		return GetShapeType(GetFirstShapeIndex(bodyIndex));
	}

	public ShapeId AddCircle(int bodyIndex, CircleShape shape, CollisionFilter filter, float density = 1.0f)
	{
		int metaIndex = AllocateMeta(.Circle, bodyIndex, filter, shape.restitution, shape.friction, density);

		int poolIndex;
		if (freeCircles.Count > 0)
			poolIndex = freeCircles.PopBack();
		else
			poolIndex = circles.Count;

		while (circles.Count <= poolIndex)
			circles.Add(CircleShape(0.0f));

		circles[poolIndex] = shape;
		metas[metaIndex].poolIndex = poolIndex;
		LinkShape(bodyIndex, metaIndex);
		return .((uint32)metaIndex, metas[metaIndex].generation);
	}

	public ShapeId AddBox(int bodyIndex, BoxShape shape, CollisionFilter filter, float density = 1.0f)
	{
		int metaIndex = AllocateMeta(.Box, bodyIndex, filter, shape.restitution, shape.friction, density);

		int poolIndex;
		if (freeBoxes.Count > 0)
			poolIndex = freeBoxes.PopBack();
		else
			poolIndex = boxes.Count;

		while (boxes.Count <= poolIndex)
			boxes.Add(BoxShape(0.0f, 0.0f));

		boxes[poolIndex] = shape;
		metas[metaIndex].poolIndex = poolIndex;
		LinkShape(bodyIndex, metaIndex);
		return .((uint32)metaIndex, metas[metaIndex].generation);
	}

	public ShapeId AddCapsule(int bodyIndex, CapsuleShape shape, CollisionFilter filter, float density = 1.0f)
	{
		int metaIndex = AllocateMeta(.Capsule, bodyIndex, filter, shape.restitution, shape.friction, density);

		int poolIndex;
		if (freeCapsules.Count > 0)
			poolIndex = freeCapsules.PopBack();
		else
			poolIndex = capsules.Count;

		while (capsules.Count <= poolIndex)
			capsules.Add(CapsuleShape());

		capsules[poolIndex] = shape;
		metas[metaIndex].poolIndex = poolIndex;
		LinkShape(bodyIndex, metaIndex);
		return .((uint32)metaIndex, metas[metaIndex].generation);
	}

	// The caller is expected to pass a shape produced by PolygonShape.TryCreate;
	// the pool never validates or rewinds vertices itself.
	public ShapeId AddPolygon(int bodyIndex, PolygonShape shape, CollisionFilter filter, float density = 1.0f)
	{
		int metaIndex = AllocateMeta(.Polygon, bodyIndex, filter, shape.restitution, shape.friction, density);

		int poolIndex;
		if (freePolygons.Count > 0)
			poolIndex = freePolygons.PopBack();
		else
			poolIndex = polygons.Count;

		while (polygons.Count <= poolIndex)
			polygons.Add(PolygonShape());

		polygons[poolIndex] = shape;
		metas[metaIndex].poolIndex = poolIndex;
		LinkShape(bodyIndex, metaIndex);
		return .((uint32)metaIndex, metas[metaIndex].generation);
	}

	public ShapeId AddSegment(int bodyIndex, SegmentShape shape, CollisionFilter filter, float density = 1.0f)
	{
		int metaIndex = AllocateMeta(.Segment, bodyIndex, filter, shape.restitution, shape.friction, density);

		int poolIndex;
		if (freeSegments.Count > 0)
			poolIndex = freeSegments.PopBack();
		else
			poolIndex = segments.Count;

		while (segments.Count <= poolIndex)
			segments.Add(SegmentShape());

		segments[poolIndex] = shape;
		metas[metaIndex].poolIndex = poolIndex;
		LinkShape(bodyIndex, metaIndex);
		return .((uint32)metaIndex, metas[metaIndex].generation);
	}

	// Copies the polyline into the shared vertex pool. The shape keeps a
	// reference to the pool List plus its [start, start + count) range.
	public ShapeId AddChain(int bodyIndex, Span<Vector2D> vertexValues, bool loop, float restitution, float friction, CollisionFilter filter, float density = 1.0f, bool isTwoSided = false)
	{
		if (vertexValues.Length < 2)
			return ShapeId.Invalid;

		int start = AllocateChainVertices(vertexValues);
		if (start < 0)
			return ShapeId.Invalid;

		int metaIndex = AllocateMeta(.Chain, bodyIndex, filter, restitution, friction, density);

		int poolIndex;
		if (freeChains.Count > 0)
			poolIndex = freeChains.PopBack();
		else
			poolIndex = chains.Count;

		while (chains.Count <= poolIndex)
			chains.Add(ChainShape());

		chains[poolIndex] = .(chainVertices, start, vertexValues.Length, loop, restitution, friction, isTwoSided);
		metas[metaIndex].poolIndex = poolIndex;
		LinkShape(bodyIndex, metaIndex);
		return .((uint32)metaIndex, metas[metaIndex].generation);
	}

	public bool RemoveShape(ShapeId id)
	{
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
			return false;
		FreeSlot(metaIndex);
		return true;
	}

	public void RemoveShapesOfBody(int bodyIndex)
	{
		if (bodyIndex < 0 || bodyIndex >= firstShapeIndices.Count)
			return;

		int shapeIndex = firstShapeIndices[bodyIndex];
		firstShapeIndices[bodyIndex] = -1;
		nextColliderIndices[bodyIndex] = 0;

		while (shapeIndex >= 0)
		{
			int next = metas[shapeIndex].nextShapeIndex;
			FreeSlot(shapeIndex);
			shapeIndex = next;
		}
	}

	public int GetShapeCount(int bodyIndex)
	{
		int count = 0;
		for (int shapeIndex = GetFirstShapeIndex(bodyIndex); shapeIndex >= 0; shapeIndex = GetNextShapeIndex(shapeIndex))
			count++;
		return count;
	}

	// Sensor shapes produce overlap events but never an impulse response.
	public bool SetSensor(ShapeId id, bool isSensor)
	{
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
			return false;

		metas[metaIndex].isSensor = isSensor;
		return true;
	}

	// Live material/filter setters. Each validates, returns false for a stale
	// handle or invalid value, and reports through `changed` whether anything
	// actually differed (callers wake the body only on a real change).
	public bool SetFriction(ShapeId id, float value, out bool changed)
	{
		changed = false;
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex) || !(value >= 0.0f && value < float.MaxValue))
			return false;
		changed = metas[metaIndex].friction != value;
		metas[metaIndex].friction = value;
		return true;
	}

	public bool SetRestitution(ShapeId id, float value, out bool changed)
	{
		changed = false;
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex) || !(value >= 0.0f && value < float.MaxValue))
			return false;
		changed = metas[metaIndex].restitution != value;
		metas[metaIndex].restitution = value;
		return true;
	}

	public bool SetFilter(ShapeId id, CollisionFilter filter, out bool changed)
	{
		changed = false;
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
			return false;
		CollisionFilter normalized = filter.Normalized;
		var old = ref metas[metaIndex].filter;
		changed = old.categoryBits != normalized.categoryBits || old.maskBits != normalized.maskBits || old.groupIndex != normalized.groupIndex;
		old = normalized;
		return true;
	}

	public bool SetSensor(ShapeId id, bool isSensor, out bool changed)
	{
		changed = false;
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
			return false;
		changed = metas[metaIndex].isSensor != isSensor;
		metas[metaIndex].isSensor = isSensor;
		return true;
	}

	public bool SetFrictionCombine(ShapeId id, CombineRule rule, out bool changed)
	{
		changed = false;
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex) || (uint8)rule > (uint8)CombineRule.Maximum)
			return false;
		changed = metas[metaIndex].frictionCombine != rule;
		metas[metaIndex].frictionCombine = rule;
		return true;
	}

	public bool SetRestitutionCombine(ShapeId id, CombineRule rule, out bool changed)
	{
		changed = false;
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex) || (uint8)rule > (uint8)CombineRule.Maximum)
			return false;
		changed = metas[metaIndex].restitutionCombine != rule;
		metas[metaIndex].restitutionCombine = rule;
		return true;
	}

	public bool IsSensor(ShapeId id)
	{
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
			return false;
		return metas[metaIndex].isSensor;
	}

	// Per-shape mass density (mass per square meter). Negative values are clamped
	// to zero, which makes the shape contribute no mass.
	public bool SetDensity(ShapeId id, float density)
	{
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
			return false;

		metas[metaIndex].density = density > 0.0f ? density : 0.0f;
		return true;
	}

	public bool TryGetDensity(ShapeId id, out float density)
	{
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
		{
			density = 1.0f;
			return false;
		}
		density = metas[metaIndex].density;
		return true;
	}

	public float GetShapeDensity(int shapeIndex)
	{
		if (shapeIndex < 0 || shapeIndex >= metas.Count || !metas[shapeIndex].active)
			return 1.0f;
		return metas[shapeIndex].density;
	}

	// area * density: the shape's share of the body mass. For an explicit-mass
	// body this is only a distribution weight; for a Density-mode body it is the
	// shape's mass itself.
	public float GetShapeMassWeight(int shapeIndex)
	{
		if (shapeIndex < 0 || shapeIndex >= metas.Count || !metas[shapeIndex].active)
			return 0.0f;
		return GetShapeArea(shapeIndex) * metas[shapeIndex].density;
	}

	// Body-level sensor state used by the narrowphase: a pair is a sensor pair
	// when either body's primary shape is a sensor, matching how body-level
	// collision filters are derived.
	public bool IsFirstShapeSensor(int bodyIndex)
	{
		int shapeIndex = GetFirstShapeIndex(bodyIndex);
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return false;
		return metas[shapeIndex].active && metas[shapeIndex].isSensor;
	}

	public bool TryGetCircleAt(int shapeIndex, out CircleShape shape)
	{
		shape = CircleShape(0.0f);
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return false;
		var meta = ref metas[shapeIndex];
		if (!meta.active || meta.type != .Circle)
			return false;
		shape = circles[meta.poolIndex];
		return true;
	}

	public bool TryGetBoxAt(int shapeIndex, out BoxShape shape)
	{
		shape = BoxShape(0.0f, 0.0f);
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return false;
		var meta = ref metas[shapeIndex];
		if (!meta.active || meta.type != .Box)
			return false;
		shape = boxes[meta.poolIndex];
		return true;
	}

	public bool TryGetCapsuleAt(int shapeIndex, out CapsuleShape shape)
	{
		shape = CapsuleShape();
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return false;
		var meta = ref metas[shapeIndex];
		if (!meta.active || meta.type != .Capsule)
			return false;
		shape = capsules[meta.poolIndex];
		return true;
	}

	public bool TryGetPolygonAt(int shapeIndex, out PolygonShape shape)
	{
		shape = PolygonShape();
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return false;
		var meta = ref metas[shapeIndex];
		if (!meta.active || meta.type != .Polygon)
			return false;
		shape = polygons[meta.poolIndex];
		return true;
	}

	public bool TryGetSegmentAt(int shapeIndex, out SegmentShape shape)
	{
		shape = SegmentShape();
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return false;
		var meta = ref metas[shapeIndex];
		if (!meta.active || meta.type != .Segment)
			return false;
		shape = segments[meta.poolIndex];
		return true;
	}

	public bool TryGetChainAt(int shapeIndex, out ChainShape shape)
	{
		shape = ChainShape();
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return false;
		var meta = ref metas[shapeIndex];
		if (!meta.active || meta.type != .Chain)
			return false;
		shape = chains[meta.poolIndex];
		return true;
	}

	public bool TryGetCircle(ShapeId id, out CircleShape shape)
	{
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
		{
			shape = CircleShape(0.0f);
			return false;
		}
		return TryGetCircleAt(metaIndex, out shape);
	}

	public bool TryGetBox(ShapeId id, out BoxShape shape)
	{
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
		{
			shape = BoxShape(0.0f, 0.0f);
			return false;
		}
		return TryGetBoxAt(metaIndex, out shape);
	}

	public bool TryGetCapsule(ShapeId id, out CapsuleShape shape)
	{
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
		{
			shape = CapsuleShape();
			return false;
		}
		return TryGetCapsuleAt(metaIndex, out shape);
	}

	public bool TryGetPolygon(ShapeId id, out PolygonShape shape)
	{
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
		{
			shape = PolygonShape();
			return false;
		}
		return TryGetPolygonAt(metaIndex, out shape);
	}

	public bool TryGetSegment(ShapeId id, out SegmentShape shape)
	{
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
		{
			shape = SegmentShape();
			return false;
		}
		return TryGetSegmentAt(metaIndex, out shape);
	}

	public bool TryGetChain(ShapeId id, out ChainShape shape)
	{
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
		{
			shape = ChainShape();
			return false;
		}
		return TryGetChainAt(metaIndex, out shape);
	}

	// Area of the shape in square meters; unknown/not-yet-implemented types
	// contribute no mass.
	public float GetShapeArea(int shapeIndex)
	{
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return 0.0f;

		var meta = ref metas[shapeIndex];
		switch (meta.type)
		{
		case .Circle:
			{
				CircleShape circle = circles[meta.poolIndex];
				return PhysicsMath.Pi * circle.radius * circle.radius;
			}
		case .Box:
			{
				BoxShape boxShape = boxes[meta.poolIndex];
				return boxShape.Width * boxShape.Height;
			}
		case .Capsule:
			return capsules[meta.poolIndex].ComputeArea();
		case .Polygon:
			return polygons[meta.poolIndex].ComputeArea();
		case .Segment:
			return segments[meta.poolIndex].ComputeArea();
		case .Chain:
			return chains[meta.poolIndex].ComputeArea();
		default:
			return 0.0f;
		}
	}

	// Body-local centroid of the shape (offsets are stored unrotated).
	public Vector2D GetShapeCentroid(int shapeIndex)
	{
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return .Zero;

		var meta = ref metas[shapeIndex];
		switch (meta.type)
		{
		case .Circle: return circles[meta.poolIndex].offset;
		case .Box: return boxes[meta.poolIndex].offset;
		case .Capsule: return capsules[meta.poolIndex].ComputeCentroid();
		case .Polygon: return polygons[meta.poolIndex].ComputeCentroid();
		case .Segment: return segments[meta.poolIndex].ComputeCentroid();
		case .Chain: return chains[meta.poolIndex].ComputeCentroid();
		default: return .Zero;
		}
	}

	// Inertia about the shape's own centroid for the given shape mass.
	public float GetShapeInertia(int shapeIndex, float shapeMass)
	{
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return 0.0f;

		var meta = ref metas[shapeIndex];
		switch (meta.type)
		{
		case .Circle: return circles[meta.poolIndex].ComputeInertia(shapeMass);
		case .Box: return boxes[meta.poolIndex].ComputeInertia(shapeMass);
		case .Capsule: return capsules[meta.poolIndex].ComputeInertia(shapeMass);
		case .Polygon: return polygons[meta.poolIndex].ComputeInertia(shapeMass);
		case .Segment: return segments[meta.poolIndex].ComputeInertia(shapeMass);
		case .Chain: return chains[meta.poolIndex].ComputeInertia(shapeMass);
		default: return 0.0f;
		}
	}

	public bool TryComputeShapeAABB(int shapeIndex, Vector2D bodyPosition, float bodyRotation, out AABB aabb)
	{
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
		{
			aabb = .(bodyPosition, bodyPosition);
			return false;
		}

		var meta = ref metas[shapeIndex];
		switch (meta.type)
		{
		case .Circle:
			aabb = circles[meta.poolIndex].ComputeAABB(bodyPosition, bodyRotation);
			return true;
		case .Box:
			aabb = boxes[meta.poolIndex].ComputeAABB(bodyPosition, bodyRotation);
			return true;
		case .Capsule:
			aabb = capsules[meta.poolIndex].ComputeAABB(bodyPosition, bodyRotation);
			return true;
		case .Polygon:
			aabb = polygons[meta.poolIndex].ComputeAABB(bodyPosition, bodyRotation);
			return true;
		case .Segment:
			aabb = segments[meta.poolIndex].ComputeAABB(bodyPosition, bodyRotation);
			return true;
		case .Chain:
			aabb = chains[meta.poolIndex].ComputeAABB(bodyPosition, bodyRotation);
			return true;
		default:
			aabb = .(bodyPosition, bodyPosition);
			return true;
		}
	}

	public int AllocateChainVertices(Span<Vector2D> values)
	{
		int count = values.Length;
		if (count <= 0)
			return -1;

		for (int i = 0; i < freeChainStarts.Count; i++)
		{
			if (freeChainCounts[i] < count)
				continue;

			int start = freeChainStarts[i];
			int remaining = freeChainCounts[i] - count;
			if (remaining > 0)
			{
				freeChainStarts[i] = start + count;
				freeChainCounts[i] = remaining;
			}
			else
			{
				freeChainStarts.RemoveAt(i);
				freeChainCounts.RemoveAt(i);
			}

			for (int v = 0; v < count; v++)
				chainVertices[start + v] = values[v];
			return start;
		}

		int newStart = chainVertices.Count;
		for (int v = 0; v < count; v++)
			chainVertices.Add(values[v]);
		return newStart;
	}

	public void FreeChainVertices(int start, int count)
	{
		if (start < 0 || count <= 0)
			return;
		freeChainStarts.Add(start);
		freeChainCounts.Add(count);
	}

	public Vector2D GetChainVertex(int start, int offset)
	{
		int index = start + offset;
		if (start < 0 || index < 0 || index >= chainVertices.Count)
			return .Zero;
		return chainVertices[index];
	}

	private int AllocateMeta(ColliderType type, int bodyIndex, CollisionFilter filter, float restitution, float friction, float density)
	{
		int metaIndex;
		if (freeMetas.Count > 0)
			metaIndex = freeMetas.PopBack();
		else
			metaIndex = metas.Count;

		while (metas.Count <= metaIndex)
			metas.Add(ShapeMeta());
		while (tokens.Count < metas.Count)
			tokens.Add(0);
		tokens[metaIndex] = TokenSource.Next();

		geometryChanged = true;

		var meta = ref metas[metaIndex];
		meta.type = type;
		meta.filter = filter.IsUnset ? CollisionFilter.Default : filter;
		meta.restitution = restitution;
		meta.friction = friction;
		meta.bodyIndex = bodyIndex;
		meta.nextShapeIndex = -1;
		meta.poolIndex = -1;
		meta.active = true;
		meta.isSensor = false;
		meta.reportContacts = false;
		meta.forceThreshold = 0.0f;
		meta.oneWayDirection = .Zero;
		meta.oneWayCos = 0.0f;
		meta.surfaceSpeed = 0.0f;
		meta.effector = .();
		meta.frictionCombine = .Average;
		meta.restitutionCombine = .Average;
		meta.density = density > 0.0f ? density : 0.0f;
		meta.generation++;
		if (meta.generation == 0)
			meta.generation = 1;
		return metaIndex;
	}

	// Appends to the body's list so the first shape added stays the primary
	// shape used by the legacy single-shape narrowphase.
	private void LinkShape(int bodyIndex, int metaIndex)
	{
		EnsureBodyCapacity(bodyIndex + 1);
		metas[metaIndex].bodyIndex = bodyIndex;
		metas[metaIndex].nextShapeIndex = -1;
		metas[metaIndex].colliderIndex = nextColliderIndices[bodyIndex]++;
		metas[metaIndex].localRotation = 0.0f;

		if (firstShapeIndices[bodyIndex] < 0)
		{
			firstShapeIndices[bodyIndex] = metaIndex;
			return;
		}

		int current = firstShapeIndices[bodyIndex];
		while (metas[current].nextShapeIndex >= 0)
			current = metas[current].nextShapeIndex;
		metas[current].nextShapeIndex = metaIndex;
	}

	private void UnlinkShape(int bodyIndex, int metaIndex)
	{
		if (bodyIndex < 0 || bodyIndex >= firstShapeIndices.Count)
			return;

		if (firstShapeIndices[bodyIndex] == metaIndex)
		{
			firstShapeIndices[bodyIndex] = metas[metaIndex].nextShapeIndex;
			return;
		}

		int current = firstShapeIndices[bodyIndex];
		while (current >= 0)
		{
			int next = metas[current].nextShapeIndex;
			if (next == metaIndex)
			{
				metas[current].nextShapeIndex = metas[metaIndex].nextShapeIndex;
				return;
			}
			current = next;
		}
	}

	private void FreeSlot(int metaIndex)
	{
		var meta = ref metas[metaIndex];
		UnlinkShape(meta.bodyIndex, metaIndex);
		geometryChanged = true;

		switch (meta.type)
		{
		case .Circle: freeCircles.Add(meta.poolIndex);
		case .Box: freeBoxes.Add(meta.poolIndex);
		case .Capsule: freeCapsules.Add(meta.poolIndex);
		case .Polygon: freePolygons.Add(meta.poolIndex);
		case .Segment: freeSegments.Add(meta.poolIndex);
		case .Chain:
			{
				ChainShape chain = chains[meta.poolIndex];
				if (chain.start >= 0)
					FreeChainVertices(chain.start, chain.count);
				freeChains.Add(meta.poolIndex);
			}
		default: break;
		}

		meta.type = .None;
		meta.active = false;
		meta.isSensor = false;
		meta.reportContacts = false;
		meta.forceThreshold = 0.0f;
		meta.oneWayDirection = .Zero;
		meta.oneWayCos = 0.0f;
		meta.surfaceSpeed = 0.0f;
		meta.effector = .();
		meta.density = 1.0f;
		meta.bodyIndex = -1;
		meta.nextShapeIndex = -1;
		meta.poolIndex = -1;
		meta.generation++;
		if (meta.generation == 0)
			meta.generation = 1;

		freeMetas.Add(metaIndex);
	}
}


// ---------------------------------------------------------------------------
// src/Collision/AABBTree.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Collision;

// Dynamic AABB tree (Box2D-style): leaves hold caller-supplied fat AABBs plus an
// integer user value, insertion picks the sibling with a surface-area heuristic,
// and every insert/remove walks back up applying AVL-style rotations. All ties
// break toward a fixed child, so the structure is a pure function of the call
// sequence. Node arrays only grow while the tree is being populated; queries and
// Move() calls reuse their buffers.
public class AABBTree
{
	private List<AABB> nodeBounds = new .() ~ delete _;
	private List<int> parents = new .() ~ delete _;
	private List<int> children1 = new .() ~ delete _;
	private List<int> children2 = new .() ~ delete _;
	private List<int> heights = new .() ~ delete _;
	private List<int> userValues = new .() ~ delete _;
	private List<int> stack = new .() ~ delete _;
	private int root = -1;
	private int freeList = -1;
	private int leafCount;

	public int LeafCount => leafCount;
	public bool IsEmpty => root == -1;
	public int Height => root == -1 ? 0 : heights[root];

	// Node slots, free ones included; TryGetNodeBounds skips those.
	public int NodeCapacity => nodeBounds.Count;

	public bool TryGetNodeBounds(int node, out AABB bounds)
	{
		bounds = nodeBounds[node];
		return heights[node] >= 0;
	}

	public int GetBufferCapacity()
	{
		return nodeBounds.Capacity + parents.Capacity + children1.Capacity + children2.Capacity
			+ heights.Capacity + userValues.Capacity + stack.Capacity;
	}

	public AABB GetBounds(int proxy)
	{
		return nodeBounds[proxy];
	}

	public void Clear()
	{
		nodeBounds.Clear();
		parents.Clear();
		children1.Clear();
		children2.Clear();
		heights.Clear();
		userValues.Clear();
		root = -1;
		freeList = -1;
		leafCount = 0;
	}

	// Inserts a leaf and returns its proxy handle (a node index).
	public int CreateProxy(AABB bounds, int userValue)
	{
		int leaf = AllocateLeaf(bounds, userValue);
		InsertLeaf(leaf);
		return leaf;
	}

	public void DestroyProxy(int proxy)
	{
		RemoveLeaf(proxy);
		FreeNode(proxy);
		leafCount--;
	}

	public void MoveProxy(int proxy, AABB bounds)
	{
		RemoveLeaf(proxy);
		nodeBounds[proxy] = bounds;
		InsertLeaf(proxy);
	}

	// Bulk insert in O(n log n). On an empty tree the leaves are built top-down by
	// median split (axis of larger centre spread, ties broken on user value);
	// otherwise they are inserted one by one in list order.
	// shortcut: a non-empty tree falls back to incremental inserts, upgrade to a
	// full rebuild if a huge static batch is ever added after the first step.
	// The list holds leaves made by AllocateLeaf; it is reordered in place.
	public void BulkInsert(List<int> leaves)
	{
		if (leaves.Count == 0)
			return;

		if (root != -1)
		{
			for (int leaf in leaves)
				InsertLeaf(leaf);
			return;
		}

		root = Build(leaves, 0, leaves.Count);
		parents[root] = -1;
	}

	// Creates a leaf without linking it into the tree (see BulkInsert).
	public int AllocateLeaf(AABB bounds, int userValue)
	{
		int node = AllocateNode();
		nodeBounds[node] = bounds;
		userValues[node] = userValue;
		heights[node] = 0;
		leafCount++;
		return node;
	}

	// Appends the user value of every leaf whose fat bounds overlap region.
	public void QueryAABB(AABB region, List<int> results)
	{
		if (root == -1)
			return;

		stack.Clear();
		stack.Add(root);
		while (stack.Count > 0)
		{
			int node = stack.PopBack();
			if (!nodeBounds[node].Overlaps(region))
				continue;

			if (children1[node] == -1)
			{
				results.Add(userValues[node]);
			}
			else
			{
				stack.Add(children2[node]);
				stack.Add(children1[node]);
			}
		}
	}

	// Appends the user value of every leaf whose fat bounds touch the segment
	// start -> end. Candidates only; the caller refines against real shapes.
	public void QueryRay(Vector2D start, Vector2D end, List<int> results)
	{
		if (root == -1)
			return;

		AABB segmentBounds = .(Vector2D.Min(start, end), Vector2D.Max(start, end));
		Vector2D delta = end - start;
		Vector2D normal = .(-delta.y, delta.x);
		Vector2D absNormal = .(Math.Abs(normal.x), Math.Abs(normal.y));

		stack.Clear();
		stack.Add(root);
		while (stack.Count > 0)
		{
			int node = stack.PopBack();
			AABB bounds = nodeBounds[node];
			if (!bounds.Overlaps(segmentBounds))
				continue;

			// Separating-axis test against the segment's normal.
			Vector2D center = bounds.Center;
			Vector2D extents = bounds.Extents;
			Vector2D offset = start - center;
			float separation = Math.Abs(normal.x * offset.x + normal.y * offset.y);
			if (separation > absNormal.x * extents.x + absNormal.y * extents.y)
				continue;

			if (children1[node] == -1)
			{
				results.Add(userValues[node]);
			}
			else
			{
				stack.Add(children2[node]);
				stack.Add(children1[node]);
			}
		}
	}

	private int AllocateNode()
	{
		if (freeList != -1)
		{
			int node = freeList;
			freeList = parents[node];
			parents[node] = -1;
			children1[node] = -1;
			children2[node] = -1;
			heights[node] = 0;
			return node;
		}

		nodeBounds.Add(default);
		parents.Add(-1);
		children1.Add(-1);
		children2.Add(-1);
		heights.Add(0);
		userValues.Add(-1);
		return nodeBounds.Count - 1;
	}

	private void FreeNode(int node)
	{
		parents[node] = freeList;
		heights[node] = -1;
		freeList = node;
	}

	private int Build(List<int> leaves, int start, int end)
	{
		if (end - start == 1)
		{
			int only = leaves[start];
			parents[only] = -1;
			return only;
		}

		AABB centers = .(.(float.MaxValue, float.MaxValue), .(-float.MaxValue, -float.MaxValue));
		for (int i = start; i < end; i++)
		{
			Vector2D center = nodeBounds[leaves[i]].Center;
			centers.min = Vector2D.Min(centers.min, center);
			centers.max = Vector2D.Max(centers.max, center);
		}

		int axis = (centers.max.x - centers.min.x) >= (centers.max.y - centers.min.y) ? 0 : 1;
		int middle = start + (end - start) / 2;
		SelectNth(leaves, start, end - 1, middle, axis);

		int left = Build(leaves, start, middle);
		int right = Build(leaves, middle, end);
		int node = AllocateNode();
		children1[node] = left;
		children2[node] = right;
		parents[left] = node;
		parents[right] = node;
		heights[node] = 1 + Math.Max(heights[left], heights[right]);
		nodeBounds[node] = nodeBounds[left].Combined(nodeBounds[right]);
		return node;
	}

	private bool LeafLess(int a, int b, int axis)
	{
		float ca = axis == 0 ? nodeBounds[a].Center.x : nodeBounds[a].Center.y;
		float cb = axis == 0 ? nodeBounds[b].Center.x : nodeBounds[b].Center.y;
		if (ca != cb)
			return ca < cb;
		return userValues[a] < userValues[b];
	}

	// Quickselect with a total order (centre, user value), so no equal keys exist.
	// shortcut: median-of-three pivot, adversarial input is O(n^2), upgrade to
	// introselect if untrusted layouts ever feed the bulk build.
	private void SelectNth(List<int> leaves, int low, int high, int nth, int axis)
	{
		var low;
		var high;
		while (low < high)
		{
			int mid = low + (high - low) / 2;
			if (LeafLess(leaves[mid], leaves[low], axis)) Swap(leaves, mid, low);
			if (LeafLess(leaves[high], leaves[low], axis)) Swap(leaves, high, low);
			if (LeafLess(leaves[high], leaves[mid], axis)) Swap(leaves, high, mid);

			// Two elements are already ordered by the three swaps above.
			if (high - low < 2)
				return;

			int pivotIndex = high - 1;
			Swap(leaves, mid, pivotIndex);
			int pivot = leaves[pivotIndex];
			int store = low;
			for (int i = low; i < pivotIndex; i++)
			{
				if (LeafLess(leaves[i], pivot, axis))
				{
					Swap(leaves, i, store);
					store++;
				}
			}
			Swap(leaves, store, pivotIndex);

			if (store == nth)
				return;
			if (nth < store)
				high = store - 1;
			else
				low = store + 1;
		}
	}

	private static void Swap(List<int> list, int a, int b)
	{
		int temp = list[a];
		list[a] = list[b];
		list[b] = temp;
	}

	private void InsertLeaf(int leaf)
	{
		parents[leaf] = -1;
		if (root == -1)
		{
			root = leaf;
			return;
		}

		AABB leafBounds = nodeBounds[leaf];
		int index = root;
		while (children1[index] != -1)
		{
			int child1 = children1[index];
			int child2 = children2[index];

			float area = nodeBounds[index].Perimeter;
			float combinedArea = nodeBounds[index].Combined(leafBounds).Perimeter;
			float cost = 2.0f * combinedArea;
			float inheritance = 2.0f * (combinedArea - area);

			float cost1 = DescentCost(child1, leafBounds) + inheritance;
			float cost2 = DescentCost(child2, leafBounds) + inheritance;
			if (cost < cost1 && cost < cost2)
				break;

			index = cost1 < cost2 ? child1 : child2;
		}

		int sibling = index;
		int oldParent = parents[sibling];
		int newParent = AllocateNode();
		parents[newParent] = oldParent;
		nodeBounds[newParent] = leafBounds.Combined(nodeBounds[sibling]);
		heights[newParent] = heights[sibling] + 1;

		if (oldParent != -1)
		{
			if (children1[oldParent] == sibling)
				children1[oldParent] = newParent;
			else
				children2[oldParent] = newParent;
		}
		else
		{
			root = newParent;
		}

		children1[newParent] = sibling;
		children2[newParent] = leaf;
		parents[sibling] = newParent;
		parents[leaf] = newParent;

		Refit(parents[leaf]);
	}

	private float DescentCost(int child, AABB leafBounds)
	{
		float combined = leafBounds.Combined(nodeBounds[child]).Perimeter;
		if (children1[child] == -1)
			return combined;
		return combined - nodeBounds[child].Perimeter;
	}

	private void RemoveLeaf(int leaf)
	{
		if (leaf == root)
		{
			root = -1;
			return;
		}

		int parent = parents[leaf];
		int grandParent = parents[parent];
		int sibling = children1[parent] == leaf ? children2[parent] : children1[parent];

		if (grandParent != -1)
		{
			if (children1[grandParent] == parent)
				children1[grandParent] = sibling;
			else
				children2[grandParent] = sibling;
			parents[sibling] = grandParent;
			FreeNode(parent);
			Refit(grandParent);
		}
		else
		{
			root = sibling;
			parents[sibling] = -1;
			FreeNode(parent);
		}
	}

	// Walks from index to the root, rotating where unbalanced and refreshing
	// heights and bounds.
	private void Refit(int start)
	{
		int index = start;
		while (index != -1)
		{
			index = Balance(index);
			int child1 = children1[index];
			int child2 = children2[index];
			heights[index] = 1 + Math.Max(heights[child1], heights[child2]);
			nodeBounds[index] = nodeBounds[child1].Combined(nodeBounds[child2]);
			index = parents[index];
		}
	}

	private void ReplaceInParent(int oldNode, int newNode)
	{
		int parent = parents[newNode];
		if (parent == -1)
			root = newNode;
		else if (children1[parent] == oldNode)
			children1[parent] = newNode;
		else
			children2[parent] = newNode;
	}

	private int Balance(int a)
	{
		if (children1[a] == -1 || heights[a] < 2)
			return a;

		int b = children1[a];
		int c = children2[a];
		int balance = heights[c] - heights[b];

		if (balance > 1)
		{
			// Rotate C up.
			int f = children1[c];
			int g = children2[c];
			children1[c] = a;
			parents[c] = parents[a];
			parents[a] = c;
			ReplaceInParent(a, c);

			if (heights[f] > heights[g])
			{
				children2[c] = f;
				children2[a] = g;
				parents[g] = a;
				nodeBounds[a] = nodeBounds[b].Combined(nodeBounds[g]);
				nodeBounds[c] = nodeBounds[a].Combined(nodeBounds[f]);
				heights[a] = 1 + Math.Max(heights[b], heights[g]);
				heights[c] = 1 + Math.Max(heights[a], heights[f]);
			}
			else
			{
				children2[c] = g;
				children2[a] = f;
				parents[f] = a;
				nodeBounds[a] = nodeBounds[b].Combined(nodeBounds[f]);
				nodeBounds[c] = nodeBounds[a].Combined(nodeBounds[g]);
				heights[a] = 1 + Math.Max(heights[b], heights[f]);
				heights[c] = 1 + Math.Max(heights[a], heights[g]);
			}
			return c;
		}

		if (balance < -1)
		{
			// Rotate B up.
			int d = children1[b];
			int e = children2[b];
			children1[b] = a;
			parents[b] = parents[a];
			parents[a] = b;
			ReplaceInParent(a, b);

			if (heights[d] > heights[e])
			{
				children2[b] = d;
				children1[a] = e;
				parents[e] = a;
				nodeBounds[a] = nodeBounds[c].Combined(nodeBounds[e]);
				nodeBounds[b] = nodeBounds[a].Combined(nodeBounds[d]);
				heights[a] = 1 + Math.Max(heights[c], heights[e]);
				heights[b] = 1 + Math.Max(heights[a], heights[d]);
			}
			else
			{
				children2[b] = e;
				children1[a] = d;
				parents[d] = a;
				nodeBounds[a] = nodeBounds[c].Combined(nodeBounds[d]);
				nodeBounds[b] = nodeBounds[a].Combined(nodeBounds[e]);
				heights[a] = 1 + Math.Max(heights[c], heights[d]);
				heights[b] = 1 + Math.Max(heights[a], heights[e]);
			}
			return b;
		}

		return a;
	}
}


// ---------------------------------------------------------------------------
// src/Collision/BroadphaseSAP.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Collision;

// One-dimensional sweep-and-prune broadphase. Body AABBs (expanded by
// BroadphaseMargin) are kept in an insertion-sorted list keyed by the interval's
// minimum X. Because positions change little between ticks, the list stays
// almost sorted and each update costs O(n + inversions) instead of a resort.
//
// The sweep walks the sorted list, breaks as soon as a later interval starts
// past the current interval's maximum X, tests Y overlap, applies
// CollisionFilter.ShouldCollide plus the static/sleeping culling rules, and emits
// canonical uint64 pairs with the lower body slot index in the high half. The
// emitted list is insertion-sorted by pair key so the narrowphase input is
// independent of insertion and X order.
//
// Pairs are keyed by slot index rather than BodyId: the caller (PhysicsWorld)
// resolves the handles for the current tick, so pairs never survive a body
// destruction long enough to alias a reused slot.
public class BroadphaseSAP
{
	// Candidate pairs from the last Update(): ascending canonical pair keys.
	public List<uint64> pairs = new .() ~ delete _;

	// Body slot indices currently tracked, sorted by their expanded minX.
	private List<int> order = new .() ~ delete _;

	// Per-slot proxies mirrored from BodyStorage. Indexed by body slot index.
	private List<bool> inOrder = new .() ~ delete _;
	private List<float> minXs = new .() ~ delete _;
	private List<float> maxXs = new .() ~ delete _;
	private List<float> minYs = new .() ~ delete _;
	private List<float> maxYs = new .() ~ delete _;
	private List<bool> bodyStatic = new .() ~ delete _;
	private List<bool> bodySleeping = new .() ~ delete _;
	private List<CollisionFilter> bodyFilters = new .() ~ delete _;

	public int PairCount => pairs.Count;

	// Canonical pair key: lower slot index in the high half, higher in the low
	// half, matching ContactManifold.ComputePairKey's packing.
	public static uint64 MakePairKey(int indexA, int indexB)
	{
		uint32 lowIndex = indexA <= indexB ? (uint32)indexA : (uint32)indexB;
		uint32 highIndex = indexA <= indexB ? (uint32)indexB : (uint32)indexA;
		return ((uint64)lowIndex << 32) | (uint64)highIndex;
	}

	public static int PairLowIndex(uint64 pairKey)
	{
		return (int)(pairKey >> 32);
	}

	public static int PairHighIndex(uint64 pairKey)
	{
		return (int)(pairKey & 0xFFFFFFFF);
	}

	// Rebuilds the sorted interval list from the storage's current AABBs, flags
	// and collision filters, then emits all candidate pairs. Zero steady-state
	// allocations: every list keeps its capacity across ticks.
	public void Update(BodyStorage storage)
	{
		Update(storage, null);
	}

	// With joints, any enabled joint between the two bodies that cleared its
	// CollideConnected flag drops the pair before narrowphase.
	public void Update(BodyStorage storage, JointStorage joints)
	{
		int slotCount = storage.generations.Count;
		EnsureCapacity(slotCount);

		float margin = PhysicsSettings.BroadphaseMargin;

		// 1. Drop entries that were destroyed or lost their last shape.
		int writeIndex = 0;
		for (int readIndex = 0; readIndex < order.Count; readIndex++)
		{
			int index = order[readIndex];
			if (!IsEligible(storage, index))
			{
				inOrder[index] = false;
				continue;
			}

			order[writeIndex] = index;
			writeIndex++;
		}
		order.Resize(writeIndex);

		// 2. Append bodies that became eligible since the previous update.
		for (int index = 0; index < slotCount; index++)
		{
			if (inOrder[index] || !IsEligible(storage, index))
				continue;

			inOrder[index] = true;
			order.Add(index);
		}

		// 3. Refresh the per-body proxies from the storage state.
		for (int i = 0; i < order.Count; i++)
		{
			int index = order[i];
			AABB aabb = storage.bodyAABBs[index];

			minXs[index] = aabb.min.x - margin;
			maxXs[index] = aabb.max.x + margin;
			minYs[index] = aabb.min.y - margin;
			maxYs[index] = aabb.max.y + margin;
			bodyStatic[index] = storage.flags[index].HasFlag(.IsStatic);
			bodySleeping[index] = storage.flags[index].HasFlag(.IsSleeping);
			bodyFilters[index] = storage.GetCollisionFilter(index);
		}

		// 4. Insertion sort by expanded minX. Ties break on slot index so the
		// order is a pure function of the simulation state.
		for (int i = 1; i < order.Count; i++)
		{
			int current = order[i];
			float key = minXs[current];
			int j = i - 1;

			while (j >= 0)
			{
				int other = order[j];
				if (minXs[other] < key || (minXs[other] == key && other < current))
					break;

				order[j + 1] = other;
				j--;
			}

			order[j + 1] = current;
		}

		// 5. Sweep the sorted intervals, cull the impossible pairs, emit the rest.
		pairs.Clear();
		for (int i = 0; i < order.Count; i++)
		{
			int indexA = order[i];
			float maxXA = maxXs[indexA];
			float minYA = minYs[indexA];
			float maxYA = maxYs[indexA];
			bool staticA = bodyStatic[indexA];
			bool sleepingA = bodySleeping[indexA];
			CollisionFilter filterA = bodyFilters[indexA];

			for (int j = i + 1; j < order.Count; j++)
			{
				int indexB = order[j];

				// The list is sorted by minX, so every later interval starts at
				// or after this one and the sweep can stop at the first gap.
				if (minXs[indexB] > maxXA)
					break;

				if (minYA > maxYs[indexB] || maxYA < minYs[indexB])
					continue;

				bool staticB = bodyStatic[indexB];
				bool sleepingB = bodySleeping[indexB];

				// Static bodies never move relative to each other.
				if (staticA && staticB)
					continue;

				// Sleeping bodies only need a pair when an awake dynamic body
				// could touch them; sleeping-vs-sleeping and sleeping-vs-static
				// cannot wake either side.
				if (sleepingA && (sleepingB || staticB))
					continue;
				if (sleepingB && staticA)
					continue;

				if (!filterA.ShouldCollide(bodyFilters[indexB]))
					continue;

				// Joints with collideConnected == false suppress the pair.
				if (joints != null && joints.SuppressesContact(indexA, indexB))
					continue;

				pairs.Add(MakePairKey(indexA, indexB));
			}
		}

		// 6. Deterministic output order for the narrowphase consumer.
		InsertionSortPairs();
	}

	// Sum of the reusable list capacities, used by the zero-allocation check.
	public int GetBufferCapacity()
	{
		return pairs.Capacity + order.Capacity + inOrder.Capacity
			+ minXs.Capacity + maxXs.Capacity + minYs.Capacity + maxYs.Capacity
			+ bodyStatic.Capacity + bodySleeping.Capacity + bodyFilters.Capacity;
	}

	// Clears the broadphase after a snapshot restore so the next Update rebuilds
	// from the restored slots instead of trusting stale sorted entries.
	public void Clear()
	{
		pairs.Clear();
		order.Clear();
		for (int i = 0; i < inOrder.Count; i++)
			inOrder[i] = false;
	}

	private static bool IsEligible(BodyStorage storage, int index)
	{
		return index >= 0 && index < storage.generations.Count
			&& storage.active[index]
			&& storage.colliderTypes[index] != .None
			&& !storage.flags[index].HasFlag(.OutOfWorld);
	}

	private void EnsureCapacity(int slotCount)
	{
		while (inOrder.Count < slotCount)
		{
			inOrder.Add(false);
			minXs.Add(0.0f);
			maxXs.Add(0.0f);
			minYs.Add(0.0f);
			maxYs.Add(0.0f);
			bodyStatic.Add(false);
			bodySleeping.Add(false);
			bodyFilters.Add(CollisionFilter.Default);
		}
	}

	private void InsertionSortPairs()
	{
		for (int i = 1; i < pairs.Count; i++)
		{
			uint64 current = pairs[i];
			int j = i - 1;

			while (j >= 0 && pairs[j] > current)
			{
				pairs[j + 1] = pairs[j];
				j--;
			}

			pairs[j + 1] = current;
		}
	}
}


// ---------------------------------------------------------------------------
// src/Collision/BroadphaseTree.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Collision;

public enum BroadphaseKind
{
	// One-dimensional sweep-and-prune over every body (BroadphaseSAP).
	SAP,
	// Separate static and dynamic AABB trees (BroadphaseTree).
	Tree
}

// Tree broadphase with the same pair interface as BroadphaseSAP. Bodies live in
// one of two AABBTrees (static / non-static) keyed by body slot; a proxy stores a
// fat AABB (the SAP interval, BroadphaseMargin around the body, plus FatSlack)
// and is only reinserted once the exact interval leaves it. Candidates from the
// tree are re-tested against the exact interval, so the emitted pair set equals
// SAP's, and the final heap sort gives the same ascending canonical pairKey order.
public class BroadphaseTree
{
	// Extra room around the SAP interval before a proxy must be reinserted.
	public const float FatSlack = 0.15f;

	public List<uint64> pairs = new .() ~ delete _;
	public int PairCount => pairs.Count;

	public AABBTree staticTree = new .() ~ delete _;
	public AABBTree dynamicTree = new .() ~ delete _;

	private BodyStorage queryStorage;
	private List<int> proxies = new .() ~ delete _;
	// 0 = not in a tree, 1 = static tree, 2 = dynamic tree.
	private List<uint8> kinds = new .() ~ delete _;
	private List<int> candidates = new .() ~ delete _;
	private List<int> bulkLeaves = new .() ~ delete _;

	public void Update(BodyStorage storage)
	{
		Update(storage, null);
	}

	public void Update(BodyStorage storage, JointStorage joints)
	{
		Sync(storage);
		int slotCount = storage.generations.Count;
		float margin = PhysicsSettings.BroadphaseMargin;

		// 2. Every non-static body asks both trees; slot order x sorted output
		// keeps the result independent of tree shape.
		pairs.Clear();
		for (int slot = 0; slot < slotCount; slot++)
		{
			if (kinds[slot] != 2)
				continue;

			AABB exactA = Exact(storage, slot, margin);
			bool sleepingA = storage.flags[slot].HasFlag(.IsSleeping);
			CollisionFilter filterA = storage.GetCollisionFilter(slot);

			candidates.Clear();
			dynamicTree.QueryAABB(exactA, candidates);
			staticTree.QueryAABB(exactA, candidates);

			for (int other in candidates)
			{
				if (other == slot || !exactA.Overlaps(Exact(storage, other, margin)))
					continue;

				bool otherStatic = kinds[other] == 1;
				// Each dynamic pair is found from both sides; keep the lower slot.
				if (!otherStatic && other < slot)
					continue;

				// Sleeping bodies only pair with an awake non-static partner.
				if (sleepingA && (otherStatic || storage.flags[other].HasFlag(.IsSleeping)))
					continue;

				if (!filterA.ShouldCollide(storage.GetCollisionFilter(other)))
					continue;

				if (joints != null && joints.SuppressesContact(slot, other))
					continue;

				pairs.Add(BroadphaseSAP.MakePairKey(slot, other));
			}
		}

		HeapSort<uint64>(pairs);
	}

	// Brings every proxy in line with its body (storage.bodyAABBs must be current)
	// without generating pairs; queries use this between steps.
	public void Sync(BodyStorage storage)
	{
		queryStorage = storage;
		int slotCount = storage.generations.Count;
		while (proxies.Count < slotCount)
		{
			proxies.Add(-1);
			kinds.Add(0);
		}

		float margin = PhysicsSettings.BroadphaseMargin;

		// A restored snapshot may hold fewer slots than were ever proxied.
		for (int slot = slotCount; slot < proxies.Count; slot++)
			Remove(slot);

		// 1. Bring every proxy in line with its body: add, remove, switch tree,
		// or reinsert when the exact interval escaped the fat bounds.
		bulkLeaves.Clear();
		for (int slot = 0; slot < slotCount; slot++)
		{
			if (!IsEligible(storage, slot))
			{
				Remove(slot);
				continue;
			}

			uint8 want = storage.flags[slot].HasFlag(.IsStatic) ? 1 : 2;
			AABB exact = Exact(storage, slot, margin);
			AABBTree tree = want == 1 ? staticTree : dynamicTree;

			if (kinds[slot] == want)
			{
				if (!tree.GetBounds(proxies[slot]).Contains(exact))
					tree.MoveProxy(proxies[slot], exact.Expanded(FatSlack));
				continue;
			}

			Remove(slot);
			kinds[slot] = want;
			if (want == 1)
			{
				proxies[slot] = tree.AllocateLeaf(exact.Expanded(FatSlack), slot);
				bulkLeaves.Add(proxies[slot]);
			}
			else
			{
				proxies[slot] = tree.CreateProxy(exact.Expanded(FatSlack), slot);
			}
		}
		staticTree.BulkInsert(bulkLeaves);
	}

	// Slots whose tight body AABB overlaps region, ascending. Valid after Update().
	public void QueryAABB(AABB region, List<int> slots)
	{
		slots.Clear();
		dynamicTree.QueryAABB(region, slots);
		staticTree.QueryAABB(region, slots);

		int write = 0;
		for (int read = 0; read < slots.Count; read++)
		{
			if (queryStorage.bodyAABBs[slots[read]].Overlaps(region))
				slots[write++] = slots[read];
		}
		slots.Resize(write);
		HeapSort<int>(slots);
	}

	// Slots whose fat proxy touches the segment (candidates for a ray cast), ascending.
	public void QueryRay(Vector2D start, Vector2D end, List<int> slots)
	{
		slots.Clear();
		dynamicTree.QueryRay(start, end, slots);
		staticTree.QueryRay(start, end, slots);
		HeapSort<int>(slots);
	}

	public int GetBufferCapacity()
	{
		return pairs.Capacity + proxies.Capacity + kinds.Capacity + candidates.Capacity
			+ bulkLeaves.Capacity + staticTree.GetBufferCapacity() + dynamicTree.GetBufferCapacity();
	}

	private static AABB Exact(BodyStorage storage, int slot, float margin)
	{
		AABB aabb = storage.bodyAABBs[slot];
		return .(.(aabb.min.x - margin, aabb.min.y - margin), .(aabb.max.x + margin, aabb.max.y + margin));
	}

	private void Remove(int slot)
	{
		if (kinds[slot] == 0)
			return;

		(kinds[slot] == 1 ? staticTree : dynamicTree).DestroyProxy(proxies[slot]);
		kinds[slot] = 0;
		proxies[slot] = -1;
	}

	private static bool IsEligible(BodyStorage storage, int index)
	{
		return storage.active[index]
			&& storage.colliderTypes[index] != .None
			&& !storage.flags[index].HasFlag(.OutOfWorld);
	}

	// In-place, allocation-free O(n log n) sort.
	public static void HeapSort<T>(List<T> list) where bool : operator T < T
	{
		int count = list.Count;
		for (int start = count / 2 - 1; start >= 0; start--)
			SiftDown<T>(list, start, count);
		for (int end = count - 1; end > 0; end--)
		{
			T temp = list[0];
			list[0] = list[end];
			list[end] = temp;
			SiftDown<T>(list, 0, end);
		}
	}

	private static void SiftDown<T>(List<T> list, int start, int count) where bool : operator T < T
	{
		int root = start;
		while (true)
		{
			int child = root * 2 + 1;
			if (child >= count)
				return;
			if (child + 1 < count && list[child] < list[child + 1])
				child++;
			if (!(list[root] < list[child]))
				return;
			T temp = list[root];
			list[root] = list[child];
			list[child] = temp;
			root = child;
		}
	}
}


// ---------------------------------------------------------------------------
// src/Collision/CollisionDetector.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Collision;

// Narrowphase for every solid collider primitive. Every pair is dispatched in a
// canonical order (typeA <= typeB, then body index) and the result is mirrored
// back to the caller's order afterwards, so Detect(A, B) and Detect(B, A) run
// exactly the same arithmetic and differ only by swapped body handles and a
// negated normal. The manifold normal always points from bodyB toward bodyA.
//
// Chain bodies are decomposed into AABB-filtered segment sub-manifolds, each
// stamped with a deterministic (shapeIndex, segmentIndex) subKey and using the
// adjacent chain vertices as ghost neighbours so contact normals never snag on
// an internal seam.
public static class CollisionDetector
{
	private const float Epsilon = 0.00001f;
	private const float ParallelTolerance = 0.0001f;

	// Capsules need a wider parallelism margin than exact geometry. Two capsule
	// sides that are within a couple of degrees are a line contact in practice,
	// and emitting both endpoints stops them rocking forever between the 2-point
	// parallel branch and the 1-point closest-feature branch (which otherwise
	// keeps settled capsule piles permanently above the sleep tolerance).
	private const float CapsuleSideTolerance = 0.05f;
	private const float CapsuleFaceTolerance = 0.05f;
	private const float NormalTieTolerance = 0.00001f;
	private const float GhostTolerance = 0.0001f;

	// Feature slots used to build stable contact feature ids.
	private const uint32 FeaturePoint = 0;

	// Canonical pair after the type/body-index ordering swap. The dispatch
	// routines always work on (indexA, typeA) <= (indexB, typeB) and the saved
	// caller order is restored on the finished manifold.
	// One collider of one body.
	private struct Part
	{
		public int body;
		public int shape;
	}

	private struct CanonicalPair
	{
		public BodyId canonicalA;
		public BodyId canonicalB;
		public Part a;
		public Part b;
		public ColliderType typeA;
		public ColliderType typeB;
		public bool swapped;
		public uint64 pairKey;
	}

	// Convex polygon in world space, used by the polygon SAT and by the segment
	// routines (a box is converted to the same representation).
	private struct WorldPolygon
	{
		public int count;
		public float radius;
		public Vector2D center;
		public Vector2D[PolygonShape.MaxVertices] vertices;
		public Vector2D[PolygonShape.MaxVertices] normals;

		public static WorldPolygon FromPolygon(PolygonShape shape, Vector2D bodyPosition, float rotation)
		{
			WorldPolygon result = .();
			if (!shape.IsValid())
				return result;

			result.count = shape.count;
			result.radius = shape.radius;
			Vector2D sum = .Zero;
			for (int i = 0; i < shape.count; i++)
			{
				Vector2D world = bodyPosition + shape.vertices[i].Rotate(rotation);
				result.vertices[i] = world;
				result.normals[i] = shape.normals[i].Rotate(rotation);
				sum += world;
			}
			result.center = sum / (float)shape.count;
			return result;
		}

		public static WorldPolygon FromOrientedBox(Vector2D center, float rotation, Vector2D halfExtents)
		{
			WorldPolygon result = .();
			result.count = 4;

			float cos = PhysicsMath.Cos(rotation);
			float sin = PhysicsMath.Sin(rotation);
			Vector2D axisX = .(cos, sin);
			Vector2D axisY = .(-sin, cos);
			Vector2D extentX = axisX * halfExtents.x;
			Vector2D extentY = axisY * halfExtents.y;

			result.vertices[0] = center - extentX - extentY;
			result.vertices[1] = center + extentX - extentY;
			result.vertices[2] = center + extentX + extentY;
			result.vertices[3] = center - extentX + extentY;
			result.center = center;

			for (int i = 0; i < 4; i++)
			{
				Vector2D edge = result.vertices[(i + 1) % 4] - result.vertices[i];
				result.normals[i] = .(edge.y, -edge.x).Normalized;
			}
			return result;
		}

		public float ProjectRadius(Vector2D axis)
		{
			float result = -float.MaxValue;
			for (int i = 0; i < count; i++)
			{
				float projection = Vector2D.Dot(vertices[i] - center, axis);
				if (projection > result)
					result = projection;
			}
			return result;
		}
	}

	private struct AxisTest
	{
		public bool overlaps;
		public float penetration;
		public Vector2D normal;
	}

	// Orthonormal box frame used by the box-box and box-capsule routines.
	private struct OBB
	{
		public Vector2D center;
		public Vector2D axisX;
		public Vector2D axisY;
		public Vector2D halfExtents;

		public static OBB Create(Vector2D center, float rotation, Vector2D halfExtents)
		{
			float cos = PhysicsMath.Cos(rotation);
			float sin = PhysicsMath.Sin(rotation);

			OBB result;
			result.center = center;
			result.axisX = .(cos, sin);
			result.axisY = .(-sin, cos);
			result.halfExtents = halfExtents;
			return result;
		}

		public float ProjectRadius(Vector2D direction)
		{
			return Math.Abs(Vector2D.Dot(direction, axisX)) * halfExtents.x
				+ Math.Abs(Vector2D.Dot(direction, axisY)) * halfExtents.y;
		}

		public Vector2D ToLocal(Vector2D world)
		{
			Vector2D delta = world - center;
			return .(Vector2D.Dot(delta, axisX), Vector2D.Dot(delta, axisY));
		}

		public Vector2D ToWorld(Vector2D local)
		{
			return center + axisX * local.x + axisY * local.y;
		}
	}

	// The deepest manifold over every collider pair of the two bodies.
	public static bool Detect(BodyStorage storage, BodyId bodyA, BodyId bodyB, out ContactManifold manifold)
	{
		manifold = .();
		bool found = false;
		DetectColliders(storage, bodyA, bodyB, null, ref manifold, ref found);
		return found;
	}

	private static int DetectColliders(BodyStorage storage, BodyId bodyA, BodyId bodyB, List<ContactManifold> manifolds,
		ref ContactManifold best, ref bool found)
	{
		int indexA;
		int indexB;
		if (!storage.TryGetIndex(bodyA, out indexA))
			return 0;
		if (!storage.TryGetIndex(bodyB, out indexB))
			return 0;

		ShapeStorage shapes = storage.shapes;
		int count = 0;
		for (int shapeA = shapes.GetFirstShapeIndex(indexA); shapeA >= 0; shapeA = shapes.GetNextShapeIndex(shapeA))
		{
			for (int shapeB = shapes.GetFirstShapeIndex(indexB); shapeB >= 0; shapeB = shapes.GetNextShapeIndex(shapeB))
			{
				// The broadphase already filtered on the first colliders; other
				// pairs must also pass their own filters.
				// shortcut: a pair the first colliders' filters reject is never tested; per-collider broadphase filters if needed.
				bool primary = shapeA == shapes.GetFirstShapeIndex(indexA) && shapeB == shapes.GetFirstShapeIndex(indexB);
				if (!primary && !shapes.metas[shapeA].filter.Normalized.ShouldCollide(shapes.metas[shapeB].filter.Normalized))
					continue;

				Part partA = .();
				partA.body = indexA;
				partA.shape = shapeA;
				Part partB = .();
				partB.body = indexB;
				partB.shape = shapeB;
				CanonicalPair pair = Canonicalize(storage, bodyA, bodyB, partA, partB);

				// Canonical ordering makes Chain (the largest type) body B, so a
				// chain pair always decomposes on the B side.
				if (pair.typeB == .Chain)
				{
					count += DetectChain(storage, pair, manifolds, ref best, ref found);
					continue;
				}

				ContactManifold manifold = .();
				if (pair.typeA == .Chain || !DispatchSingle(storage, pair, out manifold))
					continue;

				FinalizeManifold(storage, pair, ref manifold, -1);
				Emit(manifold, manifolds, ref best, ref found);
				count++;
			}
		}
		return count;
	}

	// `best` keeps the deepest manifold (ties keep the first).
	private static void Emit(ContactManifold manifold, List<ContactManifold> manifolds, ref ContactManifold best, ref bool found)
	{
		if (manifolds != null)
			manifolds.Add(manifold);
		if (!found || manifold.MaxPenetration > best.MaxPenetration)
		{
			best = manifold;
			found = true;
		}
	}

	// Appends one manifold per colliding sub-shape: chains can emit several (one
	// per AABB-overlapping segment), every other pair emits at most one. The
	// caller owns the list and may reuse it across calls; this routine only
	// appends and never allocates it.
	public static int DetectAll(BodyStorage storage, BodyId bodyA, BodyId bodyB, List<ContactManifold> manifolds)
	{
		ContactManifold best = .();
		bool found = false;
		return DetectColliders(storage, bodyA, bodyB, manifolds, ref best, ref found);
	}

	// World-support query used by the world-bounds resolver. Fills `points` with
	// the body's world-space extreme points along `direction` (a unit vector): the
	// single deepest corner of a tilted body, or the two corners of a face lying
	// flat against a surface. Returns the number written (0, 1 or 2), so the screen
	// edges can resolve at the real shape surface instead of an AABB midpoint.
	public static int CollectSupportPoints(BodyStorage storage, int index, Vector2D direction, Span<Vector2D> points)
	{
		if (points.Length < 2)
			return 0;

		const float tolerance = 0.02f;

		Vector2D position = storage.positions[index];
		float rotation = storage.rotations[index];

		switch (storage.colliderTypes[index])
		{
		case .Circle:
			CircleShape circle;
			if (!storage.TryGetPrimaryCircle(index, out circle))
				return 0;
			points[0] = circle.GetCenter(position, rotation) + direction * circle.radius;
			return 1;

		case .Box:
			BoxShape boxShape;
			if (!storage.TryGetPrimaryBox(index, out boxShape))
				return 0;
			WorldPolygon boxPolygon = WorldPolygon.FromOrientedBox(boxShape.GetCenter(position, rotation), rotation, boxShape.halfExtents);
			return CollectExtremeVertices(boxPolygon, direction, points, tolerance);

		case .Polygon:
			PolygonShape polygonShape;
			if (!storage.TryGetPrimaryPolygon(index, out polygonShape))
				return 0;
			WorldPolygon worldPolygon = WorldPolygon.FromPolygon(polygonShape, position, rotation);
			return CollectExtremeVertices(worldPolygon, direction, points, tolerance);

		case .Capsule:
			CapsuleShape capsule;
			if (!storage.TryGetPrimaryCapsule(index, out capsule))
				return 0;
			Vector2D p1 = position + capsule.p1.Rotate(rotation);
			Vector2D p2 = position + capsule.p2.Rotate(rotation);
			Vector2D surface1 = p1 + direction * capsule.radius;
			Vector2D surface2 = p2 + direction * capsule.radius;
			float projection1 = Vector2D.Dot(p1, direction);
			float projection2 = Vector2D.Dot(p2, direction);
			float maxProjection = Math.Max(projection1, projection2);
			if (Math.Abs(maxProjection - projection1) <= tolerance && Math.Abs(maxProjection - projection2) <= tolerance)
			{
				points[0] = surface1;
				points[1] = surface2;
				return 2;
			}
			points[0] = projection1 >= projection2 ? surface1 : surface2;
			return 1;

		default:
			return 0;
		}
	}

	private static int CollectExtremeVertices(WorldPolygon polygon, Vector2D direction, Span<Vector2D> points, float tolerance)
	{
		if (polygon.count <= 0)
			return 0;

		float maxProjection = -float.MaxValue;
		for (int i = 0; i < polygon.count; i++)
			maxProjection = Math.Max(maxProjection, Vector2D.Dot(polygon.vertices[i], direction));

		int count = 0;
		for (int i = 0; i < polygon.count && count < 2; i++)
		{
			if (Vector2D.Dot(polygon.vertices[i], direction) >= maxProjection - tolerance)
				points[count++] = polygon.vertices[i];
		}
		return count;
	}

	// Orders the pair by type first, then by body index so equal types are not
	// sensitive to the caller's argument order. The caller order is kept so the
	// finished manifold can be mirrored back.
	private static CanonicalPair Canonicalize(BodyStorage storage, BodyId bodyA, BodyId bodyB, Part partA, Part partB)
	{
		CanonicalPair pair = .();
		pair.a = partA;
		pair.b = partB;
		pair.typeA = storage.shapes.GetShapeType(partA.shape);
		pair.typeB = storage.shapes.GetShapeType(partB.shape);
		pair.canonicalA = bodyA;
		pair.canonicalB = bodyB;
		pair.pairKey = ContactManifold.ComputePairKey(bodyA, bodyB);

		if (pair.typeA > pair.typeB || (pair.typeA == pair.typeB && partA.body > partB.body))
		{
			pair.a = partB;
			pair.b = partA;

			ColliderType previousType = pair.typeA;
			pair.typeA = pair.typeB;
			pair.typeB = previousType;

			pair.canonicalA = bodyB;
			pair.canonicalB = bodyA;
			pair.swapped = true;
		}

		return pair;
	}

	private static bool DispatchSingle(BodyStorage storage, CanonicalPair pair, out ContactManifold manifold)
	{
		manifold = .();

		switch (pair.typeA)
		{
		case .Circle:
			switch (pair.typeB)
			{
			case .Circle:
				return CircleVsCircle(storage, pair.a, pair.b, out manifold);
			case .Box:
				return CircleVsBox(storage, pair.a, pair.b, out manifold);
			case .Capsule:
				return CircleVsCapsule(storage, pair.a, pair.b, out manifold);
			case .Polygon:
				return CircleVsPolygon(storage, pair.a, pair.b, out manifold);
			case .Segment:
				return CircleVsSegment(storage, pair.a, GetWorldSegment(storage, pair.b), out manifold);
			default:
				return false;
			}
		case .Box:
			switch (pair.typeB)
			{
			case .Box:
				return BoxVsBox(storage, pair.a, pair.b, out manifold);
			case .Capsule:
				return BoxVsCapsule(storage, pair.a, pair.b, out manifold);
			case .Polygon:
				return BoxVsPolygon(storage, pair.a, pair.b, out manifold);
			case .Segment:
				return BoxVsSegment(storage, pair.a, GetWorldSegment(storage, pair.b), out manifold);
			default:
				return false;
			}
		case .Capsule:
			switch (pair.typeB)
			{
			case .Capsule:
				return CapsuleVsCapsule(storage, pair.a, pair.b, out manifold);
			case .Polygon:
				return CapsuleVsPolygon(storage, pair.a, pair.b, out manifold);
			case .Segment:
				return CapsuleVsSegment(storage, pair.a, GetWorldSegment(storage, pair.b), out manifold);
			default:
				return false;
			}
		case .Polygon:
			switch (pair.typeB)
			{
			case .Polygon:
				return PolygonVsPolygon(storage, pair.a, pair.b, out manifold);
			case .Segment:
				return PolygonVsSegment(storage, pair.a, GetWorldSegment(storage, pair.b), out manifold);
			default:
				return false;
			}
		default:
			// Segment vs Segment is massless static terrain and emits no contacts.
			return false;
		}
	}

	// Walks the chain's segments in ascending index order and dispatches each
	// AABB-overlapping one against the other body. When `manifolds` is non-null
	// every hit is appended; `best` always receives the deepest sub-manifold
	// (ties keep the lowest segment index) for the single-manifold query.
	private static int DetectChain(BodyStorage storage, CanonicalPair pair, List<ContactManifold> manifolds,
		ref ContactManifold best, ref bool found)
	{
		int chainIndex = pair.b.body;
		int chainShapeIndex = pair.b.shape;

		ChainShape chain;
		if (!storage.shapes.TryGetChainAt(chainShapeIndex, out chain))
			return 0;

		Vector2D bodyPosition = storage.positions[chainIndex];
		float bodyRotation = storage.rotations[chainIndex];
		AABB otherAABB = storage.ComputeAABB(pair.a.body).Expanded(PhysicsSettings.LinearSlop);

		int count = 0;
		int segmentCount = chain.SegmentCount;

		for (int segmentIndex = 0; segmentIndex < segmentCount; segmentIndex++)
		{
			SegmentShape segment = BuildChainSegment(chain, segmentIndex, bodyPosition, bodyRotation);

			AABB segmentAABB = .(Vector2D.Min(segment.p1, segment.p2), Vector2D.Max(segment.p1, segment.p2));
			if (!segmentAABB.Overlaps(otherAABB))
				continue;

			ContactManifold manifold;
			if (!DispatchSegmentPair(storage, pair.a, pair.typeA, segment, out manifold))
				continue;

			FinalizeManifold(storage, pair, ref manifold, segmentIndex);
			Emit(manifold, manifolds, ref best, ref found);
			count++;
		}

		return count;
	}

	private static bool DispatchSegmentPair(BodyStorage storage, Part other, ColliderType otherType, SegmentShape segment, out ContactManifold manifold)
	{
		manifold = .();
		switch (otherType)
		{
		case .Circle:
			return CircleVsSegment(storage, other, segment, out manifold);
		case .Box:
			return BoxVsSegment(storage, other, segment, out manifold);
		case .Capsule:
			return CapsuleVsSegment(storage, other, segment, out manifold);
		case .Polygon:
			return PolygonVsSegment(storage, other, segment, out manifold);
		default:
			return false;
		}
	}

	private static void FinalizeManifold(BodyStorage storage, CanonicalPair pair, ref ContactManifold manifold, int segmentIndex)
	{
		manifold.bodyA = pair.canonicalA;
		manifold.bodyB = pair.canonicalB;
		manifold.shapeA = (int32)pair.a.shape;
		manifold.shapeB = (int32)pair.b.shape;
		manifold.typeA = pair.typeA;
		manifold.typeB = pair.typeB;
		manifold.pairKey = pair.pairKey;
		manifold.subKey = ComputeColliderSubKey(storage.shapes, pair, segmentIndex);
		// The solver and wake-on-touch skip sensor pairs; only events see them.
		manifold.isSensor = storage.shapes.metas[pair.a.shape].isSensor || storage.shapes.metas[pair.b.shape].isSensor;
		manifold.color = (uint32)(PhysicsMath.MixBits(pair.pairKey) >> 32);

		if (pair.swapped)
			manifold.SwapBodies();
	}

	// First-collider pairs keep the single-collider keys (0, or chain shape +
	// segment). Other pairs set the top bit and pack both shapes and the segment.
	private static uint64 ComputeColliderSubKey(ShapeStorage shapes, CanonicalPair pair, int segmentIndex)
	{
		if (pair.a.shape == shapes.GetFirstShapeIndex(pair.a.body) && pair.b.shape == shapes.GetFirstShapeIndex(pair.b.body))
			return segmentIndex < 0 ? 0 : ContactManifold.ComputeSubKey(pair.b.shape, segmentIndex);

		uint64 low = (uint64)Math.Min(pair.a.shape, pair.b.shape);
		uint64 high = (uint64)Math.Max(pair.a.shape, pair.b.shape);
		return (1UL << 63) | (low << 42) | (high << 21) | (uint64)(segmentIndex + 1);
	}

	// Keys a manifold built outside the detector (normal from shapeB toward shapeA).
	public static void StampPair(BodyStorage storage, BodyId bodyA, BodyId bodyB, int shapeA, int shapeB, ref ContactManifold manifold)
	{
		Part partA = .();
		partA.body = storage.shapes.metas[shapeA].bodyIndex;
		partA.shape = shapeA;
		Part partB = .();
		partB.body = storage.shapes.metas[shapeB].bodyIndex;
		partB.shape = shapeB;
		CanonicalPair pair = Canonicalize(storage, bodyA, bodyB, partA, partB);
		manifold.bodyA = bodyA;
		manifold.bodyB = bodyB;
		// FinalizeManifold swaps a swapped pair back to the caller's order.
		if (pair.swapped)
			manifold.SwapBodies();
		FinalizeManifold(storage, pair, ref manifold, -1);
	}

	// Builds a world-space segment for one chain edge with its adjacent chain
	// vertices as ghost neighbours (wrapping for loop chains, absent at the open
	// ends).
	private static SegmentShape BuildChainSegment(ChainShape chain, int segmentIndex, Vector2D bodyPosition, float bodyRotation)
	{
		int vertexCount = chain.count;
		int startIndex = segmentIndex;
		int endIndex = (segmentIndex + 1) % vertexCount;

		SegmentShape segment = .();
		segment.p1 = bodyPosition + chain.GetVertex(startIndex).Rotate(bodyRotation);
		segment.p2 = bodyPosition + chain.GetVertex(endIndex).Rotate(bodyRotation);
		segment.isOneSided = !chain.isTwoSided;
		segment.restitution = chain.restitution;
		segment.friction = chain.friction;

		bool hasPrev = chain.loop || segmentIndex > 0;
		bool hasNext = chain.loop || segmentIndex + 1 < chain.SegmentCount;
		segment.hasGhostVertices = hasPrev || hasNext;

		if (hasPrev)
		{
			int previousIndex = segmentIndex > 0 ? segmentIndex - 1 : vertexCount - 1;
			segment.ghostPrev = bodyPosition + chain.GetVertex(previousIndex).Rotate(bodyRotation);
		}
		else
		{
			segment.ghostPrev = segment.p1;
		}

		if (hasNext)
		{
			int nextIndex = (segmentIndex + 2) % vertexCount;
			segment.ghostNext = bodyPosition + chain.GetVertex(nextIndex).Rotate(bodyRotation);
		}
		else
		{
			segment.ghostNext = segment.p2;
		}

		return segment;
	}

	private static SegmentShape GetWorldSegment(BodyStorage storage, Part part)
	{
		SegmentShape local;
		if (!storage.shapes.TryGetSegmentAt(part.shape, out local))
			return .();

		Vector2D position = storage.positions[part.body];
		float rotation = storage.rotations[part.body];

		SegmentShape world = local;
		world.p1 = position + local.p1.Rotate(rotation);
		world.p2 = position + local.p2.Rotate(rotation);
		if (local.hasGhostVertices)
		{
			world.ghostPrev = position + local.ghostPrev.Rotate(rotation);
			world.ghostNext = position + local.ghostNext.Rotate(rotation);
		}
		return world;
	}

	private static bool CircleVsCircle(BodyStorage storage, Part indexA, Part indexB, out ContactManifold manifold)
	{
		manifold = .();

		CircleShape circleA;
		if (!storage.shapes.TryGetCircleAt(indexA.shape, out circleA))
			return false;

		CircleShape circleB;
		if (!storage.shapes.TryGetCircleAt(indexB.shape, out circleB))
			return false;

		Vector2D centerA = circleA.GetCenter(storage.positions[indexA.body], storage.rotations[indexA.body]);
		Vector2D centerB = circleB.GetCenter(storage.positions[indexB.body], storage.rotations[indexB.body]);
		Vector2D delta = centerA - centerB;

		float radiusSum = circleA.radius + circleB.radius;
		float distSq = delta.LengthSquared;
		if (distSq >= radiusSum * radiusSum)
			return false;

		float dist = Math.Sqrt(distSq);
		Vector2D normal;
		float penetration;

		if (dist > Epsilon)
		{
			normal = delta / dist;
			penetration = radiusSum - dist;
		}
		else
		{
			// Identical centers: pick a stable fallback direction.
			normal = .(0.0f, 1.0f);
			penetration = radiusSum;
		}

		// Midpoint of the two overlapping surfaces.
		Vector2D contact = centerB + normal * (circleB.radius - penetration * 0.5f);

		manifold.normal = normal;
		manifold.AddPoint(contact, penetration, FeaturePoint);
		return true;
	}

	private static bool CircleVsBox(BodyStorage storage, Part circleIndex, Part boxIndex, out ContactManifold manifold)
	{
		manifold = .();

		CircleShape circle;
		if (!storage.shapes.TryGetCircleAt(circleIndex.shape, out circle))
			return false;

		BoxShape boxShape;
		if (!storage.shapes.TryGetBoxAt(boxIndex.shape, out boxShape))
			return false;

		float boxRotation = storage.rotations[boxIndex.body];

		float cos = PhysicsMath.Cos(boxRotation);
		float sin = PhysicsMath.Sin(boxRotation);

		Vector2D circleCenter = circle.GetCenter(storage.positions[circleIndex.body], storage.rotations[circleIndex.body]);
		Vector2D boxCenter = boxShape.GetCenter(storage.positions[boxIndex.body], boxRotation);

		Vector2D worldDelta = circleCenter - boxCenter;
		Vector2D localDelta = .(
			worldDelta.x * cos + worldDelta.y * sin,
			-worldDelta.x * sin + worldDelta.y * cos
		);

		Vector2D localClosest = .(
			Math.Clamp(localDelta.x, -boxShape.halfExtents.x, boxShape.halfExtents.x),
			Math.Clamp(localDelta.y, -boxShape.halfExtents.y, boxShape.halfExtents.y)
		);

		Vector2D localDiff = localDelta - localClosest;
		float distSq = localDiff.LengthSquared;
		if (distSq >= circle.radius * circle.radius)
			return false;

		float dist = Math.Sqrt(distSq);
		Vector2D localNormal;
		float penetration;

		if (dist > Epsilon)
		{
			localNormal = localDiff / dist;
			penetration = circle.radius - dist;
		}
		else
		{
			// Circle center is inside the shape: push out through the nearest face.
			float overlapX = boxShape.halfExtents.x - Math.Abs(localDelta.x);
			float overlapY = boxShape.halfExtents.y - Math.Abs(localDelta.y);

			if (overlapX < overlapY)
			{
				localNormal = .(localDelta.x >= 0.0f ? 1.0f : -1.0f, 0.0f);
				penetration = overlapX + circle.radius;
			}
			else
			{
				localNormal = .(0.0f, localDelta.y >= 0.0f ? 1.0f : -1.0f);
				penetration = overlapY + circle.radius;
			}
		}

		Vector2D worldNormal = .(
			localNormal.x * cos - localNormal.y * sin,
			localNormal.x * sin + localNormal.y * cos
		);

		Vector2D contact = circleCenter - worldNormal * circle.radius;

		manifold.normal = worldNormal; // shape -> circle, which is bodyB -> bodyA
		manifold.AddPoint(contact, penetration, FeaturePoint);
		return true;
	}

	private static bool CircleVsCapsule(BodyStorage storage, Part circleIndex, Part capsuleIndex, out ContactManifold manifold)
	{
		manifold = .();

		CircleShape circle;
		if (!storage.shapes.TryGetCircleAt(circleIndex.shape, out circle))
			return false;

		CapsuleShape capsule;
		if (!storage.shapes.TryGetCapsuleAt(capsuleIndex.shape, out capsule))
			return false;

		Vector2D circleCenter = circle.GetCenter(storage.positions[circleIndex.body], storage.rotations[circleIndex.body]);
		Vector2D p1, p2;
		GetCapsuleEndpoints(storage, capsuleIndex.body, capsule, out p1, out p2);

		Vector2D closest = ClosestPointOnSegment(circleCenter, p1, p2);
		Vector2D delta = circleCenter - closest;

		float radiusSum = circle.radius + capsule.radius;
		float distSq = delta.LengthSquared;
		if (distSq >= radiusSum * radiusSum)
			return false;

		float dist = Math.Sqrt(distSq);
		Vector2D normal;
		float penetration;

		if (dist > Epsilon)
		{
			normal = delta / dist;
			penetration = radiusSum - dist;
		}
		else
		{
			Vector2D capsuleCenter = (p1 + p2) * 0.5f;
			Vector2D fallback = circleCenter - capsuleCenter;
			if (fallback.LengthSquared > Epsilon * Epsilon)
				normal = fallback.Normalized;
			else
			{
				Vector2D direction = p2 - p1;
				if (direction.LengthSquared > Epsilon * Epsilon)
					normal = direction.Normalized.Perp;
				else
					normal = .(0.0f, 1.0f);
			}
			penetration = radiusSum - dist;
		}

		// Midpoint of the two overlapping surfaces.
		Vector2D contact = closest + normal * (capsule.radius - penetration * 0.5f);

		manifold.normal = normal;
		manifold.AddPoint(contact, penetration, FeaturePoint);
		return true;
	}

	private static bool BoxVsBox(BodyStorage storage, Part indexA, Part indexB, out ContactManifold manifold)
	{
		manifold = .();

		BoxShape shapeA;
		if (!storage.shapes.TryGetBoxAt(indexA.shape, out shapeA))
			return false;

		BoxShape shapeB;
		if (!storage.shapes.TryGetBoxAt(indexB.shape, out shapeB))
			return false;

		float rotationA = storage.rotations[indexA.body];
		float rotationB = storage.rotations[indexB.body];

		OBB obbA = OBB.Create(shapeA.GetCenter(storage.positions[indexA.body], rotationA), rotationA, shapeA.halfExtents);
		OBB obbB = OBB.Create(shapeB.GetCenter(storage.positions[indexB.body], rotationB), rotationB, shapeB.halfExtents);

		Vector2D centerDelta = obbA.center - obbB.center; // shapeB -> shapeA

		float bestPenetration = float.MaxValue;
		Vector2D bestNormal = .Zero;
		int bestSource = 0;

		AxisTest test = TestBoxAxis(obbA, obbB, obbA.axisX, centerDelta);
		if (!test.overlaps)
			return false;
		bestPenetration = test.penetration;
		bestNormal = test.normal;
		bestSource = 0;

		test = TestBoxAxis(obbA, obbB, obbA.axisY, centerDelta);
		if (!test.overlaps)
			return false;
		if (test.penetration < bestPenetration)
		{
			bestPenetration = test.penetration;
			bestNormal = test.normal;
			bestSource = 1;
		}

		test = TestBoxAxis(obbA, obbB, obbB.axisX, centerDelta);
		if (!test.overlaps)
			return false;
		if (test.penetration < bestPenetration)
		{
			bestPenetration = test.penetration;
			bestNormal = test.normal;
			bestSource = 2;
		}

		test = TestBoxAxis(obbA, obbB, obbB.axisY, centerDelta);
		if (!test.overlaps)
			return false;
		if (test.penetration < bestPenetration)
		{
			bestPenetration = test.penetration;
			bestNormal = test.normal;
			bestSource = 3;
		}

		// Reference face belongs to the shape that won the minimum-penetration
		// axis. Its outward normal points from the reference shape toward the
		// incident shape.
		OBB reference;
		OBB incident;
		Vector2D referenceOutward;
		if (bestSource < 2)
		{
			reference = obbA;
			incident = obbB;
			referenceOutward = -bestNormal; // shapeA face toward shapeB
		}
		else
		{
			reference = obbB;
			incident = obbA;
			referenceOutward = bestNormal; // shapeB face toward shapeA
		}

		Vector2D referenceFaceCenter = reference.center + referenceOutward * reference.ProjectRadius(referenceOutward);
		Vector2D referenceTangent = referenceOutward.Perp;
		float referenceHalfWidth = reference.ProjectRadius(referenceTangent);
		float referenceCoordinate = Vector2D.Dot(referenceFaceCenter, referenceTangent);

		// Incident face: the face of the incident shape whose outward normal is
		// most opposed to the reference face normal.
		Vector2D incidentDirection = -referenceOutward;
		float dotX = Vector2D.Dot(incident.axisX, incidentDirection);
		float dotY = Vector2D.Dot(incident.axisY, incidentDirection);

		Vector2D incidentOutward;
		Vector2D incidentTangent;
		float incidentHalfWidth;
		int incidentSource;
		if (Math.Abs(dotX) >= Math.Abs(dotY))
		{
			incidentOutward = dotX >= 0.0f ? incident.axisX : -incident.axisX;
			incidentTangent = incident.axisY;
			incidentHalfWidth = incident.halfExtents.y;
			incidentSource = dotX >= 0.0f ? 0 : 1;
		}
		else
		{
			incidentOutward = dotY >= 0.0f ? incident.axisY : -incident.axisY;
			incidentTangent = incident.axisX;
			incidentHalfWidth = incident.halfExtents.x;
			incidentSource = dotY >= 0.0f ? 2 : 3;
		}

		Vector2D incidentFaceCenter = incident.center + incidentOutward * incident.ProjectRadius(incidentOutward);
		Vector2D incidentStart = incidentFaceCenter - incidentTangent * incidentHalfWidth;
		Vector2D incidentEnd = incidentFaceCenter + incidentTangent * incidentHalfWidth;

		// Sutherland-Hodgman clipping of the incident edge against the two side
		// planes of the reference face keeps both endpoints for a face contact.
		Vector2D clippedStart, clippedEnd;
		int clippedCount = ClipSegmentToSlab(
			incidentStart, incidentEnd, referenceTangent,
			referenceCoordinate - referenceHalfWidth, referenceCoordinate + referenceHalfWidth,
			out clippedStart, out clippedEnd);

		for (int i = 0; i < clippedCount; i++)
		{
			Vector2D point = i == 0 ? clippedStart : clippedEnd;
			float separation = Vector2D.Dot(point - referenceFaceCenter, referenceOutward);
			if (separation > 0.0f)
				continue;

			uint32 featureId = MakeFeatureId(bestSource, incidentSource, i);
			manifold.AddPoint(point, -separation, featureId);
		}

		if (manifold.pointCount == 0)
			return false;

		OrderPointsAlongTangent(ref manifold, referenceTangent);

		manifold.normal = bestNormal;
		return true;
	}

	private static bool BoxVsCapsule(BodyStorage storage, Part boxIndex, Part capsuleIndex, out ContactManifold manifold)
	{
		manifold = .();

		BoxShape boxShape;
		if (!storage.shapes.TryGetBoxAt(boxIndex.shape, out boxShape))
			return false;

		CapsuleShape capsule;
		if (!storage.shapes.TryGetCapsuleAt(capsuleIndex.shape, out capsule))
			return false;

		float boxRotation = storage.rotations[boxIndex.body];
		OBB obb = OBB.Create(boxShape.GetCenter(storage.positions[boxIndex.body], boxRotation), boxRotation, boxShape.halfExtents);

		Vector2D p1, p2;
		GetCapsuleEndpoints(storage, capsuleIndex.body, capsule, out p1, out p2);

		Vector2D segmentDelta = p2 - p1;
		float segmentLength = segmentDelta.Length;
		Vector2D segmentAxis = segmentLength > Epsilon ? segmentDelta / segmentLength : .Zero;
		Vector2D capsuleCenter = (p1 + p2) * 0.5f;

		// SAT against the two face normals of the shape plus the capsule side
		// normal. The axis is oriented from the shape toward the capsule.
		float bestPenetration = float.MaxValue;
		Vector2D bestOutward = .Zero;
		int bestSource = -1;

		if (!TestCapsuleAxis(obb, capsuleCenter, segmentDelta, capsule.radius, obb.axisX, 0,
			ref bestPenetration, ref bestOutward, ref bestSource))
			return false;

		if (!TestCapsuleAxis(obb, capsuleCenter, segmentDelta, capsule.radius, obb.axisY, 1,
			ref bestPenetration, ref bestOutward, ref bestSource))
			return false;

		if (segmentLength > Epsilon)
		{
			if (!TestCapsuleAxis(obb, capsuleCenter, segmentDelta, capsule.radius, segmentAxis.Perp, 2,
				ref bestPenetration, ref bestOutward, ref bestSource))
				return false;
		}

		// Face contact with the capsule side lying parallel to the nearest face:
		// clip the capsule's side line to the face and emit both endpoints.
		if (bestSource < 2 && segmentLength > Epsilon)
		{
			Vector2D faceTangent = bestOutward.Perp;
			float alignment = Math.Abs(Vector2D.Dot(segmentAxis, faceTangent));
			if (alignment > 0.99875f) // cos(2.87 deg), the CapsuleFaceTolerance angle
			{
				Vector2D faceCenter = obb.center + bestOutward * obb.ProjectRadius(bestOutward);
				float faceHalfWidth = obb.ProjectRadius(faceTangent);
				float faceCoordinate = Vector2D.Dot(faceCenter, faceTangent);

				// Shift the core segment to the capsule's surface facing the shape.
				Vector2D sideStart = p1 - bestOutward * capsule.radius;
				Vector2D sideEnd = p2 - bestOutward * capsule.radius;

				Vector2D clippedStart, clippedEnd;
				int clippedCount = ClipSegmentToSlab(
					sideStart, sideEnd, faceTangent,
					faceCoordinate - faceHalfWidth, faceCoordinate + faceHalfWidth,
					out clippedStart, out clippedEnd);

				for (int i = 0; i < clippedCount; i++)
				{
					Vector2D point = i == 0 ? clippedStart : clippedEnd;
					float separation = Vector2D.Dot(point - faceCenter, bestOutward);
					if (separation > 0.0f)
						continue;

					uint32 featureId = MakeFeatureId(bestSource, 0, i);
					manifold.AddPoint(point, -separation, featureId);
				}

				if (manifold.pointCount > 0)
				{
					OrderPointsAlongTangent(ref manifold, faceTangent);
					manifold.normal = -bestOutward; // capsule -> shape (bodyB -> bodyA)
					return true;
				}
			}
		}

		// Rounded cap or corner contact: use the closest point pair, which is the
		// authoritative distance for the capsule's circular ends.
		Vector2D capsulePoint, boxPoint;
		float distanceSq = ClosestSegmentToOBB(obb, p1, p2, out capsulePoint, out boxPoint);
		float distance = Math.Sqrt(distanceSq);
		if (distance > capsule.radius)
			return false;

		Vector2D direction; // shape -> capsule
		float penetration;
		if (distance > Epsilon)
		{
			direction = (capsulePoint - boxPoint) / distance;
			penetration = capsule.radius - distance;
		}
		else
		{
			direction = bestOutward;
			if (direction.LengthSquared <= Epsilon * Epsilon)
				direction = .(0.0f, 1.0f);
			penetration = bestPenetration;
		}

		Vector2D contact = capsulePoint - direction * capsule.radius;
		manifold.normal = -direction; // capsule -> shape (bodyB -> bodyA)
		manifold.AddPoint(contact, penetration, FeaturePoint);
		return true;
	}

	private static bool CapsuleVsCapsule(BodyStorage storage, Part indexA, Part indexB, out ContactManifold manifold)
	{
		manifold = .();

		CapsuleShape capsuleA;
		if (!storage.shapes.TryGetCapsuleAt(indexA.shape, out capsuleA))
			return false;

		CapsuleShape capsuleB;
		if (!storage.shapes.TryGetCapsuleAt(indexB.shape, out capsuleB))
			return false;

		Vector2D p1A, p2A, p1B, p2B;
		GetCapsuleEndpoints(storage, indexA.body, capsuleA, out p1A, out p2A);
		GetCapsuleEndpoints(storage, indexB.body, capsuleB, out p1B, out p2B);

		Vector2D closestA, closestB;
		float distanceSq = ClosestPointsBetweenSegments(p1A, p2A, p1B, p2B, out closestA, out closestB);
		float distance = Math.Sqrt(distanceSq);

		float radiusSum = capsuleA.radius + capsuleB.radius;
		if (distance >= radiusSum)
			return false;

		Vector2D segmentA = p2A - p1A;
		Vector2D segmentB = p2B - p1B;
		float lengthA = segmentA.Length;
		float lengthB = segmentB.Length;

		// Parallel overlap: the two straight sides face each other, so both ends
		// of the shared projection interval become contact points.
		if (lengthA > Epsilon && lengthB > Epsilon)
		{
			Vector2D directionA = segmentA / lengthA;
			Vector2D directionB = segmentB / lengthB;
			if (Math.Abs(Vector2D.Cross(directionA, directionB)) < CapsuleSideTolerance)
			{
				Vector2D normal = directionA.Perp;
				Vector2D centerDelta = (p1A + p2A) * 0.5f - (p1B + p2B) * 0.5f;
				if (Vector2D.Dot(centerDelta, normal) < 0.0f)
					normal = -normal;

				float perpendicularDistance = Vector2D.Dot(centerDelta, normal);
				float penetration = radiusSum - perpendicularDistance;

				float minA = Math.Min(Vector2D.Dot(p1A, directionA), Vector2D.Dot(p2A, directionA));
				float maxA = Math.Max(Vector2D.Dot(p1A, directionA), Vector2D.Dot(p2A, directionA));
				float minB = Math.Min(Vector2D.Dot(p1B, directionA), Vector2D.Dot(p2B, directionA));
				float maxB = Math.Max(Vector2D.Dot(p1B, directionA), Vector2D.Dot(p2B, directionA));

				float overlapStart = Math.Max(minA, minB);
				float overlapEnd = Math.Min(maxA, maxB);

				if (penetration > 0.0f && overlapEnd > overlapStart + Epsilon)
				{
					Vector2D surfaceOffset = normal * (capsuleB.radius - penetration * 0.5f);
					Vector2D pointStart = ProjectOntoLine(p1B, directionA, overlapStart) + surfaceOffset;
					Vector2D pointEnd = ProjectOntoLine(p1B, directionA, overlapEnd) + surfaceOffset;

					manifold.normal = normal;
					manifold.AddPoint(pointStart, penetration, MakeFeatureId(0, 0, 0));
					manifold.AddPoint(pointEnd, penetration, MakeFeatureId(0, 0, 1));
					return true;
				}
			}
		}

		Vector2D contactNormal;
		float contactPenetration = radiusSum - distance;
		if (distance > Epsilon)
			contactNormal = (closestA - closestB) / distance;
		else
		{
			Vector2D centerDelta = (p1A + p2A) * 0.5f - (p1B + p2B) * 0.5f;
			if (centerDelta.LengthSquared > Epsilon * Epsilon)
				contactNormal = centerDelta.Normalized;
			else if (lengthA > Epsilon)
				contactNormal = segmentA.Perp.Normalized;
			else
				contactNormal = .(0.0f, 1.0f);
		}

		// Midpoint of the two overlapping surfaces.
		Vector2D contact = closestB + contactNormal * (capsuleB.radius - contactPenetration * 0.5f);

		manifold.normal = contactNormal;
		manifold.AddPoint(contact, contactPenetration, FeaturePoint);
		return true;
	}

	// ------------------------------------------------------------------
	// Polygon narrowphase
	// ------------------------------------------------------------------

	// Circle vs Polygon. The polygon is B, so the normal points from the polygon
	// toward the circle. The circle center is transformed into polygon local
	// space, the edge with the largest signed distance is found, and an outside
	// center falls back to the closest boundary point.
	private static bool CircleVsPolygon(BodyStorage storage, Part circleIndex, Part polygonIndex, out ContactManifold manifold)
	{
		manifold = .();

		CircleShape circle;
		if (!storage.shapes.TryGetCircleAt(circleIndex.shape, out circle))
			return false;

		PolygonShape polygon;
		if (!storage.shapes.TryGetPolygonAt(polygonIndex.shape, out polygon))
			return false;

		if (!polygon.IsValid())
			return false;

		float rotation = storage.rotations[polygonIndex.body];
		Vector2D center = circle.GetCenter(storage.positions[circleIndex.body], storage.rotations[circleIndex.body]);
		Vector2D localCenter = (center - storage.positions[polygonIndex.body]).InvRotate(rotation);

		float maxSeparation = -float.MaxValue;
		int bestEdge = 0;
		for (int i = 0; i < polygon.count; i++)
		{
			float separation = Vector2D.Dot(polygon.normals[i], localCenter - polygon.vertices[i]);
			if (separation > maxSeparation)
			{
				maxSeparation = separation;
				bestEdge = i;
			}
		}

		Vector2D localNormal;
		float penetration;

		if (maxSeparation > 0.0f)
		{
			float bestDistanceSq = float.MaxValue;
			Vector2D bestClosest = .Zero;

			for (int i = 0; i < polygon.count; i++)
			{
				int next = (i + 1) % polygon.count;
				Vector2D closest = ClosestPointOnSegment(localCenter, polygon.vertices[i], polygon.vertices[next]);
				float distanceSq = (localCenter - closest).LengthSquared;
				if (distanceSq < bestDistanceSq)
				{
					bestDistanceSq = distanceSq;
					bestClosest = closest;
				}
			}

			float reach = circle.radius + polygon.radius;
			if (bestDistanceSq >= reach * reach)
				return false;

			float distance = Math.Sqrt(bestDistanceSq);
			localNormal = distance > Epsilon
				? (localCenter - bestClosest) / distance
				: polygon.normals[bestEdge];
			penetration = reach - distance;
		}
		else
		{
			// Center inside: push out through the face with the least overlap.
			localNormal = polygon.normals[bestEdge];
			penetration = circle.radius + polygon.radius - maxSeparation;
		}

		Vector2D worldNormal = localNormal.Rotate(rotation);
		manifold.normal = worldNormal; // polygon -> circle (bodyB -> bodyA)
		manifold.AddPoint(center - worldNormal * circle.radius, penetration, MakeFeatureId(bestEdge, 0, 0));
		return true;
	}

	// Box vs Polygon. The box is A and the polygon is B, so the normal points
	// from the polygon toward the box.
	private static bool BoxVsPolygon(BodyStorage storage, Part boxIndex, Part polygonIndex, out ContactManifold manifold)
	{
		manifold = .();

		BoxShape boxShape;
		if (!storage.shapes.TryGetBoxAt(boxIndex.shape, out boxShape))
			return false;

		PolygonShape polygon;
		if (!storage.shapes.TryGetPolygonAt(polygonIndex.shape, out polygon))
			return false;

		float boxRotation = storage.rotations[boxIndex.body];
		Vector2D boxCenter = boxShape.GetCenter(storage.positions[boxIndex.body], boxRotation);

		WorldPolygon boxPolygon = WorldPolygon.FromOrientedBox(boxCenter, boxRotation, boxShape.halfExtents);
		WorldPolygon otherPolygon = WorldPolygon.FromPolygon(polygon, storage.positions[polygonIndex.body], storage.rotations[polygonIndex.body]);
		return SATConvexPolygons(boxPolygon, otherPolygon, out manifold);
	}

	// Polygon vs Polygon (body A is indexA, body B is indexB).
	private static bool PolygonVsPolygon(BodyStorage storage, Part indexA, Part indexB, out ContactManifold manifold)
	{
		manifold = .();

		PolygonShape shapeA;
		if (!storage.shapes.TryGetPolygonAt(indexA.shape, out shapeA))
			return false;

		PolygonShape shapeB;
		if (!storage.shapes.TryGetPolygonAt(indexB.shape, out shapeB))
			return false;

		WorldPolygon polygonA = WorldPolygon.FromPolygon(shapeA, storage.positions[indexA.body], storage.rotations[indexA.body]);
		WorldPolygon polygonB = WorldPolygon.FromPolygon(shapeB, storage.positions[indexB.body], storage.rotations[indexB.body]);
		return SATConvexPolygons(polygonA, polygonB, out manifold);
	}

	// Full SAT over both convex polygons' face normals, minimum-penetration axis
	// selection, reference/incident face search and a Sutherland-Hodgman clip of
	// the incident edge against the reference side planes. The normal points from
	// shapeB toward shapeA.
	private static bool SATConvexPolygons(WorldPolygon shapeA, WorldPolygon shapeB, out ContactManifold manifold)
	{
		manifold = .();
		if (shapeA.count < 3 || shapeB.count < 3)
			return false;

		Vector2D centerDelta = shapeA.center - shapeB.center; // bodyB -> bodyA
		// Rounded corners inflate both cores; exact for face contacts.
		// shortcut: vertex-vertex corner contacts still use the face axes, upgrade with a GJK distance pass.
		float radiusSum = shapeA.radius + shapeB.radius;

		float bestPenetration = float.MaxValue;
		Vector2D bestNormal = .Zero;
		bool bestOnA = false;

		for (int i = 0; i < shapeA.count; i++)
		{
			Vector2D axis = shapeA.normals[i];
			if (Vector2D.Dot(axis, centerDelta) < 0.0f)
				axis = -axis;

			float penetration = shapeA.ProjectRadius(axis) + shapeB.ProjectRadius(axis) + radiusSum
				- Math.Abs(Vector2D.Dot(centerDelta, axis));
			if (penetration <= 0.0f)
				return false;

			if (penetration < bestPenetration - NormalTieTolerance)
			{
				bestPenetration = penetration;
				bestNormal = axis;
				bestOnA = true;
			}
		}

		for (int i = 0; i < shapeB.count; i++)
		{
			Vector2D axis = shapeB.normals[i];
			if (Vector2D.Dot(axis, centerDelta) < 0.0f)
				axis = -axis;

			float penetration = shapeA.ProjectRadius(axis) + shapeB.ProjectRadius(axis) + radiusSum
				- Math.Abs(Vector2D.Dot(centerDelta, axis));
			if (penetration <= 0.0f)
				return false;

			if (penetration < bestPenetration - NormalTieTolerance)
			{
				bestPenetration = penetration;
				bestNormal = axis;
				bestOnA = false;
			}
		}

		// The reference face belongs to the shape that owns the winning axis; its
		// outward direction points from the reference shape toward the incident
		// shape.
		WorldPolygon reference;
		WorldPolygon incident;
		Vector2D referenceOutward;
		int referenceSource;
		if (bestOnA)
		{
			reference = shapeA;
			incident = shapeB;
			referenceOutward = -bestNormal;
			referenceSource = 0;
		}
		else
		{
			reference = shapeB;
			incident = shapeA;
			referenceOutward = bestNormal;
			referenceSource = 1;
		}

		int referenceFace = 0;
		float bestAlignment = -float.MaxValue;
		for (int i = 0; i < reference.count; i++)
		{
			float alignment = Vector2D.Dot(reference.normals[i], referenceOutward);
			if (alignment > bestAlignment)
			{
				bestAlignment = alignment;
				referenceFace = i;
			}
		}

		Vector2D referenceStart = reference.vertices[referenceFace];
		Vector2D referenceEnd = reference.vertices[(referenceFace + 1) % reference.count];
		Vector2D referenceTangent = (referenceEnd - referenceStart).Normalized;
		float referenceMin = Vector2D.Dot(referenceStart, referenceTangent);
		float referenceMax = Vector2D.Dot(referenceEnd, referenceTangent);

		int incidentFace = 0;
		float bestOpposition = float.MaxValue;
		for (int i = 0; i < incident.count; i++)
		{
			float opposition = Vector2D.Dot(incident.normals[i], referenceOutward);
			if (opposition < bestOpposition)
			{
				bestOpposition = opposition;
				incidentFace = i;
			}
		}

		Vector2D incidentStart = incident.vertices[incidentFace];
		Vector2D incidentEnd = incident.vertices[(incidentFace + 1) % incident.count];

		Vector2D clippedStart, clippedEnd;
		int clippedCount = ClipSegmentToSlab(
			incidentStart, incidentEnd, referenceTangent,
			referenceMin, referenceMax,
			out clippedStart, out clippedEnd);

		for (int i = 0; i < clippedCount; i++)
		{
			Vector2D point = i == 0 ? clippedStart : clippedEnd;
			float separation = Vector2D.Dot(point - referenceStart, referenceOutward) - radiusSum;
			if (separation > 0.0f)
				continue;

			uint32 featureId = MakePolygonFeatureId(referenceSource, referenceFace, incidentFace, i);
			manifold.AddPoint(point, -separation, featureId);
		}

		if (manifold.pointCount == 0)
			return false;

		OrderPointsAlongTangent(ref manifold, referenceTangent);
		manifold.normal = bestNormal;
		return true;
	}

	// Capsule vs Polygon. The capsule is A and the polygon is B, so the normal
	// points from the polygon toward the capsule.
	private static bool CapsuleVsPolygon(BodyStorage storage, Part capsuleIndex, Part polygonIndex, out ContactManifold manifold)
	{
		manifold = .();

		CapsuleShape capsule;
		if (!storage.shapes.TryGetCapsuleAt(capsuleIndex.shape, out capsule))
			return false;

		PolygonShape polygon;
		if (!storage.shapes.TryGetPolygonAt(polygonIndex.shape, out polygon))
			return false;

		if (!polygon.IsValid())
			return false;

		Vector2D p1, p2;
		GetCapsuleEndpoints(storage, capsuleIndex.body, capsule, out p1, out p2);

		float rotation = storage.rotations[polygonIndex.body];
		Vector2D position = storage.positions[polygonIndex.body];
		WorldPolygon worldPolygon = WorldPolygon.FromPolygon(polygon, position, rotation);

		// Deep overlap: a capsule core endpoint inside the polygon is pushed out
		// through the closest face.
		Vector2D localP1 = (p1 - position).InvRotate(rotation);
		Vector2D localP2 = (p2 - position).InvRotate(rotation);
		float separation1 = MaxPolygonSeparation(polygon, localP1);
		float separation2 = MaxPolygonSeparation(polygon, localP2);

		if (separation1 <= 0.0f || separation2 <= 0.0f)
		{
			Vector2D localPoint;
			float separation;
			if (separation1 <= separation2)
			{
				localPoint = localP1;
				separation = separation1;
			}
			else
			{
				localPoint = localP2;
				separation = separation2;
			}

			int edgeIndex = NearestPolygonEdge(polygon, localPoint);
			Vector2D worldNormal = polygon.normals[edgeIndex].Rotate(rotation);
			Vector2D worldPoint = position + localPoint.Rotate(rotation);

			manifold.normal = worldNormal; // polygon -> capsule
			manifold.AddPoint(worldPoint - worldNormal * capsule.radius, capsule.radius - separation, MakeFeatureId(edgeIndex, 1, 0));
			return true;
		}

		float bestDistanceSq = float.MaxValue;
		int bestEdge = 0;
		Vector2D bestCapsulePoint = p1;
		Vector2D bestPolygonPoint = worldPolygon.vertices[0];

		for (int i = 0; i < worldPolygon.count; i++)
		{
			int next = (i + 1) % worldPolygon.count;
			Vector2D capsulePoint, polygonPoint;
			float distanceSq = ClosestPointsBetweenSegments(
				p1, p2, worldPolygon.vertices[i], worldPolygon.vertices[next],
				out capsulePoint, out polygonPoint);
			if (distanceSq < bestDistanceSq)
			{
				bestDistanceSq = distanceSq;
				bestEdge = i;
				bestCapsulePoint = capsulePoint;
				bestPolygonPoint = polygonPoint;
			}
		}

		if (bestDistanceSq >= capsule.radius * capsule.radius)
			return false;

		float distance = Math.Sqrt(bestDistanceSq);
		Vector2D normal = distance > Epsilon
			? (bestCapsulePoint - bestPolygonPoint) / distance
			: worldPolygon.normals[bestEdge];

		// Parallel face contact: clip the capsule surface line to the edge.
		Vector2D coreAxis = p2 - p1;
		float coreLength = coreAxis.Length;
		Vector2D edgeStart = worldPolygon.vertices[bestEdge];
		Vector2D edgeEnd = worldPolygon.vertices[(bestEdge + 1) % worldPolygon.count];
		Vector2D edgeAxis = edgeEnd - edgeStart;
		float edgeLength = edgeAxis.Length;

		if (coreLength > Epsilon && edgeLength > Epsilon)
		{
			Vector2D coreDirection = coreAxis / coreLength;
			Vector2D edgeDirection = edgeAxis / edgeLength;
			if (Math.Abs(Vector2D.Cross(coreDirection, edgeDirection)) < CapsuleFaceTolerance)
			{
				Vector2D tangent = normal.Perp;
				float minCoordinate = Math.Min(Vector2D.Dot(edgeStart, tangent), Vector2D.Dot(edgeEnd, tangent));
				float maxCoordinate = Math.Max(Vector2D.Dot(edgeStart, tangent), Vector2D.Dot(edgeEnd, tangent));

				Vector2D sideStart = p1 - normal * capsule.radius;
				Vector2D sideEnd = p2 - normal * capsule.radius;

				Vector2D clippedStart, clippedEnd;
				int clippedCount = ClipSegmentToSlab(
					sideStart, sideEnd, tangent, minCoordinate, maxCoordinate,
					out clippedStart, out clippedEnd);

				for (int i = 0; i < clippedCount; i++)
				{
					Vector2D point = i == 0 ? clippedStart : clippedEnd;
					float separation = Vector2D.Dot(point - edgeStart, normal);
					if (separation > 0.0f)
						continue;
					manifold.AddPoint(point, -separation, MakeFeatureId(bestEdge, 0, i));
				}

				if (manifold.pointCount > 0)
				{
					OrderPointsAlongTangent(ref manifold, tangent);
					manifold.normal = normal;
					return true;
				}
			}
		}

		float penetration = capsule.radius - distance;
		if (penetration <= 0.0f)
			return false;

		manifold.normal = normal;
		manifold.AddPoint(bestCapsulePoint - normal * capsule.radius, penetration, FeaturePoint);
		return true;
	}

	// ------------------------------------------------------------------
	// Segment narrowphase
	// ------------------------------------------------------------------

	private static bool CircleVsSegment(BodyStorage storage, Part circleIndex, SegmentShape segment, out ContactManifold manifold)
	{
		manifold = .();

		CircleShape circle;
		if (!storage.shapes.TryGetCircleAt(circleIndex.shape, out circle))
			return false;

		Vector2D center = circle.GetCenter(storage.positions[circleIndex.body], storage.rotations[circleIndex.body]);
		return CircleVsWorldSegment(circle.radius, center, segment, out manifold);
	}

	private static bool CircleVsWorldSegment(float radius, Vector2D center, SegmentShape segment, out ContactManifold manifold)
	{
		manifold = .();

		Vector2D edge = segment.p2 - segment.p1;
		float length = edge.Length;
		if (length <= Epsilon)
			return false;

		Vector2D direction = edge / length;
		Vector2D edgeNormal = direction.Perp;
		float side = Vector2D.Dot(edgeNormal, center - segment.p1);
		if (segment.isOneSided)
		{
			if (side <= 0.0f)
				return false;
		}
		else if (side < 0.0f)
		{
			edgeNormal = -edgeNormal;
		}

		Vector2D closest = ClosestPointOnSegment(center, segment.p1, segment.p2);
		float distanceSq = (center - closest).LengthSquared;
		if (distanceSq >= radius * radius)
			return false;

		float distance = Math.Sqrt(distanceSq);
		Vector2D normal = distance > Epsilon ? (center - closest) / distance : edgeNormal;

		float parameter = Vector2D.Dot(closest - segment.p1, direction) / length;
		if (parameter <= GhostTolerance)
			normal = ClampGhostNormal(segment, true, edgeNormal, normal);
		else if (parameter >= 1.0f - GhostTolerance)
			normal = ClampGhostNormal(segment, false, edgeNormal, normal);

		float penetration = radius - Vector2D.Dot(center - closest, normal);
		if (penetration <= 0.0f)
			return false;

		manifold.normal = normal; // segment -> circle
		manifold.AddPoint(center - normal * radius, penetration, FeaturePoint);
		return true;
	}

	private static bool CapsuleVsSegment(BodyStorage storage, Part capsuleIndex, SegmentShape segment, out ContactManifold manifold)
	{
		manifold = .();

		CapsuleShape capsule;
		if (!storage.shapes.TryGetCapsuleAt(capsuleIndex.shape, out capsule))
			return false;

		Vector2D p1, p2;
		GetCapsuleEndpoints(storage, capsuleIndex.body, capsule, out p1, out p2);

		Vector2D edge = segment.p2 - segment.p1;
		float length = edge.Length;
		if (length <= Epsilon)
			return false;

		Vector2D direction = edge / length;
		Vector2D edgeNormal = direction.Perp;
		Vector2D capsuleCenter = (p1 + p2) * 0.5f;
		float side = Vector2D.Dot(edgeNormal, capsuleCenter - segment.p1);
		if (segment.isOneSided)
		{
			if (side <= 0.0f)
				return false;
		}
		else if (side < 0.0f)
		{
			edgeNormal = -edgeNormal;
		}

		Vector2D corePoint, edgePoint;
		float distanceSq = ClosestPointsBetweenSegments(
			p1, p2, segment.p1, segment.p2, out corePoint, out edgePoint);
		if (distanceSq >= capsule.radius * capsule.radius)
			return false;

		float distance = Math.Sqrt(distanceSq);
		Vector2D normal = distance > Epsilon ? (corePoint - edgePoint) / distance : edgeNormal;

		float parameter = Vector2D.Dot(edgePoint - segment.p1, direction) / length;
		if (parameter <= GhostTolerance)
			normal = ClampGhostNormal(segment, true, edgeNormal, normal);
		else if (parameter >= 1.0f - GhostTolerance)
			normal = ClampGhostNormal(segment, false, edgeNormal, normal);

		// Parallel side contact: clip the capsule surface line to the edge span
		// so a capsule sliding along chain terrain gets a stable two-point face.
		Vector2D coreAxis = p2 - p1;
		float coreLength = coreAxis.Length;
		if (coreLength > Epsilon)
		{
			Vector2D coreDirection = coreAxis / coreLength;
			if (Math.Abs(Vector2D.Cross(coreDirection, direction)) < CapsuleFaceTolerance)
			{
				Vector2D tangent = normal.Perp;
				float minCoordinate = Math.Min(Vector2D.Dot(segment.p1, tangent), Vector2D.Dot(segment.p2, tangent));
				float maxCoordinate = Math.Max(Vector2D.Dot(segment.p1, tangent), Vector2D.Dot(segment.p2, tangent));

				Vector2D sideStart = p1 - normal * capsule.radius;
				Vector2D sideEnd = p2 - normal * capsule.radius;

				Vector2D clippedStart, clippedEnd;
				int clippedCount = ClipSegmentToSlab(
					sideStart, sideEnd, tangent, minCoordinate, maxCoordinate,
					out clippedStart, out clippedEnd);

				for (int i = 0; i < clippedCount; i++)
				{
					Vector2D point = i == 0 ? clippedStart : clippedEnd;
					float separation = Vector2D.Dot(point - segment.p1, normal);
					if (separation > 0.0f)
						continue;
					manifold.AddPoint(point, -separation, MakeFeatureId(0, 0, i));
				}

				if (manifold.pointCount > 0)
				{
					OrderPointsAlongTangent(ref manifold, tangent);
					manifold.normal = normal;
					return true;
				}
			}
		}

		float penetration = capsule.radius - Vector2D.Dot(corePoint - edgePoint, normal);
		if (penetration <= 0.0f)
			return false;

		manifold.normal = normal;
		manifold.AddPoint(corePoint - normal * capsule.radius, penetration, FeaturePoint);
		return true;
	}

	// Box vs Segment. The box is A and the segment is B, so the normal points
	// from the segment toward the box.
	private static bool BoxVsSegment(BodyStorage storage, Part boxIndex, SegmentShape segment, out ContactManifold manifold)
	{
		manifold = .();

		BoxShape boxShape;
		if (!storage.shapes.TryGetBoxAt(boxIndex.shape, out boxShape))
			return false;

		float rotation = storage.rotations[boxIndex.body];
		Vector2D center = boxShape.GetCenter(storage.positions[boxIndex.body], rotation);
		WorldPolygon polygon = WorldPolygon.FromOrientedBox(center, rotation, boxShape.halfExtents);
		return SegmentVsWorldPolygon(segment, polygon, out manifold);
	}

	// Polygon vs Segment. The polygon is A and the segment is B, so the normal
	// points from the segment toward the polygon.
	private static bool PolygonVsSegment(BodyStorage storage, Part polygonIndex, SegmentShape segment, out ContactManifold manifold)
	{
		manifold = .();

		PolygonShape polygon;
		if (!storage.shapes.TryGetPolygonAt(polygonIndex.shape, out polygon))
			return false;

		WorldPolygon worldPolygon = WorldPolygon.FromPolygon(polygon, storage.positions[polygonIndex.body], storage.rotations[polygonIndex.body]);
		return SegmentVsWorldPolygon(segment, worldPolygon, out manifold);
	}

	// One-sided segment against a convex polygon (a box is expressed as one).
	// The segment is the reference face: the incident polygon edge is clipped to
	// the segment span, points in front of the one-sided surface are discarded,
	// and the result is emitted with the segment normal. The normal points from
	// the segment toward the polygon.
	private static bool SegmentVsWorldPolygon(SegmentShape segment, WorldPolygon other, out ContactManifold manifold)
	{
		manifold = .();
		if (other.count < 3)
			return false;

		Vector2D edge = segment.p2 - segment.p1;
		float length = edge.Length;
		if (length <= Epsilon)
			return false;

		Vector2D direction = edge / length;
		Vector2D edgeNormal = direction.Perp;

		float side = Vector2D.Dot(edgeNormal, other.center - segment.p1);
		if (segment.isOneSided)
		{
			if (side <= 0.0f)
				return false;
		}
		else if (side < 0.0f)
		{
			edgeNormal = -edgeNormal;
		}

		Vector2D tangent = edgeNormal.Perp;
		float minCoordinate = Math.Min(Vector2D.Dot(segment.p1, tangent), Vector2D.Dot(segment.p2, tangent));
		float maxCoordinate = Math.Max(Vector2D.Dot(segment.p1, tangent), Vector2D.Dot(segment.p2, tangent));

		int incidentFace = 0;
		float bestOpposition = float.MaxValue;
		for (int i = 0; i < other.count; i++)
		{
			float opposition = Vector2D.Dot(other.normals[i], edgeNormal);
			if (opposition < bestOpposition)
			{
				bestOpposition = opposition;
				incidentFace = i;
			}
		}

		Vector2D incidentStart = other.vertices[incidentFace];
		Vector2D incidentEnd = other.vertices[(incidentFace + 1) % other.count];

		Vector2D clippedStart, clippedEnd;
		int clippedCount = ClipSegmentToSlab(
			incidentStart, incidentEnd, tangent, minCoordinate, maxCoordinate,
			out clippedStart, out clippedEnd);

		for (int i = 0; i < clippedCount; i++)
		{
			Vector2D point = i == 0 ? clippedStart : clippedEnd;
			float separation = Vector2D.Dot(point - segment.p1, edgeNormal) - other.radius;
			if (separation > 0.0f)
				continue;
			manifold.AddPoint(point, -separation, MakeFeatureId(incidentFace, 0, i));
		}

		if (manifold.pointCount == 0)
		{
			// Fallback: deepest polygon vertex behind the one-sided surface that
			// still lies within the segment span.
			float deepestSeparation = 0.0f;
			Vector2D deepestPoint = .Zero;
			for (int i = 0; i < other.count; i++)
			{
				Vector2D vertex = other.vertices[i];
				float coordinate = Vector2D.Dot(vertex, tangent);
				if (coordinate < minCoordinate - Epsilon || coordinate > maxCoordinate + Epsilon)
					continue;

				float separation = Vector2D.Dot(vertex - segment.p1, edgeNormal) - other.radius;
				if (separation < deepestSeparation)
				{
					deepestSeparation = separation;
					deepestPoint = vertex;
				}
			}

			if (deepestSeparation >= 0.0f)
				return false;
			manifold.AddPoint(deepestPoint, -deepestSeparation, MakeFeatureId(incidentFace, 0, 0));
		}

		OrderPointsAlongTangent(ref manifold, tangent);
		manifold.normal = edgeNormal; // segment -> polygon
		return true;
	}

	// Ghost-vertex anti-snagging: at a ghosted endpoint, a candidate contact
	// normal outside the convex Voronoi cone between the neighbouring edge normal
	// and this edge normal is clamped to this edge normal. A flat seam (parallel
	// adjacents) therefore always resolves straight out of the tiled surface.
	private static Vector2D ClampGhostNormal(SegmentShape segment, bool atStart, Vector2D edgeNormal, Vector2D candidate)
	{
		if (!segment.hasGhostVertices)
			return candidate;

		Vector2D adjacentEdge = atStart
			? segment.p1 - segment.ghostPrev
			: segment.ghostNext - segment.p2;
		if (adjacentEdge.LengthSquared <= Epsilon * Epsilon)
			return candidate;

		Vector2D adjacentNormal = adjacentEdge.Normalized.Perp;
		// Two-sided segments may present their back face; mirror the neighbour normal with it.
		if (Vector2D.Dot(edgeNormal, (segment.p2 - segment.p1).Perp) < 0.0f)
			adjacentNormal = -adjacentNormal;
		float corner = Vector2D.Cross(adjacentNormal, edgeNormal);
		if (Math.Abs(corner) <= ParallelTolerance)
			return edgeNormal;

		bool inside;
		if (corner > 0.0f)
		{
			inside = Vector2D.Cross(adjacentNormal, candidate) >= -ParallelTolerance
				&& Vector2D.Cross(candidate, edgeNormal) >= -ParallelTolerance;
		}
		else
		{
			inside = Vector2D.Cross(adjacentNormal, candidate) <= ParallelTolerance
				&& Vector2D.Cross(candidate, edgeNormal) <= ParallelTolerance;
		}

		return inside ? candidate : edgeNormal;
	}

	private static float MaxPolygonSeparation(PolygonShape polygon, Vector2D localPoint)
	{
		float result = -float.MaxValue;
		for (int i = 0; i < polygon.count; i++)
		{
			float separation = Vector2D.Dot(polygon.normals[i], localPoint - polygon.vertices[i]);
			if (separation > result)
				result = separation;
		}
		return result;
	}

	private static int NearestPolygonEdge(PolygonShape polygon, Vector2D localPoint)
	{
		int bestEdge = 0;
		float bestDistanceSq = float.MaxValue;
		for (int i = 0; i < polygon.count; i++)
		{
			int next = (i + 1) % polygon.count;
			Vector2D closest = ClosestPointOnSegment(localPoint, polygon.vertices[i], polygon.vertices[next]);
			float distanceSq = (localPoint - closest).LengthSquared;
			if (distanceSq < bestDistanceSq)
			{
				bestDistanceSq = distanceSq;
				bestEdge = i;
			}
		}
		return bestEdge;
	}

	private static uint32 MakePolygonFeatureId(int referenceSource, int referenceFace, int incidentFace, int pointIndex)
	{
		return (uint32)0x80000000
			| ((uint32)referenceSource << 16)
			| ((uint32)(referenceFace & 0xF) << 8)
			| ((uint32)(incidentFace & 0xF) << 4)
			| (uint32)(pointIndex & 0xF);
	}

	private static AxisTest TestBoxAxis(OBB obbA, OBB obbB, Vector2D axis, Vector2D centerDelta)
	{
		AxisTest result = .();

		float radiusA = obbA.ProjectRadius(axis);
		float radiusB = obbB.ProjectRadius(axis);
		float distance = Vector2D.Dot(centerDelta, axis);
		float penetration = radiusA + radiusB - Math.Abs(distance);

		if (penetration <= 0.0f)
			return result;

		result.overlaps = true;
		result.penetration = penetration;
		result.normal = distance >= 0.0f ? axis : -axis; // bodyB -> bodyA
		return result;
	}

	private static bool TestCapsuleAxis(
		OBB obb, Vector2D capsuleCenter, Vector2D segmentDelta, float radius,
		Vector2D axis, int source,
		ref float bestPenetration, ref Vector2D bestOutward, ref int bestSource)
	{
		float radiusBox = obb.ProjectRadius(axis);
		float radiusCapsule = Math.Abs(Vector2D.Dot(segmentDelta, axis)) * 0.5f + radius;
		float distance = Vector2D.Dot(capsuleCenter - obb.center, axis);
		float penetration = radiusBox + radiusCapsule - Math.Abs(distance);

		if (penetration <= 0.0f)
			return false;

		if (penetration < bestPenetration || bestSource < 0)
		{
			bestPenetration = penetration;
			bestOutward = distance >= 0.0f ? axis : -axis; // shape -> capsule
			bestSource = source;
		}

		return true;
	}

	private static void GetCapsuleEndpoints(BodyStorage storage, int index, CapsuleShape capsule, out Vector2D p1, out Vector2D p2)
	{
		Vector2D position = storage.positions[index];
		float rotation = storage.rotations[index];
		p1 = position + capsule.p1.Rotate(rotation);
		p2 = position + capsule.p2.Rotate(rotation);
	}

	private static Vector2D ClosestPointOnSegment(Vector2D point, Vector2D p1, Vector2D p2)
	{
		Vector2D segment = p2 - p1;
		float lengthSq = segment.LengthSquared;
		if (lengthSq <= Epsilon * Epsilon)
			return p1;

		float t = Math.Clamp(Vector2D.Dot(point - p1, segment) / lengthSq, 0.0f, 1.0f);
		return p1 + segment * t;
	}

	// Closest point pair between two 2D segments, returning the squared distance.
	// This is the standard parametric solution with all four endpoint clamping
	// cases handled explicitly.
	private static float ClosestPointsBetweenSegments(
		Vector2D p1, Vector2D q1, Vector2D p2, Vector2D q2,
		out Vector2D closest1, out Vector2D closest2)
	{
		Vector2D d1 = q1 - p1;
		Vector2D d2 = q2 - p2;
		Vector2D r = p1 - p2;

		float a = Vector2D.Dot(d1, d1);
		float e = Vector2D.Dot(d2, d2);
		float f = Vector2D.Dot(d2, r);

		float s = 0.0f;
		float t = 0.0f;
		float epsilonSq = Epsilon * Epsilon;

		if (a <= epsilonSq && e <= epsilonSq)
		{
			s = 0.0f;
			t = 0.0f;
		}
		else if (a <= epsilonSq)
		{
			s = 0.0f;
			t = Math.Clamp(f / e, 0.0f, 1.0f);
		}
		else
		{
			float c = Vector2D.Dot(d1, r);
			if (e <= epsilonSq)
			{
				t = 0.0f;
				s = Math.Clamp(-c / a, 0.0f, 1.0f);
			}
			else
			{
				float b = Vector2D.Dot(d1, d2);
				float denominator = a * e - b * b;

				if (denominator > epsilonSq)
					s = Math.Clamp((b * f - c * e) / denominator, 0.0f, 1.0f);
				else
					s = 0.0f;

				t = (b * s + f) / e;

				if (t < 0.0f)
				{
					t = 0.0f;
					s = Math.Clamp(-c / a, 0.0f, 1.0f);
				}
				else if (t > 1.0f)
				{
					t = 1.0f;
					s = Math.Clamp((b - c) / a, 0.0f, 1.0f);
				}
			}
		}

		closest1 = p1 + d1 * s;
		closest2 = p2 + d2 * t;
		return (closest1 - closest2).LengthSquared;
	}

	// Closest point pair between a segment and an orthonormal box in its local
	// space. The closest features between a segment and an axis-aligned rectangle
	// are covered by testing the four rectangle edges plus the inside cases.
	private static float ClosestSegmentToOBB(OBB obb, Vector2D p1, Vector2D p2, out Vector2D segmentPoint, out Vector2D boxPoint)
	{
		Vector2D localP1 = obb.ToLocal(p1);
		Vector2D localP2 = obb.ToLocal(p2);
		Vector2D halfExtents = obb.halfExtents;

		if (Math.Abs(localP1.x) <= halfExtents.x && Math.Abs(localP1.y) <= halfExtents.y)
		{
			segmentPoint = p1;
			boxPoint = p1;
			return 0.0f;
		}

		if (Math.Abs(localP2.x) <= halfExtents.x && Math.Abs(localP2.y) <= halfExtents.y)
		{
			segmentPoint = p2;
			boxPoint = p2;
			return 0.0f;
		}

		float bestDistanceSq = float.MaxValue;
		Vector2D bestSegment = localP1;
		Vector2D bestBox = localP1;

		for (int edge = 0; edge < 4; edge++)
		{
			Vector2D edgeStart;
			Vector2D edgeEnd;
			switch (edge)
			{
			case 0:
				edgeStart = .(-halfExtents.x, -halfExtents.y);
				edgeEnd = .(halfExtents.x, -halfExtents.y);
			case 1:
				edgeStart = .(halfExtents.x, -halfExtents.y);
				edgeEnd = .(halfExtents.x, halfExtents.y);
			case 2:
				edgeStart = .(halfExtents.x, halfExtents.y);
				edgeEnd = .(-halfExtents.x, halfExtents.y);
			default:
				edgeStart = .(-halfExtents.x, halfExtents.y);
				edgeEnd = .(-halfExtents.x, -halfExtents.y);
			}

			Vector2D edgeClosestSegment, edgeClosestBox;
			float distanceSq = ClosestPointsBetweenSegments(localP1, localP2, edgeStart, edgeEnd, out edgeClosestSegment, out edgeClosestBox);
			if (distanceSq < bestDistanceSq)
			{
				bestDistanceSq = distanceSq;
				bestSegment = edgeClosestSegment;
				bestBox = edgeClosestBox;
			}
		}

		segmentPoint = obb.ToWorld(bestSegment);
		boxPoint = obb.ToWorld(bestBox);
		return bestDistanceSq;
	}

	// Clips a segment to the slab [minCoord, maxCoord] along the tangent axis.
	// Returns 0, 1 or 2 points in the out parameters.
	private static int ClipSegmentToSlab(
		Vector2D p0, Vector2D p1, Vector2D tangent, float minCoord, float maxCoord,
		out Vector2D clipped0, out Vector2D clipped1)
	{
		clipped0 = p0;
		clipped1 = p1;

		float t0 = Vector2D.Dot(p0, tangent);
		float t1 = Vector2D.Dot(p1, tangent);
		float delta = t1 - t0;

		float startFraction = 0.0f;
		float endFraction = 1.0f;

		if (Math.Abs(delta) <= Epsilon)
		{
			if (t0 < minCoord || t0 > maxCoord)
				return 0;
		}
		else
		{
			float minFraction = (minCoord - t0) / delta;
			float maxFraction = (maxCoord - t0) / delta;

			float enterFraction = Math.Min(minFraction, maxFraction);
			float exitFraction = Math.Max(minFraction, maxFraction);

			startFraction = Math.Max(0.0f, enterFraction);
			endFraction = Math.Min(1.0f, exitFraction);

			if (startFraction > endFraction)
				return 0;
		}

		Vector2D direction = p1 - p0;
		clipped0 = p0 + direction * startFraction;
		clipped1 = p0 + direction * endFraction;

		if (endFraction - startFraction <= Epsilon)
			return 1;

		return 2;
	}

	private static void OrderPointsAlongTangent(ref ContactManifold manifold, Vector2D tangent)
	{
		if (manifold.pointCount != 2)
			return;

		float coordinate0 = Vector2D.Dot(manifold.points[0].position, tangent);
		float coordinate1 = Vector2D.Dot(manifold.points[1].position, tangent);
		if (coordinate0 <= coordinate1)
			return;

		ContactPoint swap = manifold.points[0];
		manifold.points[0] = manifold.points[1];
		manifold.points[1] = swap;
	}

	private static uint32 MakeFeatureId(int referenceSource, int incidentSource, int pointIndex)
	{
		return ((uint32)referenceSource << 8) | ((uint32)incidentSource << 4) | (uint32)pointIndex;
	}

	private static Vector2D ProjectOntoLine(Vector2D linePoint, Vector2D direction, float coordinate)
	{
		return linePoint + direction * (coordinate - Vector2D.Dot(linePoint, direction));
	}
}


// ---------------------------------------------------------------------------
// src/Collision/ConstraintGraph.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Collision;

// One colorable unit: a solid contact manifold or one active joint block. Body
// slots are already resolved (a world anchor / destroyed body is -1), so the
// coloring pass never touches handles.
public enum ConstraintItemKind : uint8
{
	Contact = 0,
	Joint = 1
}

public struct ConstraintItem
{
	public int indexA;      // Body slot, -1 for a world anchor or invalid body
	public int indexB;
	public int indexC;      // Extra bodies of a multi-body joint row (Gear)
	public int indexD;
	public int payload;     // Manifold index (Contact) or joint slot (Joint)
	public ConstraintItemKind kind;
}

// Deterministic greedy graph coloring of the combined contact + joint constraint
// list for the per-color parallel velocity and position solvers.
//
// Items are colored in their existing deterministic order: every contact
// manifold in pair-key order, then every active joint in (JointType, jointIndex)
// order. Two items that share a mutable body (invMass or invInertia non-zero)
// never share a color, so every body is written by at most one block per color
// and a color batch can be dispatched across workers without locks. Static
// bodies are never marked busy, which lets every contact against the same floor
// or wall land in color 0.
//
// The hot path keeps one uint64 "used colors" mask per body slot. A mask only
// fills all 64 bits after a body has met 64 differently colored items; that
// pathological case falls back to per-color bucket lists of body slots, which
// stay deterministic because they are filled in the same item order.
//
// All storage is owned and reused: AssignColors() neither allocates in steady
// state nor lets container iteration order influence the result.
public class ConstraintGraph
{
	// Colors below this capacity are tracked in one bitmask per body.
	private const int BitColorCapacity = 64;

	// Per body slot: bit c set when an item of color c (c < 64) already uses
	// this mutable body.
	private List<uint64> bodyColorMasks = new .() ~ delete _;

	// Items in color-major order. The items of color c occupy
	// [colorStarts[c], colorStarts[c + 1]).
	private List<ConstraintItem> colorItems = new .() ~ delete _;
	private List<int> colorStarts = new .() ~ delete _;

	// Scratch used while assigning: the color chosen for each input item and the
	// write cursor of every color during the color-major fill.
	private List<int> itemColors = new .() ~ delete _;
	private List<int> colorFill = new .() ~ delete _;

	// Colors >= 64 keep their member body slots here as one flat range per color.
	private List<int> overflowBodies = new .() ~ delete _;
	private List<int> overflowStarts = new .() ~ delete _;
	private List<int> overflowCounts = new .() ~ delete _;

	// Validation scratch, only touched by Validate().
	private List<int> validationBodyStamps = new .() ~ delete _;
	private List<int> validationItemStamps = new .() ~ delete _;
	private int validationToken = 0;

	public int ColorCount => colorStarts.Count - 1;
	public int ItemCount => colorItems.Count;

	public this()
	{
		// An empty graph has zero colors; AssignColors() rebuilds this list.
		colorStarts.Add(0);
	}

	public int GetColorStart(int color) => colorStarts[color];
	public int GetColorEnd(int color) => colorStarts[color + 1];
	public ConstraintItem GetItem(int position) => colorItems[position];

	// Colors the given items. Item order is the deterministic input order; body
	// slots were resolved by the world, so stale handles simply contribute no
	// conflict.
	public void AssignColors(BodyStorage storage, List<ConstraintItem> items)
	{
		colorItems.Clear();
		colorStarts.Clear();
		colorFill.Clear();
		overflowBodies.Clear();
		overflowStarts.Clear();
		overflowCounts.Clear();

		int slotCount = storage.generations.Count;
		bodyColorMasks.Resize(slotCount);
		for (int i = 0; i < slotCount; i++)
			bodyColorMasks[i] = 0;

		itemColors.Resize(items.Count);

		int maxColor = -1;
		for (int itemIndex = 0; itemIndex < items.Count; itemIndex++)
		{
			ConstraintItem item = items[itemIndex];

			bool mutableA = item.indexA >= 0 && IsMutable(storage, item.indexA);
			bool mutableB = item.indexB >= 0 && IsMutable(storage, item.indexB);
			bool mutableC = item.indexC >= 0 && IsMutable(storage, item.indexC);
			bool mutableD = item.indexD >= 0 && IsMutable(storage, item.indexD);

			uint64 forbidden = 0;
			if (mutableA)
				forbidden = forbidden | bodyColorMasks[item.indexA];
			if (mutableB)
				forbidden = forbidden | bodyColorMasks[item.indexB];
			if (mutableC)
				forbidden = forbidden | bodyColorMasks[item.indexC];
			if (mutableD)
				forbidden = forbidden | bodyColorMasks[item.indexD];

			int color;
			if (forbidden != ~(uint64)0)
			{
				color = 0;
				while ((forbidden & ((uint64)1 << color)) != 0)
					color++;
			}
			else
			{
				// Every color below 64 is taken by one of the bodies; look in the
				// overflow buckets instead.
				color = FindOverflowColor(mutableA, item.indexA, mutableB, item.indexB,
					mutableC, item.indexC, mutableD, item.indexD);
			}

			itemColors[itemIndex] = color;
			if (color > maxColor)
				maxColor = color;

			if (mutableA)
				MarkBodyColor(item.indexA, color);
			if (mutableB)
				MarkBodyColor(item.indexB, color);
			if (mutableC && item.indexC != item.indexA && item.indexC != item.indexB)
				MarkBodyColor(item.indexC, color);
			if (mutableD && item.indexD != item.indexA && item.indexD != item.indexB && item.indexD != item.indexC)
				MarkBodyColor(item.indexD, color);
		}

		// Colors are assigned from the lowest free index up, so the used colors are
		// exactly [0, maxColor].
		int colorCount = maxColor + 1;
		colorStarts.Resize(colorCount + 1);
		colorFill.Resize(colorCount);
		for (int color = 0; color < colorCount; color++)
			colorFill[color] = 0;
		for (int itemIndex = 0; itemIndex < items.Count; itemIndex++)
			colorFill[itemColors[itemIndex]]++;

		int total = 0;
		for (int color = 0; color < colorCount; color++)
		{
			colorStarts[color] = total;
			total += colorFill[color];
		}
		colorStarts[colorCount] = total;

		colorItems.Resize(total);
		for (int color = 0; color < colorCount; color++)
			colorFill[color] = 0;
		for (int itemIndex = 0; itemIndex < items.Count; itemIndex++)
		{
			int color = itemColors[itemIndex];
			colorItems[colorStarts[color] + colorFill[color]] = items[itemIndex];
			colorFill[color]++;
		}
	}

	// Verifies the coloring invariant for a test: every item appears exactly once
	// and no mutable body appears twice within one color batch.
	public bool Validate(BodyStorage storage, List<ConstraintItem> items)
	{
		if (itemColors.Count != items.Count)
			return false;
		if (ItemCount != items.Count)
			return false;

		int slotCount = storage.generations.Count;
		validationBodyStamps.Resize(slotCount);

		// Contact payloads are manifold indices and joint payloads are joint
		// slots; (kind, payload) uniquely identifies one input item. Size the
		// stamp array to the highest key instead of the item count because joint
		// slots may have holes from free-list reuse.
		int maxKey = 0;
		for (int i = 0; i < items.Count; i++)
		{
			int key = ItemKey(items[i]);
			if (key > maxKey)
				maxKey = key;
		}
		validationItemStamps.Resize(maxKey + 1);

		int itemToken = NextValidationToken();
		for (int color = 0; color < ColorCount; color++)
		{
			// A fresh stamp token per color: bodies may legitimately appear in
			// several colors, just never twice within one color batch.
			int bodyToken = NextValidationToken();
			int start = GetColorStart(color);
			int end = GetColorEnd(color);
			for (int position = start; position < end; position++)
			{
				ConstraintItem item = colorItems[position];
				int key = ItemKey(item);
				if (validationItemStamps[key] == itemToken)
					return false;
				validationItemStamps[key] = itemToken;

				if (item.indexA >= 0 && IsMutable(storage, item.indexA))
				{
					if (validationBodyStamps[item.indexA] == bodyToken)
						return false;
					validationBodyStamps[item.indexA] = bodyToken;
				}

				if (item.indexB >= 0 && IsMutable(storage, item.indexB))
				{
					if (validationBodyStamps[item.indexB] == bodyToken)
						return false;
					validationBodyStamps[item.indexB] = bodyToken;
				}

				if (item.indexC >= 0 && IsMutable(storage, item.indexC))
				{
					if (validationBodyStamps[item.indexC] == bodyToken)
						return false;
					validationBodyStamps[item.indexC] = bodyToken;
				}

				if (item.indexD >= 0 && IsMutable(storage, item.indexD))
				{
					if (validationBodyStamps[item.indexD] == bodyToken)
						return false;
					validationBodyStamps[item.indexD] = bodyToken;
				}
			}
		}

		return true;
	}

	// Stamp tokens avoid clearing the whole stamp lists on every call. On the
	// (practically unreachable) wrap the lists are zeroed and the token restarts.
	private int NextValidationToken()
	{
		validationToken++;
		if (validationToken <= 0)
		{
			for (int i = 0; i < validationBodyStamps.Count; i++)
				validationBodyStamps[i] = 0;
			for (int i = 0; i < validationItemStamps.Count; i++)
				validationItemStamps[i] = 0;
			validationToken = 1;
		}
		return validationToken;
	}

	public int GetBufferCapacity()
	{
		return bodyColorMasks.Capacity + colorItems.Capacity + colorStarts.Capacity
			+ itemColors.Capacity + colorFill.Capacity
			+ overflowBodies.Capacity + overflowStarts.Capacity + overflowCounts.Capacity
			+ validationBodyStamps.Capacity + validationItemStamps.Capacity;
	}

	private static int ItemKey(ConstraintItem item)
	{
		return (int)item.kind * 1000003 + item.payload;
	}

	private static bool IsMutable(BodyStorage storage, int index)
	{
		if (index < 0 || index >= storage.invMasses.Count)
			return false;
		return storage.invMasses[index] != 0.0f || storage.invInertias[index] != 0.0f;
	}

	private void MarkBodyColor(int bodyIndex, int color)
	{
		if (color < BitColorCapacity)
		{
			bodyColorMasks[bodyIndex] = bodyColorMasks[bodyIndex] | ((uint64)1 << color);
			return;
		}

		int bucket = color - BitColorCapacity;
		while (overflowCounts.Count <= bucket)
		{
			overflowStarts.Add(overflowBodies.Count);
			overflowCounts.Add(0);
		}

		overflowBodies.Add(bodyIndex);
		overflowCounts[bucket] = overflowCounts[bucket] + 1;
	}

	private int FindOverflowColor(bool mutableA, int indexA, bool mutableB, int indexB,
		bool mutableC, int indexC, bool mutableD, int indexD)
	{
		int bucket = 0;
		while (bucket < overflowCounts.Count)
		{
			bool conflict = false;
			if (mutableA && OverflowContains(bucket, indexA))
				conflict = true;
			if (!conflict && mutableB && OverflowContains(bucket, indexB))
				conflict = true;
			if (!conflict && mutableC && OverflowContains(bucket, indexC))
				conflict = true;
			if (!conflict && mutableD && OverflowContains(bucket, indexD))
				conflict = true;

			if (!conflict)
				return BitColorCapacity + bucket;
			bucket++;
		}

		return BitColorCapacity + bucket;
	}

	private bool OverflowContains(int bucket, int bodyIndex)
	{
		int start = overflowStarts[bucket];
		int count = overflowCounts[bucket];
		for (int i = 0; i < count; i++)
		{
			if (overflowBodies[start + i] == bodyIndex)
				return true;
		}
		return false;
	}
}


// ---------------------------------------------------------------------------
// src/Collision/ContactManifold.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Collision;

// One contact within a manifold. featureId identifies the pair of shape
// features (reference face, incident face, cap or endpoint) that produced the
// point, so the warm-started solver can match cached impulses across ticks.
// normalImpulse and tangentImpulse hold the accumulated solver impulses used by
// warm starting; the P2b narrowphase leaves them zero and P3b fills them.
public struct ContactPoint
{
	public Vector2D position;    // World-space contact position
	public float penetration;    // Positive overlap depth along the manifold normal
	public uint32 featureId;     // Deterministic feature pair / point identifier
	public float normalImpulse;  // Accumulated normal impulse (warm start)
	public float tangentImpulse; // Accumulated tangent impulse (warm start)
}

// A contact manifold holds up to two contact points for the pair. The normal
// always points from bodyB toward bodyA, and points are ordered deterministically
// by the narrowphase so the same pair produces the same manifold regardless of
// which order the broadphase reports it in.
public struct ContactManifold
{
	public const int MaxPoints = 2;

	public BodyId bodyA;
	public BodyId bodyB;
	public int32 shapeA;         // Shape meta index of the collider on bodyA
	public int32 shapeB;
	public Vector2D normal;      // Points from bodyB toward bodyA
	public uint64 pairKey;       // Canonical pair key, independent of argument order
	public uint64 subKey;        // Decomposed shape sub-key (chain shape index + segment), 0 otherwise
	public ColliderType typeA;
	public ColliderType typeB;
	public bool isSensor;        // Sensors generate events but no impulse response
	public uint32 color;         // Deterministic debug color derived from pairKey
	public int pointCount;
	public ContactPoint[MaxPoints] points;

	// Pair material of a solid manifold, filled before the solver (after the
	// one-way test and the contact filter).
	public float friction;
	public float restitution;
	public float tangentSpeed;

	// Legacy single-point convenience: the deepest contact.
	public Vector2D contactPoint => points[0].position;

	// Every point is still a gap wider than the slop (only with speculative contacts on).
	public bool IsSpeculative
	{
		get
		{
			for (int i = 0; i < pointCount; i++)
			{
				if (points[i].penetration >= -PhysicsSettings.LinearSlop)
					return false;
			}
			return pointCount > 0;
		}
	}

	// Speculative and never pushed: invisible to post-solve reports and the cache.
	public bool IsUntouched
	{
		get
		{
			if (!IsSpeculative)
				return false;
			for (int i = 0; i < pointCount; i++)
			{
				if (points[i].normalImpulse > 0.0f)
					return false;
			}
			return true;
		}
	}

	public float MaxPenetration
	{
		get
		{
			float result = 0.0f;
			for (int i = 0; i < pointCount; i++)
			{
				if (points[i].penetration > result)
					result = points[i].penetration;
			}
			return result;
		}
	}

	public void AddPoint(Vector2D position, float penetration, uint32 featureId) mut
	{
		if (pointCount >= MaxPoints)
			return;

		ContactPoint point = .();
		point.position = position;
		point.penetration = penetration;
		point.featureId = featureId;
		points[pointCount] = point;
		pointCount++;
	}

	// Canonical pair key packs the two body indices in ascending order so the key
	// does not depend on canonical narrowphase ordering. Generations are not
	// packed in; cache consumers must validate the stored body handles.
	public static uint64 ComputePairKey(BodyId bodyA, BodyId bodyB)
	{
		uint32 lowIndex = bodyA.index <= bodyB.index ? bodyA.index : bodyB.index;
		uint32 highIndex = bodyA.index <= bodyB.index ? bodyB.index : bodyA.index;
		return ((uint64)lowIndex << 32) | (uint64)highIndex;
	}

	// Sub-key for a decomposed shape (currently chain segments): the owning shape
	// index in the high half and the segment index in the low half. A zero value
	// means the pair produced a single manifold from whole shapes.
	public static uint64 ComputeSubKey(int shapeIndex, int segmentIndex)
	{
		return ((uint64)(uint32)shapeIndex << 32) | (uint64)(uint32)segmentIndex;
	}

	// Key into PhysicsWorld.manifoldCache. A pair that produced a single manifold
	// keys directly on its pairKey so the common case stays a plain pair lookup;
	// decomposed sub-manifolds (chain segments) mix the sub-key in so every
	// manifold of the tick gets its own cache slot.
	public static uint64 ComputeCacheKey(uint64 pairKey, uint64 subKey)
	{
		if (subKey == 0)
			return pairKey;
		return pairKey ^ PhysicsMath.MixBits(subKey);
	}

	// Mirrors the manifold back to the caller's argument order after the
	// canonical (typeA <= typeB) dispatch computed it. Contact points keep their
	// order, so Detect(A, B) and Detect(B, A) share identical point arrays.
	public void SwapBodies() mut
	{
		BodyId previousA = bodyA;
		bodyA = bodyB;
		bodyB = previousA;

		int32 previousShape = shapeA;
		shapeA = shapeB;
		shapeB = previousShape;

		ColliderType previousType = typeA;
		typeA = typeB;
		typeB = previousType;

		normal = -normal;
	}
}

// Serialized form of one cached contact impulse. The warm-started solver stores
// more than this in PhysicsWorld.manifoldCache (matched by feature id), but a
// snapshot only needs the impulse values and the identity of the point that
// owned them. Entries are emitted in manifold order, so pairKey is non-decreasing
// and snapshots stay deterministic.
[System.Reflect(.NonStaticFields)]
public struct WarmStartImpulse
{
	public uint64 pairKey;
	public uint64 subKey;
	public uint32 featureId;
	public Vector2D position;      // World contact position (nearest-point matching)
	public float normalImpulse;
	public float tangentImpulse;

	public this(uint64 pairKey, uint64 subKey, uint32 featureId, Vector2D position, float normalImpulse, float tangentImpulse)
	{
		this.pairKey = pairKey;
		this.subKey = subKey;
		this.featureId = featureId;
		this.position = position;
		this.normalImpulse = normalImpulse;
		this.tangentImpulse = tangentImpulse;
	}
}


// ---------------------------------------------------------------------------
// src/Collision/ImpulseSolver.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Collision;

// One contact point prepared for the sequential impulse velocity solve and the
// non-linear Gauss-Seidel position solve. Effective masses and the contact
// anchors are precomputed once per tick; the iterations only read velocities and
// positions from the storage.
public struct ContactConstraint
{
	public int indexA;
	public int indexB;
	public int manifoldIndex;
	public int pointIndex;
	public Vector2D normal;          // From bodyB toward bodyA
	public Vector2D tangent;         // Perpendicular to the normal, fixed per manifold
	public Vector2D anchorA;         // contact point - bodyA position at tick start
	public Vector2D anchorB;         // contact point - bodyB position at tick start
	public Vector2D startPositionA;
	public Vector2D startPositionB;
	public float startRotationA;
	public float startRotationB;
	public float separation;         // Positive overlap depth at tick start
	public float friction;
	public float tangentSpeed;       // Conveyor speed added in the friction row
	public float normalMass;
	public float tangentMass;
	public float normalImpulse;      // Total accumulated normal impulse
	public float tangentImpulse;     // Total accumulated tangent impulse
	public float rollingImpulse;     // Total accumulated rolling-resistance impulse this tick
	public float rollingDrag;        // Pair angular drag that drives rolling resistance (0 disables)
	public float rollingRadius;      // Effective lever arm of the rolling torque
	public float restitutionBias;    // Target separation velocity from restitution (negative: allowed approach)
}

// Which row array a block addresses. Contact blocks index ContactConstraint
// entries (one normal + one friction constraint per point, fused exactly as the
// pre-joint solver did); joint blocks index the JointSolver's shared
// ConstraintRow array.
public enum ConstraintBlockKind : uint8
{
	Contact = 0,
	Joint = 1
}

// The unified block unit shared by contacts and joints. A block is the smallest
// unit the parallel solver may hand to one worker: the two points of a manifold,
// or every row of one joint, share a body pair and must stay on one thread. The
// world fills this list color-major and dispatches one color range at a time.
public struct ConstraintBlock
{
	public int start;
	public int count;
	public ConstraintBlockKind kind;
	public int joint;                // Joint index of a joint block
}

// Shared row representation for joint constraints: a 2D linear Jacobian plus an
// angular Jacobian per body, an effective mass, bias/gamma softness, and an
// accumulated-impulse clamp. Contacts keep their specialized fused normal +
// friction form, which is mathematically the same row model but preserves the
// exact arithmetic (and therefore the warm-start behavior) of P3b.
//
// Most rows touch one or two bodies. A Gear joint is the exception: it couples
// the coordinates of two referenced joints, so one row can weight up to four
// bodies. Slots C and D stay -1 for every other row; ConstraintRow.New() is the
// only safe constructor because a plain default leaves indexC/indexD == 0.
public struct ConstraintRow
{
	public int indexA;                  // Body slot, -1 for a world anchor
	public int indexB;
	public int indexC;                  // Third/fourth body of a multi-body row
	public int indexD;
	public Vector2D linearA;            // Jacobian linear part for body A
	public Vector2D linearB;
	public Vector2D linearC;
	public Vector2D linearD;
	public float angularA;              // Jacobian angular part for body A
	public float angularB;
	public float angularC;
	public float angularD;
	public float effectiveMass;
	public float bias;                  // Velocity bias (spring / softness)
	public float gamma;                 // Soft-constraint gamma (0 for rigid rows)
	public float lowerImpulse;          // Accumulated-impulse clamp
	public float upperImpulse;
	public float accumulatedImpulse;    // Warm-started total impulse

	public static ConstraintRow New()
	{
		ConstraintRow row = .();
		row.indexA = -1;
		row.indexB = -1;
		row.indexC = -1;
		row.indexD = -1;
		return row;
	}
}

// Warm-started sequential impulse solver. The world builds constraints once per
// tick (effective masses + cached impulses), runs the velocity iterations, then
// integrates positions and runs the NGS position iterations. Every buffer is
// owned by the solver and reused, so a steady-state Step() does not allocate.
public class ImpulseSolver
{
	const float Epsilon = 0.00001f;

	// NGS position recovery: each iteration removes a fraction of the remaining
	// penetration beyond LinearSlop, capped so a deep overlap cannot shoot bodies
	// apart in a single pass.
	const float PositionRecovery = 0.2f;

	// Tunables, set by Configure before each tick.
	private float maxCorrection = 0.2f;
	private float restitutionThreshold = 0.25f;
	private float stepTime;
	private bool speculative;
	// Soft contact coefficients (Box2D soft step); soft == false means rigid.
	public bool soft { get; private set; }
	private float biasRate;
	private float massScale;
	private float impulseScale;
	// Set during the relaxation passes that follow a soft solve.
	public bool relaxing;

	// Warm-start point matching tolerance (squared meters). Feature ids identify
	// the same contact across ticks; this is only the fallback when they change.
	const float WarmStartMatchDistanceSq = 0.01f;

	private List<ContactConstraint> constraints = new .() ~ delete _;

	// Constraint ranges produced by each manifold that added at least one
	// constraint. Blocks are the unit of per-color parallel dispatch.
	private List<ConstraintBlock> blocks = new .() ~ delete _;

	// Non-owning reference to the joint row storage. Set once by PhysicsWorld;
	// joint blocks in "blocks" index this solver's ConstraintRow array.
	public JointSolver jointSolver;

	// Diagnostics: constraints built this tick, and how many of them found their
	// cached impulse from the previous tick.
	public int ConstraintCount => constraints.Count;
	public int BlockCount => blocks.Count;
	public int warmStartedCount = 0;

	public void Configure(SolverSettings settings, float deltaTime)
	{
		maxCorrection = settings.maxCorrection;
		restitutionThreshold = settings.restitutionThreshold;
		stepTime = deltaTime;
		speculative = settings.speculativeDistance > 0.0f;
		relaxing = false;
		soft = settings.contactHertz > 0.0f && deltaTime > 0.0f;
		if (soft)
		{
			float omega = PhysicsMath.TwoPi * Math.Min(settings.contactHertz, 0.25f / deltaTime);
			float a1 = 2.0f * settings.contactDampingRatio + deltaTime * omega;
			float a2 = deltaTime * omega * a1;
			impulseScale = 1.0f / (1.0f + a2);
			massScale = a2 * impulseScale;
			biasRate = omega / a1;
		}
	}

	// Before every substep after the first: constraints keep their anchors and
	// impulses, gaps shrink and joint rows were reassembled.
	public void PrepareSubstep(BodyStorage storage)
	{
		for (int i = 0; i < constraints.Count; i++)
		{
			var constraint = ref constraints[i];
			constraint.rollingImpulse = 0.0f;
			if (constraint.separation < 0.0f && constraint.restitutionBias <= 0.0f)
				constraint.restitutionBias = Math.Min(0.0f, CurrentSeparation(storage, constraint) - PhysicsSettings.LinearSlop * 0.5f) / stepTime;
		}

		for (int i = 0; i < blocks.Count; i++)
		{
			var block = ref blocks[i];
			if (block.kind != .Joint)
				continue;
			block.start = jointSolver.GetRowStart(block.joint);
			block.count = jointSolver.GetRowCount(block.joint);
		}
	}

	// Overlap depth (negative: gap) at the current transforms.
	private static float CurrentSeparation(BodyStorage storage, ContactConstraint constraint)
	{
		Vector2D anchorA = constraint.anchorA.Rotate(storage.rotations[constraint.indexA] - constraint.startRotationA);
		Vector2D anchorB = constraint.anchorB.Rotate(storage.rotations[constraint.indexB] - constraint.startRotationB);
		Vector2D displacement = (storage.positions[constraint.indexA] - constraint.startPositionA) - (storage.positions[constraint.indexB] - constraint.startPositionB)
			+ (anchorA - constraint.anchorA) - (anchorB - constraint.anchorB);
		return constraint.separation - Vector2D.Dot(displacement, constraint.normal);
	}

	public void Begin()
	{
		constraints.Clear();
		blocks.Clear();
		warmStartedCount = 0;
	}

	// Precomputes the effective masses for every point of the manifold and copies
	// the impulses cached by the previous tick. Sensors, static-only pairs and
	// invalid body handles add no constraints.
	public void AddManifold(BodyStorage storage, ContactManifold manifold, int manifoldIndex, Dictionary<uint64, ContactManifold> manifoldCache)
	{
		if (manifold.isSensor || manifold.pointCount <= 0)
			return;

		int indexA;
		int indexB;
		if (!storage.TryGetIndex(manifold.bodyA, out indexA))
			return;
		if (!storage.TryGetIndex(manifold.bodyB, out indexB))
			return;

		float invMassA = storage.SolverInvMass(indexA);
		float invMassB = storage.SolverInvMass(indexB);
		float invInertiaA = storage.SolverInvInertia(indexA);
		float invInertiaB = storage.SolverInvInertia(indexB);
		if (invMassA + invMassB + invInertiaA + invInertiaB <= Epsilon)
			return;

		Vector2D positionA = storage.positions[indexA];
		Vector2D positionB = storage.positions[indexB];
		float rotationA = storage.rotations[indexA];
		float rotationB = storage.rotations[indexB];

		Vector2D normal = manifold.normal;
		Vector2D tangent = normal.Perp;

		// Rolling resistance follows the dynamic body's angular drag, so setting
		// that drag to zero leaves the body free to spin. It applies where a round
		// body rolls on another shape; flat dynamic-dynamic contacts (the faces of
		// a box stack) are left alone so the stack stays stable.
		float dragA = storage.angularDampings[indexA];
		float dragB = storage.angularDampings[indexB];
		float rollingDrag;
		bool rollingSurface = manifold.typeA == .Circle || manifold.typeA == .Capsule
			|| manifold.typeB == .Circle || manifold.typeB == .Capsule;
		if (!rollingSurface || (invInertiaA == 0.0f && invInertiaB == 0.0f))
			rollingDrag = 0.0f;
		else if (invInertiaA == 0.0f)
			rollingDrag = dragB;
		else if (invInertiaB == 0.0f)
			rollingDrag = dragA;
		else
			rollingDrag = Math.Min(dragA, dragB);

		ContactManifold cached;
		bool hasCached = manifoldCache.TryGetValue(ContactManifold.ComputeCacheKey(manifold.pairKey, manifold.subKey), out cached);

		int blockStart = constraints.Count;
		for (int pointIndex = 0; pointIndex < manifold.pointCount; pointIndex++)
		{
			ContactPoint point = manifold.points[pointIndex];

			ContactConstraint constraint = .();
			constraint.indexA = indexA;
			constraint.indexB = indexB;
			constraint.manifoldIndex = manifoldIndex;
			constraint.pointIndex = pointIndex;
			constraint.normal = normal;
			constraint.tangent = tangent;
			constraint.anchorA = point.position - positionA;
			constraint.anchorB = point.position - positionB;
			constraint.startPositionA = positionA;
			constraint.startPositionB = positionB;
			constraint.startRotationA = rotationA;
			constraint.startRotationB = rotationB;
			constraint.separation = speculative ? point.penetration : Math.Max(0.0f, point.penetration);
			constraint.friction = manifold.friction;
			constraint.tangentSpeed = manifold.tangentSpeed;
			constraint.rollingDrag = rollingDrag;
			constraint.rollingImpulse = 0.0f;

			// The rolling lever is the contact arm around the body that actually
			// spins; a static partner's arm reaches from its far-off origin and must
			// not inflate the torque.
			if (invInertiaA == 0.0f && invInertiaB == 0.0f)
				constraint.rollingRadius = 0.0f;
			else if (invInertiaA == 0.0f)
				constraint.rollingRadius = constraint.anchorB.Length;
			else if (invInertiaB == 0.0f)
				constraint.rollingRadius = constraint.anchorA.Length;
			else
				constraint.rollingRadius = Math.Min(constraint.anchorA.Length, constraint.anchorB.Length);

			float rnA = Vector2D.Cross(constraint.anchorA, normal);
			float rnB = Vector2D.Cross(constraint.anchorB, normal);
			float normalK = invMassA + invMassB + invInertiaA * rnA * rnA + invInertiaB * rnB * rnB;
			if (normalK <= Epsilon)
				continue;
			constraint.normalMass = 1.0f / normalK;

			float rtA = Vector2D.Cross(constraint.anchorA, tangent);
			float rtB = Vector2D.Cross(constraint.anchorB, tangent);
			float tangentK = invMassA + invMassB + invInertiaA * rtA * rtA + invInertiaB * rtB * rtB;
			constraint.tangentMass = tangentK > Epsilon ? 1.0f / tangentK : 0.0f;

			// Restitution target: bounce a body that approached faster than the
			// resting threshold, and keep resting contacts dead still.
			Vector2D relativeVelocity = RelativeVelocity(storage, indexA, indexB, constraint.anchorA, constraint.anchorB);
			float approachSpeed = Vector2D.Dot(relativeVelocity, normal);
			constraint.restitutionBias = approachSpeed < -restitutionThreshold ? -manifold.restitution * approachSpeed : 0.0f;
			// A gap may close this step, plus half a slop so the next tick sees every
			// corner of a flat landing as touching; unless the bounce is already due.
			if (constraint.separation < 0.0f && !(constraint.restitutionBias > 0.0f && -approachSpeed * stepTime > -constraint.separation))
				constraint.restitutionBias = (constraint.separation - PhysicsSettings.LinearSlop * 0.5f) / stepTime;

			if (hasCached)
			{
				int cachedPoint = FindCachedPoint(cached, point);
				if (cachedPoint >= 0)
				{
					constraint.normalImpulse = cached.points[cachedPoint].normalImpulse;
					constraint.tangentImpulse = cached.points[cachedPoint].tangentImpulse;
					warmStartedCount++;
				}
			}

			constraints.Add(constraint);
		}

		if (constraints.Count > blockStart)
		{
			ConstraintBlock block = .();
			block.start = blockStart;
			block.count = constraints.Count - blockStart;
			block.kind = .Contact;
			blocks.Add(block);
		}
	}

	// Appends one joint block covering [rowStart, rowStart + rowCount) in the
	// JointSolver's rows. Joint rows are assembled before the color-major block
	// build, so this only records the range in solve order.
	// keepEmpty: substeps may give a joint rows later in the tick.
	public void AddJointBlock(int rowStart, int rowCount, int joint = -1, bool keepEmpty = false)
	{
		if (rowCount <= 0 && !keepEmpty)
			return;

		ConstraintBlock block = .();
		block.start = rowStart;
		block.count = rowCount;
		block.kind = .Joint;
		block.joint = joint;
		blocks.Add(block);
	}

	// Matches a fresh contact point against the manifold cached last tick. Feature
	// ids are stable across ticks; the nearest-position fallback covers features
	// that flip when the reference face changes.
	private static int FindCachedPoint(ContactManifold cached, ContactPoint point)
	{
		for (int i = 0; i < cached.pointCount; i++)
		{
			if (cached.points[i].featureId == point.featureId)
				return i;
		}

		int bestIndex = -1;
		float bestDistanceSq = WarmStartMatchDistanceSq;
		for (int i = 0; i < cached.pointCount; i++)
		{
			float distanceSq = (cached.points[i].position - point.position).LengthSquared;
			if (distanceSq < bestDistanceSq)
			{
				bestDistanceSq = distanceSq;
				bestIndex = i;
			}
		}
		return bestIndex;
	}

	// Applies the cached impulses before the first velocity iteration. Warmer
	// starting is what keeps a tall stack from sagging under its own weight.
	public void WarmStart(BodyStorage storage)
	{
		for (int i = 0; i < constraints.Count; i++)
		{
			ContactConstraint constraint = constraints[i];
			Vector2D impulse = constraint.normal * constraint.normalImpulse
				+ constraint.tangent * constraint.tangentImpulse;
			ApplyImpulse(storage, constraint, impulse);
		}

		if (jointSolver != null)
			jointSolver.WarmStart(storage);
	}

	public void SolveVelocities(BodyStorage storage)
	{
		for (int iteration = 0; iteration < PhysicsSettings.VelocityIterations; iteration++)
		{
			for (int i = 0; i < constraints.Count; i++)
				SolveVelocity(storage, ref constraints[i]);
		}
	}

	// Solves all constraints of one manifold block in point order. The world
	// dispatches a color batch of blocks across workers; because a color never
	// contains two manifolds that share a mutable body, blocks in one batch touch
	// disjoint body state, and the two points of a block stay on one thread.
	public void SolveVelocityBlockAt(BodyStorage storage, int blockIndex)
	{
		ConstraintBlock block = blocks[blockIndex];
		if (block.kind == .Joint)
		{
			// Relaxation is for contacts only.
			if (jointSolver != null && !relaxing)
				jointSolver.SolveVelocityRows(storage, block.start, block.count);
			return;
		}

		int end = block.start + block.count;
		for (int i = block.start; i < end; i++)
			SolveVelocity(storage, ref constraints[i]);
	}

	// Integrates the post-solve velocities into the transforms. Sleeping and
	// static bodies are frozen; wake-on-touch already cleared the sleep flag of a
	// body that gained a contact this tick.
	public void IntegratePositions(BodyStorage storage, float deltaTime)
	{
		int count = storage.generations.Count;
		for (int i = 0; i < count; i++)
		{
			if (!storage.active[i])
				continue;
			if (storage.flags[i].HasFlag(.IsStatic) || storage.flags[i].HasFlag(.IsSleeping) || storage.flags[i].HasFlag(.OutOfWorld))
				continue;

			Vector2D position = storage.positions[i];
			position += storage.velocities[i] * deltaTime;
			storage.positions[i] = position;

			if (!storage.flags[i].HasFlag(.FreezeRotation))
			{
				float rotation = storage.rotations[i];
				rotation += storage.angularVelocities[i] * deltaTime;
				storage.rotations[i] = rotation;
			}
		}
	}

	// Non-linear Gauss-Seidel position solve. Each iteration removes a fraction of
	// the penetration that exceeds the linear slop, recomputed from the current
	// transforms so contacts in a stack converge together.
	public void SolvePositions(BodyStorage storage)
	{
		for (int iteration = 0; iteration < PhysicsSettings.PositionIterations; iteration++)
		{
			for (int i = 0; i < constraints.Count; i++)
				SolvePosition(storage, ref constraints[i]);
		}
	}

	// Position counterpart of SolveVelocityBlockAt(): one NGS pass over one
	// manifold block, safe to run concurrently with the other blocks of the batch.
	public void SolvePositionBlockAt(BodyStorage storage, int blockIndex)
	{
		ConstraintBlock block = blocks[blockIndex];
		if (block.kind == .Joint)
		{
			if (jointSolver != null)
				jointSolver.SolvePositionRows(storage, block.start, block.count);
			return;
		}

		// Soft contacts resolve overlap through their velocity bias.
		if (soft)
			return;

		int end = block.start + block.count;
		for (int i = block.start; i < end; i++)
			SolvePosition(storage, ref constraints[i]);
	}

	private void SolvePosition(BodyStorage storage, ref ContactConstraint constraint)
	{
		int indexA = constraint.indexA;
		int indexB = constraint.indexB;

		float invMassA = storage.SolverInvMass(indexA);
		float invMassB = storage.SolverInvMass(indexB);
		float invInertiaA = storage.SolverInvInertia(indexA);
		float invInertiaB = storage.SolverInvInertia(indexB);

		Vector2D positionA = storage.positions[indexA];
		Vector2D positionB = storage.positions[indexB];
		float rotationA = storage.rotations[indexA];
		float rotationB = storage.rotations[indexB];

		Vector2D anchorA = constraint.anchorA.Rotate(rotationA - constraint.startRotationA);
		Vector2D anchorB = constraint.anchorB.Rotate(rotationB - constraint.startRotationB);

		Vector2D displacement = (positionA - constraint.startPositionA) - (positionB - constraint.startPositionB)
			+ (anchorA - constraint.anchorA) - (anchorB - constraint.anchorB);

		float penetration = constraint.separation - Vector2D.Dot(displacement, constraint.normal) - PhysicsSettings.LinearSlop;
		if (penetration <= 0.0f)
			return;

		float rnA = Vector2D.Cross(anchorA, constraint.normal);
		float rnB = Vector2D.Cross(anchorB, constraint.normal);
		float normalK = invMassA + invMassB + invInertiaA * rnA * rnA + invInertiaB * rnB * rnB;
		if (normalK <= Epsilon)
			return;

		float correction = Math.Min(PositionRecovery * penetration, maxCorrection) / normalK;

		// Static bodies carry invMass == invInertia == 0 and therefore receive no
		// correction; skipping the store also keeps a static body shared by several
		// manifolds of one color batch read-only during the parallel solve.
		if (invMassA != 0.0f)
			storage.positions[indexA] = positionA + constraint.normal * (correction * invMassA);
		if (invInertiaA != 0.0f)
			storage.rotations[indexA] = rotationA + rnA * correction * invInertiaA;
		if (invMassB != 0.0f)
			storage.positions[indexB] = positionB - constraint.normal * (correction * invMassB);
		if (invInertiaB != 0.0f)
			storage.rotations[indexB] = rotationB - rnB * correction * invInertiaB;
	}

	private void SolveVelocity(BodyStorage storage, ref ContactConstraint constraint)
	{
		int indexA = constraint.indexA;
		int indexB = constraint.indexB;

		// Normal impulse, clamped over the total accumulated impulse so a contact
		// can never pull the bodies together.
		Vector2D relativeVelocity = RelativeVelocity(storage, indexA, indexB, constraint.anchorA, constraint.anchorB);
		float normalVelocity = Vector2D.Dot(relativeVelocity, constraint.normal);
		float normalDelta = constraint.normalMass * (constraint.restitutionBias - normalVelocity);
		float oldNormalImpulse = constraint.normalImpulse;
		if (soft && !relaxing && constraint.separation >= 0.0f && constraint.restitutionBias <= 0.0f)
		{
			float overlap = Math.Max(0.0f, CurrentSeparation(storage, constraint) - PhysicsSettings.LinearSlop);
			float push = Math.Min(biasRate * overlap, maxCorrection / stepTime);
			normalDelta = constraint.normalMass * massScale * (push - normalVelocity) - impulseScale * oldNormalImpulse;
		}
		float newNormalImpulse = Math.Max(oldNormalImpulse + normalDelta, 0.0f);
		constraint.normalImpulse = newNormalImpulse;
		ApplyImpulse(storage, constraint, constraint.normal * (newNormalImpulse - oldNormalImpulse));

		// Coulomb friction, clamped by mu times the total accumulated normal
		// impulse solved above.
		relativeVelocity = RelativeVelocity(storage, indexA, indexB, constraint.anchorA, constraint.anchorB);
		float tangentVelocity = Vector2D.Dot(relativeVelocity, constraint.tangent) + constraint.tangentSpeed;
		float tangentDelta = -constraint.tangentMass * tangentVelocity;
		float maxFriction = constraint.friction * newNormalImpulse;
		float oldTangentImpulse = constraint.tangentImpulse;
		float newTangentImpulse = Math.Clamp(oldTangentImpulse + tangentDelta, -maxFriction, maxFriction);
		constraint.tangentImpulse = newTangentImpulse;
		ApplyImpulse(storage, constraint, constraint.tangent * (newTangentImpulse - oldTangentImpulse));

		// Rolling resistance: a contact dissipates spin with a pure torque couple
		// bounded by the normal impulse, so a hard impact kills spin quickly while
		// a light resting contact only drags gently. The bound scales with the
		// body's angular drag, so drag 0 keeps the body free-spinning.
		if (constraint.rollingDrag > 0.0f && constraint.rollingRadius > 0.0f)
		{
			float invInertiaA = storage.SolverInvInertia(indexA);
			float invInertiaB = storage.SolverInvInertia(indexB);
			float rollingInverseK = invInertiaA + invInertiaB;
			if (rollingInverseK > Epsilon)
			{
				float relativeSpin = storage.angularVelocities[indexA] - storage.angularVelocities[indexB];
				float maxRolling = PhysicsSettings.RollingResistanceScale * constraint.rollingDrag
					* newNormalImpulse * constraint.rollingRadius;
				float targetRolling = constraint.rollingImpulse - relativeSpin / rollingInverseK;
				float newRollingImpulse = Math.Clamp(targetRolling, -maxRolling, maxRolling);
				float rollingDelta = newRollingImpulse - constraint.rollingImpulse;
				constraint.rollingImpulse = newRollingImpulse;
				if (invInertiaA != 0.0f)
					storage.angularVelocities[indexA] += rollingDelta * invInertiaA;
				if (invInertiaB != 0.0f)
					storage.angularVelocities[indexB] -= rollingDelta * invInertiaB;
			}
		}
	}

	private static Vector2D RelativeVelocity(BodyStorage storage, int indexA, int indexB, Vector2D anchorA, Vector2D anchorB)
	{
		Vector2D velocityA = storage.velocities[indexA];
		Vector2D velocityB = storage.velocities[indexB];
		float angularA = storage.angularVelocities[indexA];
		float angularB = storage.angularVelocities[indexB];
		return (velocityA + Vector2D.Cross(angularA, anchorA)) - (velocityB + Vector2D.Cross(angularB, anchorB));
	}

	private static void ApplyImpulse(BodyStorage storage, ContactConstraint constraint, Vector2D impulse)
	{
		int indexA = constraint.indexA;
		int indexB = constraint.indexB;

		// A static body has zero inverse mass and inertia, so the impulse would be
		// a no-op store. Skipping it keeps statics read-only when several contact
		// manifolds of the same color batch share a floor or wall.
		float invMassA = storage.SolverInvMass(indexA);
		float invInertiaA = storage.SolverInvInertia(indexA);
		if (invMassA != 0.0f)
			storage.velocities[indexA] += impulse * invMassA;
		if (invInertiaA != 0.0f)
			storage.angularVelocities[indexA] += Vector2D.Cross(constraint.anchorA, impulse) * invInertiaA;

		float invMassB = storage.SolverInvMass(indexB);
		float invInertiaB = storage.SolverInvInertia(indexB);
		if (invMassB != 0.0f)
			storage.velocities[indexB] -= impulse * invMassB;
		if (invInertiaB != 0.0f)
			storage.angularVelocities[indexB] -= Vector2D.Cross(constraint.anchorB, impulse) * invInertiaB;
	}

	// Copies the accumulated impulses back into the manifolds so the world can
	// publish them to next tick's cache.
	public void PublishImpulses(List<ContactManifold> manifolds)
	{
		for (int i = 0; i < constraints.Count; i++)
		{
			ContactConstraint constraint = constraints[i];
			if (constraint.manifoldIndex < 0 || constraint.manifoldIndex >= manifolds.Count)
				continue;

			var manifold = ref manifolds[constraint.manifoldIndex];
			if (constraint.pointIndex < 0 || constraint.pointIndex >= manifold.pointCount)
				continue;

			manifold.points[constraint.pointIndex].normalImpulse = constraint.normalImpulse;
			manifold.points[constraint.pointIndex].tangentImpulse = constraint.tangentImpulse;
		}
	}

	public int GetBufferCapacity()
	{
		return constraints.Capacity + blocks.Capacity;
	}

	public static void ResolveWorldBounds(BodyStorage storage, BodyId bodyId, AABB bounds,
		int iterations = PhysicsSettings.VelocityIterations, float restitutionThreshold = 0.25f)
	{
		int index;
		if (!storage.TryGetIndex(bodyId, out index))
			return;

		if (storage.flags[index].HasFlag(.IsStatic) || storage.motions[index] == .Kinematic)
			return;

		if (storage.colliderTypes[index] == .None)
			return;

		// First pull the whole AABB inside so nothing can escape the bounds.
		AABB aabb = storage.ComputeAABB(index);
		Vector2D position = storage.positions[index];
		if (aabb.min.x < bounds.min.x)
			position.x += bounds.min.x - aabb.min.x;
		else if (aabb.max.x > bounds.max.x)
			position.x -= aabb.max.x - bounds.max.x;
		if (aabb.min.y < bounds.min.y)
			position.y += bounds.min.y - aabb.min.y;
		else if (aabb.max.y > bounds.max.y)
			position.y -= aabb.max.y - bounds.max.y;
		storage.positions[index] = position;
		aabb = storage.ComputeAABB(index);

		// Then resolve real contacts at the shape's support points on every touched
		// edge. They are solved together with accumulated impulses (rather than one
		// impulse per point) so a flat face shares the load across two contacts and
		// rests, while a tilted body reports only its lowest corner and is torqued
		// flat over the following ticks.
		Vector2D[2] support = .();
		Span<Vector2D> supportSpan = .(&support[0], 2);
		BoundaryContact[8] contacts = .();
		Span<BoundaryContact> contactSpan = .(&contacts[0], 8);
		int contactCount = 0;
		float touchSlop = PhysicsSettings.LinearSlop;

		if (aabb.min.x <= bounds.min.x + touchSlop)
			contactCount = CollectBoundaryContacts(storage, index, .(-1.0f, 0.0f), .(1.0f, 0.0f), 0, bounds.min.x, supportSpan, contactSpan, contactCount, restitutionThreshold);
		if (aabb.max.x >= bounds.max.x - touchSlop)
			contactCount = CollectBoundaryContacts(storage, index, .(1.0f, 0.0f), .(-1.0f, 0.0f), 0, bounds.max.x, supportSpan, contactSpan, contactCount, restitutionThreshold);
		if (aabb.min.y <= bounds.min.y + touchSlop)
			contactCount = CollectBoundaryContacts(storage, index, .(0.0f, -1.0f), .(0.0f, 1.0f), 1, bounds.min.y, supportSpan, contactSpan, contactCount, restitutionThreshold);
		if (aabb.max.y >= bounds.max.y - touchSlop)
			contactCount = CollectBoundaryContacts(storage, index, .(0.0f, 1.0f), .(0.0f, -1.0f), 1, bounds.max.y, supportSpan, contactSpan, contactCount, restitutionThreshold);

		if (contactCount > 0)
			SolveBoundaryContacts(storage, index, contactSpan, contactCount, iterations);
	}

	// One world-bound contact: a support point projected onto the edge the body
	// crossed, plus the accumulated impulses the multi-point solve settles.
	private struct BoundaryContact
	{
		public Vector2D point;
		public Vector2D normal;
		public float normalMass;
		public float tangentMass;
		public float normalImpulse;
		public float tangentImpulse;
		public float restitutionBias;
	}

	private static int CollectBoundaryContacts(BodyStorage storage, int index, Vector2D outward, Vector2D inward, int axis, float boundary, Span<Vector2D> support, Span<BoundaryContact> contacts, int count, float restitutionThreshold)
	{
		int written = count;
		int supportCount = CollisionDetector.CollectSupportPoints(storage, index, outward, support);
		Vector2D position = storage.positions[index];
		Vector2D velocity = storage.velocities[index];
		float angularVelocity = storage.angularVelocities[index];
		float invMass = storage.invMasses[index];
		float invInertia = storage.invInertias[index];
		float restitution = storage.GetRestitution(index);
		Vector2D tangentDirection = inward.Perp;

		for (int i = 0; i < supportCount && written < contacts.Length; i++)
		{
			Vector2D point = support[i];
			float outside = axis == 0
				? (outward.x < 0.0f ? boundary - point.x : point.x - boundary)
				: (outward.y < 0.0f ? boundary - point.y : point.y - boundary);
			if (outside < -PhysicsSettings.LinearSlop)
				continue;

			Vector2D contactPoint = axis == 0 ? .(boundary, point.y) : .(point.x, boundary);
			Vector2D r = contactPoint - position;
			float rCrossN = Vector2D.Cross(r, inward);
			float normalK = invMass + rCrossN * rCrossN * invInertia;
			if (normalK <= Epsilon)
				continue;
			float rCrossT = Vector2D.Cross(r, tangentDirection);
			float tangentK = invMass + rCrossT * rCrossT * invInertia;

			Vector2D contactVelocity = velocity + Vector2D.Cross(angularVelocity, r);
			float approachSpeed = Vector2D.Dot(contactVelocity, inward);

			BoundaryContact contact = .();
			contact.point = contactPoint;
			contact.normal = inward;
			contact.normalMass = 1.0f / normalK;
			contact.tangentMass = tangentK > Epsilon ? 1.0f / tangentK : 0.0f;
			contact.restitutionBias = approachSpeed < -restitutionThreshold ? -restitution * approachSpeed : 0.0f;
			contacts[written++] = contact;
		}
		return written;
	}

	private static void SolveBoundaryContacts(BodyStorage storage, int index, Span<BoundaryContact> contacts, int count, int iterations)
	{
		Vector2D position = storage.positions[index];
		Vector2D velocity = storage.velocities[index];
		float angularVelocity = storage.angularVelocities[index];
		float invMass = storage.invMasses[index];
		float invInertia = storage.invInertias[index];
		float friction = storage.GetFriction(index);

		for (int iteration = 0; iteration < iterations; iteration++)
		{
			for (int i = 0; i < count; i++)
			{
				var contact = ref contacts[i];
				Vector2D r = contact.point - position;
				Vector2D contactVelocity = velocity + Vector2D.Cross(angularVelocity, r);

				float normalVelocity = Vector2D.Dot(contactVelocity, contact.normal);
				float normalDelta = contact.normalMass * (contact.restitutionBias - normalVelocity);
				float oldNormal = contact.normalImpulse;
				float newNormal = Math.Max(oldNormal + normalDelta, 0.0f);
				contact.normalImpulse = newNormal;
				Vector2D normalImpulse = contact.normal * (newNormal - oldNormal);
				velocity += normalImpulse * invMass;
				angularVelocity += Vector2D.Cross(r, normalImpulse) * invInertia;

				contactVelocity = velocity + Vector2D.Cross(angularVelocity, r);
				Vector2D tangent = contact.normal.Perp;
				float tangentVelocity = Vector2D.Dot(contactVelocity, tangent);
				float tangentDelta = -contact.tangentMass * tangentVelocity;
				float maxFriction = friction * newNormal;
				float oldTangent = contact.tangentImpulse;
				float newTangent = Math.Clamp(oldTangent + tangentDelta, -maxFriction, maxFriction);
				contact.tangentImpulse = newTangent;
				Vector2D tangentImpulse = tangent * (newTangent - oldTangent);
				velocity += tangentImpulse * invMass;
				angularVelocity += Vector2D.Cross(r, tangentImpulse) * invInertia;
			}
		}

		// Contact spin damping: a body pressed against a bound loses spin in
		// proportion to its accumulated normal impulse, like rolling resistance, so
		// a box or capsule sliding along a screen edge comes to rest instead of
		// spinning forever.
		float angularDamping = storage.angularDampings[index];
		for (int i = 0; i < count; i++)
		{
			BoundaryContact contact = contacts[i];
			if (contact.normalImpulse <= 0.0f || invInertia <= 0.0f)
				continue;
			Vector2D r = contact.point - position;
			float maxRolling = PhysicsSettings.RollingResistanceScale * angularDamping * contact.normalImpulse * r.Length;
			if (maxRolling <= 0.0f)
				continue;
			float spinDelta = Math.Clamp(-angularVelocity / invInertia, -maxRolling, maxRolling);
			angularVelocity += spinDelta * invInertia;
		}

		storage.velocities[index] = velocity;
		storage.angularVelocities[index] = angularVelocity;
	}
}


// ---------------------------------------------------------------------------
// src/Collision/PhysicsEvents.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Collision;

// One solid contact resolved during the tick. Sensors are reported through
// SensorEvent instead, so consumers can apply gameplay effects without ever
// touching the solver. The manifold normal points from bodyB toward bodyA.
public struct ContactEvent
{
	public uint64 pairKey;
	public uint64 subKey;
	public BodyId bodyA;
	public BodyId bodyB;
	public Vector2D normal;
	public Vector2D point;
	public float penetration;
	public int pointCount;
	public uint32 color;
}

// One sensor overlap observed during the tick. A sensor pair is narrowphased
// like any other pair but never receives a velocity or position impulse, so the
// event buffer is the only observable result of the overlap.
public struct SensorEvent
{
	public uint64 pairKey;
	public uint64 subKey;
	public BodyId sensorBody;
	public BodyId otherBody;
	public Vector2D normal;
	public Vector2D point;
	public uint32 color;
}

// One contact point of the last step. bodyA's token is the lower one; normal
// points from bodyB toward bodyA; relativeVelocity is A minus B at the point,
// after the solve. Impulses (N*s) act on bodyA along normal and normal.Perp and
// are zero for sensors. Colliders are stable per-body indices.
public struct Contact2D
{
	public uint32 bodyA;
	public uint32 bodyB;
	public int32 colliderA;
	public int32 colliderB;
	public Vector2D point;
	public Vector2D normal;
	public float normalImpulse;
	public float tangentImpulse;
	public Vector2D relativeVelocity;
	public bool isSensor;
}

// Normal contact force (N) one collider pair exerted during the step, on bodyA.
public struct ContactForceEvent
{
	public uint32 bodyA;
	public uint32 bodyB;
	public int32 colliderA;
	public int32 colliderB;
	public Vector2D totalForce;
	public float totalForceMagnitude; // Sum of the per-point magnitudes
	public float maxForceMagnitude;
	public Vector2D maxForceDirection;
}

// A collider pair that began or ceased touching. bodyA's token is the lower one;
// tokens stay valid identifiers after the body is destroyed. removed marks a stop
// caused by a body or collider no longer existing.
public struct PairEvent
{
	public uint32 bodyA;
	public uint32 bodyB;
	public int32 colliderA;
	public int32 colliderB;
	public bool started;
	public bool removed;
	public bool isSensor;
}

// A touching collider pair carried between ticks, side A on the lower body slot.
// Ordered by identity; tokens follow from it and are not hashed.
[System.Reflect(.NonStaticFields)]
public struct PairState
{
	public uint32 slotA;
	public uint32 generationA;
	public int32 colliderA;
	public uint32 tokenA;
	public uint32 slotB;
	public uint32 generationB;
	public int32 colliderB;
	public uint32 tokenB;
	public bool isSensor;

	public static bool operator<(PairState a, PairState b)
	{
		if (a.slotA != b.slotA)
			return a.slotA < b.slotA;
		if (a.slotB != b.slotB)
			return a.slotB < b.slotB;
		if (a.generationA != b.generationA)
			return a.generationA < b.generationA;
		if (a.generationB != b.generationB)
			return a.generationB < b.generationB;
		if (a.colliderA != b.colliderA)
			return a.colliderA < b.colliderA;
		return a.colliderB < b.colliderB;
	}
}

// Reusable per-tick event lists owned by PhysicsWorld. Clear() keeps the
// capacity of both lists, so a steady-state Step() fills them without allocating.
public class PhysicsEventBuffer
{
	public List<ContactEvent> contactEvents = new .() ~ delete _;
	public List<SensorEvent> sensorEvents = new .() ~ delete _;
	public List<Contact2D> contacts = new .() ~ delete _;
	public List<ContactForceEvent> forceEvents = new .() ~ delete _;

	public List<PairEvent> pairEvents = new .() ~ delete _;

	public void Clear()
	{
		contactEvents.Clear();
		sensorEvents.Clear();
		contacts.Clear();
		forceEvents.Clear();
		pairEvents.Clear();
	}

	public void AddContact(ContactManifold manifold)
	{
		if (manifold.pointCount <= 0)
			return;

		int deepest = 0;
		for (int i = 1; i < manifold.pointCount; i++)
		{
			if (manifold.points[i].penetration > manifold.points[deepest].penetration)
				deepest = i;
		}

		ContactEvent contactEvent = .();
		contactEvent.pairKey = manifold.pairKey;
		contactEvent.subKey = manifold.subKey;
		contactEvent.bodyA = manifold.bodyA;
		contactEvent.bodyB = manifold.bodyB;
		contactEvent.normal = manifold.normal;
		contactEvent.point = manifold.points[deepest].position;
		contactEvent.penetration = manifold.points[deepest].penetration;
		contactEvent.pointCount = manifold.pointCount;
		contactEvent.color = manifold.color;
		contactEvents.Add(contactEvent);
	}

	public void AddSensor(ContactManifold manifold, BodyId sensorBody, BodyId otherBody)
	{
		if (manifold.pointCount <= 0)
			return;

		int deepest = 0;
		for (int i = 1; i < manifold.pointCount; i++)
		{
			if (manifold.points[i].penetration > manifold.points[deepest].penetration)
				deepest = i;
		}

		SensorEvent sensorEvent = .();
		sensorEvent.pairKey = manifold.pairKey;
		sensorEvent.subKey = manifold.subKey;
		sensorEvent.sensorBody = sensorBody;
		sensorEvent.otherBody = otherBody;
		sensorEvent.normal = manifold.normal;
		sensorEvent.point = manifold.points[deepest].position;
		sensorEvent.color = manifold.color;
		sensorEvents.Add(sensorEvent);
	}

	// Sum of the reusable list capacities, used by the zero-allocation check.
	public int GetBufferCapacity()
	{
		return contactEvents.Capacity + sensorEvents.Capacity + contacts.Capacity + forceEvents.Capacity + pairEvents.Capacity;
	}
}


// ---------------------------------------------------------------------------
// src/DataTypes/Rotation2D.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

// Cached cosine/sine pair. Bodies compute this once per step so narrowphase and
// the solver can transform points without repeated deterministic trig calls.
public struct Rotation2D
{
	public Scalar cos;
	public Scalar sin;

	public static Rotation2D Identity => .(1.0f, 0.0f);

	public this(Scalar angleRadians)
	{
		cos = PhysicsMath.Cos(angleRadians);
		sin = PhysicsMath.Sin(angleRadians);
	}

	public this(Scalar cos, Scalar sin)
	{
		this.cos = cos;
		this.sin = sin;
	}

	public bool IsIdentity => cos == 1.0f && sin == 0.0f;

	public Rotation2D Inverse => .(cos, -sin);

	public Vector2D XAxis => .(cos, sin);
	public Vector2D YAxis => .(-sin, cos);

	// Returns the angle in [-pi, pi].
	public Scalar Angle => PhysicsMath.Atan2(sin, cos);

	public Vector2D Rotate(Vector2D value)
	{
		return .(cos * value.x - sin * value.y, sin * value.x + cos * value.y);
	}

	public Vector2D InvRotate(Vector2D value)
	{
		return .(cos * value.x + sin * value.y, -sin * value.x + cos * value.y);
	}
}


// ---------------------------------------------------------------------------
// src/DataTypes/Vector2D.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

public struct Vector2D
{
	public float x;
	public float y;

	public static Self Zero => .(0, 0);
	public static Self One => .(1, 1);

	public this(float x, float y)
	{
		this.x = x;
		this.y = y;
	}

	public float LengthSquared => x * x + y * y;
	public float Length => PhysicsMath.Sqrt(LengthSquared);

	public Self Normalized
	{
		get
		{
			float len = Length;
			if (len > 0.00001f)
				return .(x / len, y / len);
			return .Zero;
		}
	}

	// Counter-clockwise 90 degree rotation.
	public Self Perp => .(-y, x);

	public static float Dot(Self a, Self b) => a.x * b.x + a.y * b.y;

	// 2D cross product (z component of the 3D cross product).
	public static float Cross(Self a, Self b) => a.x * b.y - a.y * b.x;

	// Scalar x vector and vector x scalar forms: rotate a vector by +/-90 degrees and scale.
	public static Self Cross(Scalar scalar, Self value) => .(-scalar * value.y, scalar * value.x);
	public static Self Cross(Self value, Scalar scalar) => .(scalar * value.y, -scalar * value.x);

	public Self Rotate(Scalar radians)
	{
		Scalar cos = PhysicsMath.Cos(radians);
		Scalar sin = PhysicsMath.Sin(radians);
		return .(x * cos - y * sin, x * sin + y * cos);
	}

	public Self InvRotate(Scalar radians)
	{
		Scalar cos = PhysicsMath.Cos(radians);
		Scalar sin = PhysicsMath.Sin(radians);
		return .(x * cos + y * sin, -x * sin + y * cos);
	}

	public static Self Min(Self a, Self b) => .(Math.Min(a.x, b.x), Math.Min(a.y, b.y));
	public static Self Max(Self a, Self b) => .(Math.Max(a.x, b.x), Math.Max(a.y, b.y));
	public static Self Abs(Self value) => .(Math.Abs(value.x), Math.Abs(value.y));

	public Self Clamp(Self min, Self max) => .(Math.Clamp(x, min.x, max.x), Math.Clamp(y, min.y, max.y));

	public static Self Lerp(Self a, Self b, float t)
	{
		return .(Math.Lerp(a.x, b.x, t), Math.Lerp(a.y, b.y, t));
	}

	public static Self operator+(Self a, Self b) => .(a.x + b.x, a.y + b.y);
	public static Self operator-(Self a, Self b) => .(a.x - b.x, a.y - b.y);
	public static Self operator-(Self a) => .(-a.x, -a.y);
	public static Self operator*(Self a, float scalar) => .(a.x * scalar, a.y * scalar);
	public static Self operator*(float scalar, Self a) => .(a.x * scalar, a.y * scalar);
	public static Self operator/(Self a, float scalar) => .(a.x / scalar, a.y / scalar);

	public void operator+=(Self rhs) mut
	{
		x += rhs.x;
		y += rhs.y;
	}

	public void operator-=(Self rhs) mut
	{
		x -= rhs.x;
		y -= rhs.y;
	}

	public void operator*=(float scalar) mut
	{
		x *= scalar;
		y *= scalar;
	}
}


// ---------------------------------------------------------------------------
// src/Debug/DebugLines.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

public enum DebugLineMode : uint32
{
	None = 0,
	Shapes = 1,
	Axes = 2,
	Joints = 8,
	Solver = 16,    // Crosses at the points the solver used last step
	Contacts = 32,  // Contact normals of the last step
	AABBs = 64,
	Tree = 128,     // Nodes of the static then the dynamic query tree
	Islands = 256   // Awake island root to each other member
}

[CRepr]
public struct DebugLine2D
{
	public Vector2D a;
	public Vector2D b;
}

// Counts every line but only stores those that fit.
struct DebugLineWriter
{
	public Span<DebugLine2D> lines;
	public int count;

	public void Add(Vector2D a, Vector2D b) mut
	{
		if (count < lines.Length)
		{
			lines[count].a = a;
			lines[count].b = b;
		}
		count++;
	}

	public void Rect(AABB bounds) mut
	{
		Vector2D lowerRight = .(bounds.max.x, bounds.min.y);
		Vector2D upperLeft = .(bounds.min.x, bounds.max.y);
		Add(bounds.min, lowerRight);
		Add(lowerRight, bounds.max);
		Add(bounds.max, upperLeft);
		Add(upperLeft, bounds.min);
	}

	public void Arc(Vector2D center, float radius, float startAngle, float sweep, int segments) mut
	{
		Vector2D previous = center + Direction(startAngle) * radius;
		for (int i = 1; i <= segments; i++)
		{
			Vector2D next = center + Direction(startAngle + sweep * i / segments) * radius;
			Add(previous, next);
			previous = next;
		}
	}

	// A cross-bar of a limit stop, centred on point and perpendicular to axis.
	public void Tick(Vector2D point, Vector2D axis) mut
	{
		Vector2D half = Vector2D(-axis.y, axis.x) * 0.1f;
		Add(point - half, point + half);
	}

	public static Vector2D Direction(float angle) => .(PhysicsMath.Cos(angle), PhysicsMath.Sin(angle));
}

// Debug geometry in world space. Derived output only: nothing here is hashed or
// snapshotted, and no call allocates once the world's buffers have warmed up.
extension PhysicsWorld
{
	private const int DebugCircleSegments = 16;
	private const int DebugCapSegments = 8;
	private const int DebugCornerSegments = 4;
	private const float DebugAxisLength = 0.5f;
	private const float DebugNormalLength = 0.25f;
	private const float DebugCrossSize = 0.05f;

	// Writes the first output.Length lines and returns the total. Lines are grouped
	// by mode bit (ascending), then follow body slot, collider or joint slot order.
	// Contacts and Solver show the last Step() (stale after RestoreSnapshot until
	// the next one). Tree node order depends on the tree's insertion history.
	public int DebugLines(DebugLineMode mode, Span<DebugLine2D> output)
	{
		using (syncMonitor.Enter())
		{
			DebugLineWriter writer = .() { lines = output };
			int slotCount = storage.generations.Count;

			if (mode.HasFlag(.Shapes))
			{
				for (int i = 0; i < slotCount; i++)
				{
					if (!storage.active[i])
						continue;
					for (int s = shapes.GetFirstShapeIndex(i); s >= 0; s = shapes.GetNextShapeIndex(s))
						DebugShape(ref writer, s, storage.positions[i], storage.rotations[i]);
				}
			}

			if (mode.HasFlag(.Axes))
			{
				for (int i = 0; i < slotCount; i++)
				{
					if (!storage.active[i])
						continue;
					Vector2D position = storage.positions[i];
					Vector2D x = DebugLineWriter.Direction(storage.rotations[i]) * DebugAxisLength;
					writer.Add(position, position + x);
					writer.Add(position, position + .(-x.y, x.x));
				}
			}

			if (mode.HasFlag(.Joints))
			{
				for (int i = 0; i < joints.metas.Count; i++)
				{
					if (joints.metas[i].active)
						DebugJoint(ref writer, i);
				}
			}

			if (mode.HasFlag(.Solver))
			{
				for (let manifold in stepManifolds)
				{
					if (manifold.IsUntouched)
						continue;
					for (int p = 0; p < manifold.pointCount; p++)
					{
						Vector2D point = manifold.points[p].position;
						writer.Add(point - .(DebugCrossSize, 0), point + .(DebugCrossSize, 0));
						writer.Add(point - .(0, DebugCrossSize), point + .(0, DebugCrossSize));
					}
				}
			}

			if (mode.HasFlag(.Contacts))
			{
				for (let manifold in stepManifolds)
				{
					for (int p = 0; p < manifold.pointCount; p++)
					{
						Vector2D point = manifold.points[p].position;
						writer.Add(point, point + manifold.normal * DebugNormalLength);
					}
				}
			}

			if (mode.HasFlag(.AABBs))
			{
				for (int i = 0; i < slotCount; i++)
				{
					if (storage.active[i] && shapes.GetFirstShapeIndex(i) >= 0)
						writer.Rect(storage.ComputeAABB(i));
				}
			}

			if (mode.HasFlag(.Tree))
			{
				SyncQueryTree();
				DebugTree(ref writer, treeBroadphase.staticTree);
				DebugTree(ref writer, treeBroadphase.dynamicTree);
			}

			if (mode.HasFlag(.Islands) && slotCount > 0)
			{
				// The union-find is per-tick scratch, so rebuilding it changes no state.
				BuildSleepUnions(slotCount);
				for (int i = 0; i < slotCount; i++)
				{
					int root = FindSleepRoot(i);
					if (root != i)
						writer.Add(storage.positions[root], storage.positions[i]);
				}
			}

			return writer.count;
		}
	}

	private static void DebugTree(ref DebugLineWriter writer, AABBTree tree)
	{
		for (int node = 0; node < tree.NodeCapacity; node++)
		{
			AABB bounds;
			if (tree.TryGetNodeBounds(node, out bounds))
				writer.Rect(bounds);
		}
	}

	private void DebugShape(ref DebugLineWriter writer, int shapeIndex, Vector2D position, float angle)
	{
		Rotation2D rotation = .(angle);
		let meta = shapes.metas[shapeIndex];
		switch (meta.type)
		{
		case .Circle:
			CircleShape circle = shapes.circles[meta.poolIndex];
			writer.Arc(position + rotation.Rotate(circle.offset), circle.radius, angle, 2.0f * PhysicsMath.Pi, DebugCircleSegments);
		case .Box:
			BoxShape rect = shapes.boxes[meta.poolIndex];
			Vector2D center = position + rotation.Rotate(rect.offset);
			Vector2D x = rotation.XAxis * rect.halfExtents.x;
			Vector2D y = rotation.YAxis * rect.halfExtents.y;
			writer.Add(center - x - y, center + x - y);
			writer.Add(center + x - y, center + x + y);
			writer.Add(center + x + y, center - x + y);
			writer.Add(center - x + y, center - x - y);
		case .Capsule:
			CapsuleShape capsule = shapes.capsules[meta.poolIndex];
			Vector2D p1 = position + rotation.Rotate(capsule.p1);
			Vector2D p2 = position + rotation.Rotate(capsule.p2);
			float heading = PhysicsMath.Atan2(p2.y - p1.y, p2.x - p1.x);
			Vector2D side = DebugLineWriter.Direction(heading - 0.5f * PhysicsMath.Pi) * capsule.radius;
			writer.Add(p1 + side, p2 + side);
			writer.Arc(p2, capsule.radius, heading - 0.5f * PhysicsMath.Pi, PhysicsMath.Pi, DebugCapSegments);
			writer.Add(p2 - side, p1 - side);
			writer.Arc(p1, capsule.radius, heading + 0.5f * PhysicsMath.Pi, PhysicsMath.Pi, DebugCapSegments);
		case .Polygon:
			let polygon = ref shapes.polygons[meta.poolIndex];
			for (int i = 0; i < polygon.count; i++)
			{
				int next = (i + 1) % polygon.count;
				Vector2D a = position + rotation.Rotate(polygon.vertices[i]);
				Vector2D b = position + rotation.Rotate(polygon.vertices[next]);
				Vector2D normal = rotation.Rotate(polygon.normals[i]);
				writer.Add(a + normal * polygon.radius, b + normal * polygon.radius);
				if (polygon.radius <= 0.0f)
					continue;

				Vector2D nextNormal = rotation.Rotate(polygon.normals[next]);
				float sweep = PhysicsMath.Atan2(Vector2D.Cross(normal, nextNormal), Vector2D.Dot(normal, nextNormal));
				writer.Arc(b, polygon.radius, PhysicsMath.Atan2(normal.y, normal.x), sweep, DebugCornerSegments);
			}
		case .Segment:
			SegmentShape segment = shapes.segments[meta.poolIndex];
			writer.Add(position + rotation.Rotate(segment.p1), position + rotation.Rotate(segment.p2));
		case .Chain:
			ChainShape chain = shapes.chains[meta.poolIndex];
			for (int i = 0; i < chain.SegmentCount; i++)
				writer.Add(position + rotation.Rotate(chain.GetSegmentStart(i)), position + rotation.Rotate(chain.GetSegmentEnd(i)));
		default:
		}
	}

	// Anchor link and arms from the body origins, then the type's axis and limits.
	private void DebugJoint(ref DebugLineWriter writer, int jointIndex)
	{
		JointMeta meta = joints.metas[jointIndex];
		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return;
		int indexB = -1;
		if (meta.bodyB.IsValid && !storage.TryGetIndex(meta.bodyB, out indexB))
			return;

		Vector2D positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		bool limited = meta.flags.HasFlag(.EnableLimit);
		// Where a relative angle of zero points, and the body whose angle is limited.
		float angleBase = indexB >= 0 ? rotationA : 0.0f;
		Vector2D turning = indexB >= 0 ? storage.positions[indexB] : positionA;

		Vector2D anchorA;
		Vector2D anchorB;
		if (!TryGetJointWorldAnchors(.((uint32)jointIndex, meta.generation), out anchorA, out anchorB))
		{
			// Angular-only and coupling joints have no anchors.
			if (indexB >= 0)
				writer.Add(positionA, turning);
			if (meta.type == .RotaryLimit)
			{
				AuxJoint aux = joints.auxJoints[meta.poolIndex];
				DebugAngleLimits(ref writer, turning, angleBase + aux.referenceAngle, aux.lowerAngle, aux.upperAngle);
			}
			return;
		}

		if (meta.type == .Pulley)
		{
			PulleyJoint pulley = joints.pulleyJoints[meta.poolIndex];
			writer.Add(pulley.groundAnchorA, anchorA);
			writer.Add(pulley.groundAnchorB, anchorB);
			writer.Add(pulley.groundAnchorA, pulley.groundAnchorB);
		}
		else
			writer.Add(anchorA, anchorB);

		writer.Add(positionA, anchorA);
		if (indexB >= 0)
			writer.Add(storage.positions[indexB], anchorB);

		switch (meta.type)
		{
		case .Distance:
			DistanceJoint distance = joints.distanceJoints[meta.poolIndex];
			Vector2D delta = anchorB - anchorA;
			if (distance.minLength < distance.maxLength && delta.LengthSquared > PhysicsMath.Epsilon)
			{
				Vector2D direction = delta.Normalized;
				writer.Tick(anchorA + direction * distance.minLength, direction);
				writer.Tick(anchorA + direction * distance.maxLength, direction);
			}
		case .Revolute:
			RevoluteJoint revolute = joints.revoluteJoints[meta.poolIndex];
			if (limited)
				DebugAngleLimits(ref writer, anchorA, angleBase + revolute.referenceAngle, revolute.lowerAngle, revolute.upperAngle);
		case .Prismatic:
			PrismaticJoint prismatic = joints.prismaticJoints[meta.poolIndex];
			DebugAxis(ref writer, anchorA, prismatic.localAxisA.Rotate(rotationA), limited, prismatic.lowerTranslation, prismatic.upperTranslation);
		case .Wheel:
			DebugAxis(ref writer, anchorA, joints.wheelJoints[meta.poolIndex].localAxisA.Rotate(rotationA), false, 0, 0);
		case .Groove:
			writer.Add(anchorA, positionA + joints.grooveJoints[meta.poolIndex].localGrooveB.Rotate(rotationA));
		case .Generic:
			GenericJoint generic = joints.genericJoints[meta.poolIndex];
			Vector2D x = DebugLineWriter.Direction(rotationA);
			if (generic.linearX.mode == .Limited)
				DebugAxis(ref writer, anchorA, x, true, generic.linearX.lower, generic.linearX.upper);
			if (generic.linearY.mode == .Limited)
				DebugAxis(ref writer, anchorA, .(-x.y, x.x), true, generic.linearY.lower, generic.linearY.upper);
			if (generic.angular.mode == .Limited)
				DebugAngleLimits(ref writer, anchorA, angleBase + generic.referenceAngle, generic.angular.lower, generic.angular.upper);
		default:
		}
	}

	private static void DebugAngleLimits(ref DebugLineWriter writer, Vector2D pivot, float zeroAngle, float lower, float upper)
	{
		writer.Add(pivot, pivot + DebugLineWriter.Direction(zeroAngle + lower) * DebugAxisLength);
		writer.Add(pivot, pivot + DebugLineWriter.Direction(zeroAngle + upper) * DebugAxisLength);
	}

	// The travel range with a stop at each end, or a plain axis stub when unlimited.
	private static void DebugAxis(ref DebugLineWriter writer, Vector2D anchor, Vector2D axis, bool limited, float lower, float upper)
	{
		if (!limited)
		{
			writer.Add(anchor - axis * DebugAxisLength, anchor + axis * DebugAxisLength);
			return;
		}

		writer.Add(anchor + axis * lower, anchor + axis * upper);
		writer.Tick(anchor + axis * lower, axis);
		writer.Tick(anchor + axis * upper, axis);
	}
}


// ---------------------------------------------------------------------------
// src/Effectors/Effector2D.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

public enum EffectorType : uint8
{
	None,
	Force,
	Radial,
	Gravity,
	Fluid
}

public enum EffectorFalloff : uint8
{
	Constant,
	// 1 at the centre, 0 from `distance` outward.
	Linear,
	// Full inside `distance`, then distance / d.
	Inverse,
	// Full inside `distance`, then (distance / d)^2.
	InverseSquare
}

// A region effect carried by a sensor collider; build one with the factories and
// attach it with PhysicsWorld.SetShapeEffector.
[System.Reflect(.NonStaticFields)]
public struct Effector2D
{
	public EffectorType type;
	// Bodies whose effector mask shares a bit with this are affected.
	public uint32 layers;
	// Force: newtons. Gravity: m/s^2. Fluid: flow velocity.
	public Vector2D vector;
	// Radial: newtons toward the region centre (negative repels), or m/s^2 when
	// massIndependent. Fluid: density in kg/m^2.
	public float strength;
	public EffectorFalloff falloff;
	public float distance;
	public bool massIndependent;
	// Fluid drag per square metre submerged: force per m/s and torque per rad/s.
	public float linearDrag;
	public float angularDrag;
	// World y of the fluid surface; float.MaxValue = the region's own outline.
	public float surfaceLevel;

	private static Effector2D Of(EffectorType type)
	{
		Effector2D effector = .();
		effector.type = type;
		effector.layers = 1;
		effector.surfaceLevel = float.MaxValue;
		return effector;
	}

	public static Effector2D Wind(Vector2D force)
	{
		Effector2D effector = Of(.Force);
		effector.vector = force;
		return effector;
	}

	public static Effector2D Radial(float strength, EffectorFalloff falloff = .Constant, float distance = 1.0f, bool massIndependent = false)
	{
		Effector2D effector = Of(.Radial);
		effector.strength = strength;
		effector.falloff = falloff;
		effector.distance = distance;
		effector.massIndependent = massIndependent;
		return effector;
	}

	// Replaces world gravity inside (still scaled by the body's gravity scale).
	public static Effector2D Gravity(Vector2D gravity)
	{
		Effector2D effector = Of(.Gravity);
		effector.vector = gravity;
		return effector;
	}

	public static Effector2D Fluid(float density, float linearDrag = 0.0f, float angularDrag = 0.0f,
		Vector2D flow = default, float surfaceLevel = float.MaxValue)
	{
		Effector2D effector = Of(.Fluid);
		effector.strength = density;
		effector.linearDrag = linearDrag;
		effector.angularDrag = angularDrag;
		effector.vector = flow;
		effector.surfaceLevel = surfaceLevel;
		return effector;
	}
}


// ---------------------------------------------------------------------------
// src/Effectors/WorldEffectors.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

// Effector regions, applied serially before velocity integration on every
// substep: bodies in slot order, regions in collider slot order. Only awake,
// untargeted dynamic bodies with a solid collider are affected. Force, radial and
// gravity regions test the body position; fluids clip each solid collider.
// shortcut: every region tests every body; use the broadphase if regions number
// in the hundreds.
// shortcut: sleepers are not woken by a region that moves or is removed.
extension PhysicsWorld
{
	private const int OutlineSegments = 24;
	// Clipping a convex outline against another adds at most one vertex per edge.
	private const int ClipCapacity = PolygonShape.MaxVertices * 2 + 4;

	private List<int> effectorShapes = new .() ~ delete _;
	// What effectors added to each body's velocity this substep (not state).
	private List<Vector2D> effectorDeltas = new .() ~ delete _;

	// Attaches an effector to a Circle, Box, Capsule or Polygon collider, which
	// must also be a sensor to act. A default Effector2D removes it.
	// Fluid surfaces are horizontal: buoyancy assumes gravity along y.
	public bool SetShapeEffector(ShapeId shapeId, Effector2D effector)
	{
		using (syncMonitor.Enter())
		{
			int metaIndex;
			if (!shapes.TryGetMeta(shapeId, out metaIndex))
				return false;
			var meta = ref shapes.metas[metaIndex];
			if (effector.type != .None)
			{
				if (meta.type != .Circle && meta.type != .Box && meta.type != .Capsule && meta.type != .Polygon)
					return false;
				// Written so that NaN fails.
				if (!(effector.vector.LengthSquared < float.MaxValue && Math.Abs(effector.strength) < float.MaxValue
					&& effector.linearDrag >= 0.0f && effector.linearDrag < float.MaxValue
					&& effector.angularDrag >= 0.0f && effector.angularDrag < float.MaxValue
					&& effector.distance >= 0.0f && effector.distance < float.MaxValue
					&& effector.surfaceLevel <= float.MaxValue && effector.surfaceLevel >= float.MinValue))
					return false;
				if (effector.type == .Fluid && !(effector.strength >= 0.0f))
					return false;
				if (effector.type == .Radial && effector.falloff != .Constant && !(effector.distance > 0.0f))
					return false;
			}
			meta.effector = effector;
			WakeAround(meta.bodyIndex);
			return true;
		}
	}

	public bool TryGetShapeEffector(ShapeId shapeId, out Effector2D effector)
	{
		effector = .();
		using (syncMonitor.Enter())
		{
			int metaIndex;
			if (!shapes.TryGetMeta(shapeId, out metaIndex) || shapes.metas[metaIndex].effector.type == .None)
				return false;
			effector = shapes.metas[metaIndex].effector;
			return true;
		}
	}

	// Which effector layers act on the body (all by default). Wakes it.
	public bool SetBodyEffectorMask(BodyId id, uint32 mask)
	{
		using (syncMonitor.Enter())
		{
			int index;
			if (!storage.TryGetIndex(id, out index))
				return false;
			storage.extras[index].ignoredEffectors = ~mask;
			storage.WakeBody(index);
			return true;
		}
	}

	public bool TryGetBodyEffectorMask(BodyId id, out uint32 mask)
	{
		mask = 0;
		using (syncMonitor.Enter())
		{
			int index;
			if (!storage.TryGetIndex(id, out index))
				return false;
			mask = ~storage.extras[index].ignoredEffectors;
			return true;
		}
	}

	private void ApplyEffectors(float h)
	{
		effectorShapes.Clear();
		effectorDeltas.Clear();
		for (int i = 0; i < shapes.metas.Count; i++)
		{
			var meta = ref shapes.metas[i];
			if (meta.active && meta.isSensor && meta.effector.type != .None)
				effectorShapes.Add(i);
		}
		if (effectorShapes.IsEmpty)
			return;

		int count = storage.generations.Count;
		effectorDeltas.Resize(count);
		for (int index = 0; index < count; index++)
		{
			effectorDeltas[index] = .Zero;
			if (!storage.active[index] || storage.motions[index] != .Dynamic || storage.hasTargets[index]
				|| (storage.flags[index] & (.IsStatic | .IsSleeping | .OutOfWorld)) != 0)
				continue;

			Vector2D before = storage.velocities[index];
			ApplyEffectorsTo(index, h);
			effectorDeltas[index] = storage.velocities[index] - before;
		}
	}

	private void ApplyEffectorsTo(int index, float h)
	{
		uint32 accepted = ~storage.extras[index].ignoredEffectors;
		AABB bounds = storage.ComputeAABB(index);
		Vector2D position = storage.positions[index];
		Vector2D gravityOverride = worldGravity;
		// Velocity added by forces so far. Drag ignores it, as it does this
		// substep's gravity, so resting and terminal states come out exact.
		Vector2D pushed = .Zero;
		float spun = 0.0f;

		for (int regionIndex in effectorShapes)
		{
			var meta = ref shapes.metas[regionIndex];
			Effector2D effector = meta.effector;
			if (meta.bodyIndex == index || (effector.layers & accepted) == 0)
				continue;

			ConvexProxy region = default;
			Vector2D front;
			BuildShapeProxy(regionIndex, 0, .Zero, ref region, out front);
			Vector2D low = region.points[0];
			Vector2D high = low;
			for (int i = 1; i < region.count; i++)
			{
				low = Vector2D.Min(low, region.points[i]);
				high = .(Math.Max(high.x, region.points[i].x), Math.Max(high.y, region.points[i].y));
			}
			if (bounds.max.x < low.x - region.radius || bounds.min.x > high.x + region.radius
				|| bounds.max.y < low.y - region.radius || bounds.min.y > high.y + region.radius)
				continue;

			bool fluid = effector.type == .Fluid;
			bool touched = false;
			for (int shapeIndex = shapes.GetFirstShapeIndex(index); shapeIndex >= 0; shapeIndex = shapes.GetNextShapeIndex(shapeIndex))
			{
				var other = ref shapes.metas[shapeIndex];
				if (other.isSensor || !meta.filter.ShouldCollide(other.filter))
					continue;
				touched = true;
				if (!fluid)
					break;
				if (other.type != .Segment && other.type != .Chain)
					ApplyFluid(index, shapeIndex, effector, &region, h, ref pushed, ref spun);
			}
			if (!touched || fluid)
				continue;

			ConvexProxy point = default;
			point.Add(position);
			if (ConvexDistance.Compute(&point, .Zero, &region).distance > 0.0f)
				continue;

			switch (effector.type)
			{
			case .Force:
				Vector2D wind = effector.vector * (storage.invMasses[index] * h);
				storage.velocities[index] += wind;
				pushed += wind;
			case .Radial:
				Vector2D centre = storage.positions[meta.bodyIndex]
					+ shapes.GetShapeCentroid(regionIndex).Rotate(storage.rotations[meta.bodyIndex]);
				Vector2D toCentre = centre - position;
				float d = toCentre.Length;
				if (d <= PhysicsSettings.LinearSlop)
					break;
				float scale = 1.0f;
				if (effector.falloff == .Linear)
					scale = Math.Max(0.0f, 1.0f - d / effector.distance);
				else if (effector.falloff != .Constant)
				{
					scale = effector.distance / Math.Max(d, effector.distance);
					if (effector.falloff == .InverseSquare)
						scale *= scale;
				}
				float inverseMass = effector.massIndependent ? 1.0f : storage.invMasses[index];
				Vector2D pull = toCentre * (effector.strength * scale * inverseMass * h / d);
				storage.velocities[index] += pull;
				pushed += pull;
			case .Gravity:
				// The last region in order wins.
				gravityOverride = effector.vector;
			default:
			}
		}

		storage.velocities[index] += (gravityOverride - worldGravity) * (storage.gravityScales[index] * h);
	}

	// Buoyancy and drag on the part of one collider inside the region and below
	// the surface. Rounded polygon corners are ignored, and
	// overlapping colliders of one body each count their shared area.
	private void ApplyFluid(int index, int shapeIndex, Effector2D effector, ConvexProxy* region, float h,
		ref Vector2D pushed, ref float spun)
	{
		Vector2D origin = storage.positions[index];
		ConvexProxy proxy = default;
		Vector2D front;
		BuildShapeProxy(shapeIndex, 0, origin, ref proxy, out front);

		Vector2D[ClipCapacity] clipped = default;
		Vector2D[ClipCapacity] scratch = default;
		Vector2D[PolygonShape.MaxVertices] edges = default;
		int count = Outline(&proxy, &clipped[0]);

		// The region outline, made relative to the body like the subject.
		int edgeCount = Outline(region, &edges[0]);
		for (int i = 0; i < edgeCount; i++)
			edges[i] -= origin;

		for (int i = 0; i < edgeCount && count > 0; i++)
		{
			Vector2D a = edges[i];
			Vector2D edge = edges[(i + 1) % edgeCount] - a;
			Vector2D outward = .(edge.y, -edge.x);
			count = ClipPlane(&clipped[0], count, outward, Vector2D.Dot(outward, a), &scratch[0]);
			Internal.MemCpy(&clipped[0], &scratch[0], count * sizeof(Vector2D));
		}
		float up = worldGravity.y > 0.0f ? -1.0f : 1.0f;
		if (effector.surfaceLevel < float.MaxValue && count > 0)
		{
			count = ClipPlane(&clipped[0], count, .(0.0f, up), (effector.surfaceLevel - origin.y) * up, &scratch[0]);
			Internal.MemCpy(&clipped[0], &scratch[0], count * sizeof(Vector2D));
		}
		if (count < 3)
			return;

		float twiceArea = 0.0f;
		Vector2D weighted = .Zero;
		Vector2D first = clipped[0];
		for (int i = 1; i + 1 < count; i++)
		{
			Vector2D b = clipped[i] - first;
			Vector2D c = clipped[i + 1] - first;
			float cross = Vector2D.Cross(b, c);
			twiceArea += cross;
			weighted += (b + c) * cross;
		}
		float area = twiceArea * 0.5f;
		if (area <= PhysicsMath.Epsilon)
			return;
		// Submerged centroid, relative to the body position.
		Vector2D lever = first + weighted * (1.0f / (3.0f * twiceArea));

		float invMass = storage.invMasses[index];
		float invInertia = storage.invInertias[index];

		Vector2D buoyancy = worldGravity * (-effector.strength * area * h);
		float torque = Vector2D.Cross(lever, buoyancy);
		storage.velocities[index] += buoyancy * invMass;
		storage.angularVelocities[index] += torque * invInertia;
		pushed += buoyancy * invMass;
		spun += torque * invInertia;

		// Explicit drag, capped so one substep never reverses the relative motion.
		if (effector.linearDrag > 0.0f)
		{
			Vector2D relative = storage.velocities[index] - pushed
				+ Vector2D.Cross(storage.angularVelocities[index] - spun, lever) - effector.vector;
			float response = invMass + lever.LengthSquared * invInertia;
			Vector2D impulse = relative * -Math.Min(effector.linearDrag * area * h, 1.0f / response);
			storage.velocities[index] += impulse * invMass;
			storage.angularVelocities[index] += Vector2D.Cross(lever, impulse) * invInertia;
		}
		if (effector.angularDrag > 0.0f)
			storage.angularVelocities[index] -= (storage.angularVelocities[index] - spun) * Math.Min(effector.angularDrag * area * h * invInertia, 1.0f);
	}

	// Counter-clockwise outline of a proxy; circles and capsule caps become
	// equal-area polygons. points holds at least MaxVertices.
	private static int Outline(ConvexProxy* proxy, Vector2D* points)
	{
		if (proxy.count > 2 || proxy.radius <= 0.0f)
		{
			for (int i = 0; i < proxy.count; i++)
				points[i] = proxy.points[i];
			return proxy.count;
		}

		float step = PhysicsMath.Pi * 2.0f / OutlineSegments;
		float radius = proxy.radius * PhysicsMath.Sqrt(PhysicsMath.Pi * 2.0f / (OutlineSegments * PhysicsMath.Sin(step)));
		Vector2D a = proxy.points[0];
		Vector2D b = proxy.count == 2 ? proxy.points[1] : a;
		Vector2D axis = (b - a).LengthSquared > PhysicsMath.Epsilon ? (b - a).Normalized : .(1.0f, 0.0f);
		Vector2D side = .(-axis.y, axis.x);
		int half = OutlineSegments / 2;
		int count = 0;
		// Cap around b, then around a.
		for (int cap = 0; cap < 2; cap++)
		{
			Vector2D centre = cap == 0 ? b : a;
			for (int i = 0; i <= half; i++)
			{
				float angle = step * (i + cap * half) - PhysicsMath.Pi * 0.5f;
				points[count++] = centre + axis * (PhysicsMath.Cos(angle) * radius) + side * (PhysicsMath.Sin(angle) * radius);
			}
		}
		return count;
	}

	// Keeps the part of a convex outline with Dot(p, normal) <= offset.
	private static int ClipPlane(Vector2D* input, int count, Vector2D normal, float offset, Vector2D* output)
	{
		int result = 0;
		for (int i = 0; i < count; i++)
		{
			Vector2D a = input[i];
			Vector2D b = input[(i + 1) % count];
			float distanceA = Vector2D.Dot(a, normal) - offset;
			float distanceB = Vector2D.Dot(b, normal) - offset;
			if (distanceA <= 0.0f)
				output[result++] = a;
			if ((distanceA < 0.0f && distanceB > 0.0f) || (distanceA > 0.0f && distanceB < 0.0f))
				output[result++] = a + (b - a) * (distanceA / (distanceA - distanceB));
		}
		return result;
	}
}


// ---------------------------------------------------------------------------
// src/Globals/PhysicsMath.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Globals;

// Scalar is the simulation floating point type. Same-architecture lockstep uses
// deterministic IEEE-754 float; a fixed-point backend can later replace the
// alias here without touching collision or solver code.
public typealias Scalar = float;

// Deterministic math used by every simulation stage. Trigonometry is implemented
// in pure Beef (Cody-Waite range reduction + polynomials over float) so results
// never depend on the host libm (glibc vs ucrt vs libSystem). Square root uses
// the LLVM/CPU sqrt instruction, which IEEE-754 guarantees is correctly rounded.
public static class PhysicsMath
{
	public const Scalar Pi = 3.14159265358979323846f;
	public const Scalar TwoPi = 6.28318530717958647692f;
	public const Scalar HalfPi = 1.57079632679489661923f;
	public const Scalar TwoOverPi = 0.63661977236758134308f;

	public const Scalar Epsilon = 0.000001f;

	// pi/2 split into three float chunks so range reduction keeps the reduced
	// argument accurate well past one full turn.
	private const Scalar Pio2High = 1.57079625129699707031f;
	private const Scalar Pio2Mid = 7.54978941586159635335e-08f;
	private const Scalar Pio2Low = 5.39030252995776476554e-15f;

	public const uint64 FnvOffsetBasis = 0xCBF29CE484222325;
	public const uint64 FnvPrime = 0x100000001B3;

	public static Scalar Abs(Scalar value) => Math.Abs(value);

	// Deterministic floor used by the ratchet tooth lattice. Ratchet angles are
	// small and finite, so the int32 truncation is exact.
	public static Scalar Floor(Scalar value)
	{
		if (value >= 0.0f)
			return (Scalar)(int32)value;

		int32 truncated = (int32)value;
		if ((Scalar)truncated == value)
			return value;
		return (Scalar)(truncated - 1);
	}

	// -0.0f compares equal to +0.0f; always publish the canonical +0.0f pattern.
	public static Scalar NormalizeZero(Scalar value)
	{
		if (value == 0.0f)
			return 0.0f;
		return value;
	}

	// IEEE-754 correctly rounded square root (hardware/LLVM intrinsic).
	public static Scalar Sqrt(Scalar value) => Math.Sqrt(value);

	public static Scalar SafeDiv(Scalar numerator, Scalar denominator)
	{
		return SafeDiv(numerator, denominator, Epsilon);
	}

	public static Scalar SafeDiv(Scalar numerator, Scalar denominator, Scalar epsilon)
	{
		if (denominator > epsilon || denominator < -epsilon)
			return numerator / denominator;
		return 0.0f;
	}

	public static Scalar Sin(Scalar radians)
	{
		Scalar reduced;
		int32 quadrant = ReduceByHalfPi(radians, out reduced) & 3;

		switch (quadrant)
		{
		case 0: return SinPoly(reduced);
		case 1: return CosPoly(reduced);
		case 2: return -SinPoly(reduced);
		default: return -CosPoly(reduced);
		}
	}

	public static Scalar Cos(Scalar radians)
	{
		Scalar reduced;
		int32 quadrant = ReduceByHalfPi(radians, out reduced) & 3;

		switch (quadrant)
		{
		case 0: return CosPoly(reduced);
		case 1: return -SinPoly(reduced);
		case 2: return -CosPoly(reduced);
		default: return SinPoly(reduced);
		}
	}

	public static Scalar Atan(Scalar value)
	{
		if (Math.Abs(value) <= 1.0f)
			return AtanPoly(value);

		// atan(x) = sign(x) * pi/2 - atan(1 / x) for |x| > 1
		Scalar result = HalfPi - AtanPoly(1.0f / Math.Abs(value));
		return value < 0.0f ? -result : result;
	}

	public static Scalar Atan2(Scalar y, Scalar x)
	{
		// -0.0f compares equal to +0.0f, so the branches below already treat it
		// as the canonical zero without normalizing the arguments.
		if (x == 0.0f)
		{
			if (y > 0.0f)
				return HalfPi;
			if (y < 0.0f)
				return -HalfPi;
			return 0.0f;
		}

		Scalar absX = Math.Abs(x);
		Scalar absY = Math.Abs(y);

		Scalar angle;
		if (absY <= absX)
			angle = AtanPoly(absY / absX);
		else
			angle = HalfPi - AtanPoly(absX / absY);

		if (x < 0.0f)
			angle = Pi - angle;

		return y < 0.0f ? -angle : angle;
	}

	// n = round(radians / (pi/2)), reduced = radians - n * (pi/2), returned n.
	private static int32 ReduceByHalfPi(Scalar radians, out Scalar reduced)
	{
		Scalar scaled = radians * TwoOverPi;
		Scalar rounded = scaled + (scaled >= 0.0f ? 0.5f : -0.5f);
		int32 n = (int32)rounded;
		Scalar nScalar = (Scalar)n;

		reduced = radians - nScalar * Pio2High;
		reduced -= nScalar * Pio2Mid;
		reduced -= nScalar * Pio2Low;
		return n;
	}

	// sin(x) on [-pi/4, pi/4]
	private static Scalar SinPoly(Scalar value)
	{
		Scalar z = value * value;
		Scalar poly = 2.7557314297e-06f;
		poly = poly * z + -1.9841270114e-04f;
		poly = poly * z + 8.3333337680e-03f;
		poly = poly * z + -1.6666667163e-01f;
		return value + value * z * poly;
	}

	// cos(x) on [-pi/4, pi/4]
	private static Scalar CosPoly(Scalar value)
	{
		Scalar z = value * value;
		Scalar poly = 2.4801587642e-05f;
		poly = poly * z + -1.3888889225e-03f;
		poly = poly * z + 4.1666667908e-02f;
		poly = poly * z + -5.0e-01f;
		return 1.0f + z * poly;
	}

	// atan(x) minimax polynomial on [-1, 1]
	private static Scalar AtanPoly(Scalar value)
	{
		Scalar z = value * value;
		Scalar poly = 2.866225700e-03f;
		poly = poly * z + -1.616573670e-02f;
		poly = poly * z + 4.290961380e-02f;
		poly = poly * z + -7.528964000e-02f;
		poly = poly * z + 1.065626393e-01f;
		poly = poly * z + -1.420889944e-01f;
		poly = poly * z + 1.999355085e-01f;
		poly = poly * z + -3.333314528e-01f;
		return value + value * z * poly;
	}

	// Canonical IEEE-754 bit pattern for hashing: -0.0f hashes as +0.0f.
	public static uint32 ScalarBits(Scalar value)
	{
		if (value == 0.0f)
			return 0;
		return BitConverter.Convert<float, uint32>(value);
	}

	public static uint64 Fnv1aHash(uint64 hash, uint8 value)
	{
		return (hash ^ (uint64)value) * FnvPrime;
	}

	public static uint64 Fnv1aHash(uint64 hash, uint32 value)
	{
		var result = hash;
		result = (result ^ (uint64)(uint8)value) * FnvPrime;
		result = (result ^ (uint64)(uint8)(value >> 8)) * FnvPrime;
		result = (result ^ (uint64)(uint8)(value >> 16)) * FnvPrime;
		result = (result ^ (uint64)(uint8)(value >> 24)) * FnvPrime;
		return result;
	}

	public static uint64 Fnv1aHash(uint64 hash, int32 value) => Fnv1aHash(hash, (uint32)value);

	// Native int is 32-bit on wasm32: without this overload the one picked, and so
	// the hash, depends on the pointer width.
	public static uint64 Fnv1aHash(uint64 hash, int value) => Fnv1aHash(hash, (uint32)(int32)value);

	public static uint64 Fnv1aHash(uint64 hash, uint64 value)
	{
		var result = hash;
		for (int32 i = 0; i < 8; i++)
			result = (result ^ (uint64)(uint8)(value >> (i * 8))) * FnvPrime;
		return result;
	}

	public static uint64 Fnv1aHash(uint64 hash, Scalar value) => Fnv1aHash(hash, ScalarBits(value));

	// splitmix64 finalizer: cheap avalanche for pair keys and state hashes.
	public static uint64 MixBits(uint64 value)
	{
		var result = value;
		result ^= result >> 33;
		result *= 0xFF51AFD7ED558CCD;
		result ^= result >> 33;
		result *= 0xC4CEB9FE1A85EC53;
		result ^= result >> 33;
		return result;
	}
}


// ---------------------------------------------------------------------------
// src/Globals/PhysicsSettings.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Globals;

public class PhysicsSettings
{
	// Defaults for a new PhysicsWorld. Each world carries its own gravity vector
	// and fixed timestep, so these constants only seed world creation and never
	// override a world that has been retuned.
	public const float GravityConstant = -9.81f;
	public const float DeltaTime = 1.0f / 60.0f;
	public const double MaxFrameTime = 0.25;

	// Sequential impulse solver iteration counts.
	public const int VelocityIterations = 8;
	public const int PositionIterations = 3;

	// Collision stabilization (meters).
	public const float LinearSlop = 0.005f;
	public const float BroadphaseMargin = 0.05f;

	// Joint stabilization: the length error a rigid distance joint may keep, and
	// the angular equivalent for limit rows added by later joint types.
	public const float JointLinearSlop = 0.005f;
	public const float JointAngularSlop = 0.01f;

	// Sleeping thresholds.
	public const float TimeToSleep = 0.5f;
	public const float LinearSleepTolerance = 0.05f;
	public const float AngularSleepTolerance = 0.05f;

	// Fraction of the per-tick rest time a moving body loses from its sleep timer.
	// Motion bleeds the timer instead of zeroing it, so one noisy contact tick no
	// longer keeps an otherwise-still body awake, while sustained motion drains it.
	public const float SleepTimerDecay = 0.5f;

	// Every dynamic body starts with this angular damping so spin bleeds off like
	// air drag. The contact solver only applies friction while a contact slips, so
	// without this a purely rolling ball would roll forever. Callers can override
	// per body with SetAngularDamping / Rigidbody.angularDamping (0 restores the
	// ideal frictionless spin).
	public const float DefaultAngularDamping = 0.5f;

	// Contact rolling resistance. A grounded contact dissipates spin with an
	// angular impulse bounded by `RollingResistanceScale * angularDrag *
	// normalImpulse * contactLever`. Because the bound grows with the normal
	// impulse, a hard impact bleeds spin quickly while a light resting contact
	// only drags gently; because it scales with angularDrag, setting a body's
	// angular damping to 0 keeps it free-spinning.
	public const float RollingResistanceScale = 0.1f;
}


// ---------------------------------------------------------------------------
// src/Globals/TokenSource.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Globals;

// Process-wide monotonic nonzero uint32 source for body/joint/collider tokens.
// Shared by every world, so a token from another world never matches here.
// shortcut: wraps after 4 billion tokens, widen to uint64 if that can happen.
public static class TokenSource
{
	private static int32 counter;

	// Last token handed out.
	public static uint32 Last => (uint32)Interlocked.Load(ref counter);

	// Never rewinds: loading a state from another process must not let its tokens be handed out again.
	public static void AdvanceTo(uint32 last)
	{
		int32 current = Interlocked.Load(ref counter);
		while ((uint32)current < last)
		{
			int32 seen = Interlocked.CompareExchange(ref counter, current, (int32)last);
			if (seen == current)
				break;
			current = seen;
		}
	}

	public static uint32 Next()
	{
		uint32 token = (uint32)Interlocked.Increment(ref counter);
		return token != 0 ? token : (uint32)Interlocked.Increment(ref counter);
	}
}


// ---------------------------------------------------------------------------
// src/Interpolation/FixedStepAccumulator.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

// Host-side fixed-step clock for callers that drive Step() from a render loop.
// It is not world state: never hashed or snapshotted.
//
//   int32 steps = clock.Advance(frameSeconds);
//   for (int i < steps)
//       world.Step(clock.stepTime);
//   world.GetInterpolatedPose(id, clock.Alpha, out pose);
public struct FixedStepAccumulator
{
	public readonly float stepTime;
	public readonly int32 maxSteps;
	private float accumulated;

	public this(float stepTime = PhysicsSettings.DeltaTime, int32 maxSteps = 8)
	{
		this.stepTime = stepTime > 0.0f ? stepTime : PhysicsSettings.DeltaTime;
		this.maxSteps = Math.Max(maxSteps, 1);
		accumulated = 0.0f;
	}

	// How far the render time is between the last two steps, in [0, 1).
	public float Alpha => accumulated / stepTime;

	// Adds a frame and returns how many steps are due. Time beyond maxSteps is
	// dropped, so a stall slows the game down instead of spiralling.
	public int32 Advance(float frameSeconds) mut
	{
		// Written as !(>) so NaN is ignored too.
		if (!(frameSeconds > 0.0f))
			return 0;
		accumulated += Math.Min(frameSeconds, (float)PhysicsSettings.MaxFrameTime);

		int32 steps = 0;
		while (accumulated >= stepTime && steps < maxSteps)
		{
			accumulated -= stepTime;
			steps++;
		}
		if (accumulated >= stepTime)
			accumulated %= stepTime;
		return steps;
	}

	public void Reset() mut
	{
		accumulated = 0.0f;
	}
}


// ---------------------------------------------------------------------------
// src/Joints/AuxJoints.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Tuned data of the angular-only auxiliary joints: DampedRotarySpring,
// RotaryLimit and SimpleMotor. All three constrain exactly one angular degree of
// freedom and share the same bookkeeping, so a single pool backs them. The
// relative angle is measured against referenceAngle (captured at creation), and
// the accumulated spring/limit/motor impulses live here so warm starting,
// snapshots and the state hash carry them naturally. None of these joints has a
// linear anchor row.
[System.Reflect(.NonStaticFields)]
public struct AuxJoint
{
	public float referenceAngle;       // Relative angle captured at creation

	public float restAngle;            // DampedRotarySpring target displacement
	public float lowerAngle;           // RotaryLimit lower bound (radians)
	public float upperAngle;           // RotaryLimit upper bound (radians)

	public float motorSpeed;           // SimpleMotor target relative angular speed
	public float maxMotorTorque;       // SimpleMotor torque cap (N m)

	public float frequency;            // Spring frequency in Hz (0 = no row)
	public float dampingRatio;         // Spring damping ratio

	public float springImpulse;        // Accumulated spring-row impulse
	public float lowerImpulse;         // Accumulated lower-limit impulse (>= 0)
	public float upperImpulse;         // Accumulated upper-limit impulse (<= 0)
	public float motorImpulse;         // Accumulated SimpleMotor impulse
	public float reactionTorqueImpulse; // Limit/motor/spring impulse magnitude
}

// Compact creation payload shared by the immediate PhysicsWorld APIs and the
// queued Create* commands. Typed defs (DampedRotarySpringDef, RotaryLimitDef,
// SimpleMotorDef) convert into this fixed-size value so the command queue stays
// a plain copyable record.
public struct AuxJointDef
{
	public JointType type;
	public BodyId bodyA;
	public BodyId bodyB;               // Invalid = angular reference is the world

	public float referenceAngle;       // Used when captureReferenceAngle is false
	public bool captureReferenceAngle;

	public float restAngle;            // DampedRotarySpring
	public float lowerAngle;           // RotaryLimit
	public float upperAngle;
	public float motorSpeed;           // SimpleMotor
	public float maxMotorTorque;
	public float frequency;
	public float dampingRatio;

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static AuxJointDef FromDampedRotarySpring(DampedRotarySpringDef def)
	{
		AuxJointDef aux = Common(def.bodyA, def.bodyB, def.referenceAngle, def.captureReferenceAngle,
			def.collideConnected, def.breakable, def.breakForce, def.breakTorque, def.enabled);
		aux.type = .DampedRotarySpring;
		aux.restAngle = def.restAngle;
		aux.frequency = def.frequency;
		aux.dampingRatio = def.dampingRatio;
		return aux;
	}

	public static AuxJointDef FromRotaryLimit(RotaryLimitDef def)
	{
		AuxJointDef aux = Common(def.bodyA, def.bodyB, def.referenceAngle, def.captureReferenceAngle,
			def.collideConnected, def.breakable, def.breakForce, def.breakTorque, def.enabled);
		aux.type = .RotaryLimit;
		aux.lowerAngle = def.lowerAngle;
		aux.upperAngle = def.upperAngle;
		return aux;
	}

	public static AuxJointDef FromSimpleMotor(SimpleMotorDef def)
	{
		AuxJointDef aux = Common(def.bodyA, def.bodyB, def.referenceAngle, def.captureReferenceAngle,
			def.collideConnected, def.breakable, def.breakForce, def.breakTorque, def.enabled);
		aux.type = .SimpleMotor;
		aux.motorSpeed = def.motorSpeed;
		aux.maxMotorTorque = def.maxMotorTorque;
		return aux;
	}

	private static AuxJointDef Common(BodyId bodyA, BodyId bodyB, float referenceAngle, bool captureReferenceAngle,
		bool collideConnected, bool breakable, float breakForce, float breakTorque, bool enabled)
	{
		AuxJointDef aux = default;
		aux.bodyA = bodyA;
		aux.bodyB = bodyB;
		aux.referenceAngle = referenceAngle;
		aux.captureReferenceAngle = captureReferenceAngle;
		aux.collideConnected = collideConnected;
		aux.breakable = breakable;
		aux.breakForce = breakForce;
		aux.breakTorque = breakTorque;
		aux.enabled = enabled;
		return aux;
	}
}

// Tuned data of one Box2D-style Motor joint. Two linear rows drive body B's
// origin toward body A's origin plus linearOffset (expressed in body A's local
// frame) and one angular row drives the relative angle toward angularOffset.
// Every row is biased by correctionFactor * error / dt and clamped by
// maxForce * dt per axis / maxTorque * dt, so the motor approaches the target
// pose at the requested rate without ever exceeding its force budget. This
// joint always connects two bodies; it has no anchors. The accumulated impulses
// live here for warm starting, snapshots and the state hash.
[System.Reflect(.NonStaticFields)]
public struct MotorJoint
{
	public Vector2D linearOffset;      // Target B origin in body A local space
	public float angularOffset;        // Target relative angle B - A (radians)

	public float correctionFactor;     // Fraction of the pose error removed per tick
	public float maxForce;             // Per-axis linear impulse cap (N)
	public float maxTorque;            // Angular impulse cap (N m)

	public Vector2D linearImpulse;     // Accumulated linear-row impulses (X/Y)
	public float angularImpulse;       // Accumulated angular-row impulse

	public float reactionImpulse;      // Linear-impulse magnitude
	public float reactionTorqueImpulse; // Angular-impulse magnitude
}

// Authoring data for a Motor joint. linearOffset is given in body A's local
// frame and angularOffset is the target B - A rotation. correctionFactor 0
// keeps the rows velocity-only; 1 removes the whole pose error in one tick's
// velocity bias (capped internally). maxForce/maxTorque cap each row's impulse.
public struct MotorJointDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public Vector2D linearOffset;
	public float angularOffset;

	public float correctionFactor;
	public float maxForce;
	public float maxTorque;

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static MotorJointDef Default()
	{
		MotorJointDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.correctionFactor = 0.3f;
		def.maxForce = 1.0f;
		def.maxTorque = 1.0f;
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}
}


// ---------------------------------------------------------------------------
// src/Joints/DistanceJoint.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Tuned data of one Distance / Rope / Spring joint. Anchors are body-local and
// converted at creation; when the joint is anchored to the world, worldAnchorB
// holds the fixed world point instead. Impulse is the accumulated warm-start
// impulse of the joint's single row and lives here (not in the manifold cache),
// so snapshots and the state hash carry it naturally.
[System.Reflect(.NonStaticFields)]
public struct DistanceJoint
{
	public Vector2D localAnchorA;
	public Vector2D localAnchorB;
	public Vector2D worldAnchorB;   // Fixed world point when bodyB is Invalid

	public float minLength;         // Lower length bound (0 for rope)
	public float maxLength;         // Upper length bound (rest length for hard joints)
	public float restLength;        // Spring rest length / hard equality target

	public float frequency;         // Spring frequency in Hz (0 = rigid)
	public float dampingRatio;      // Spring damping ratio

	public float stiffness;         // Force-based spring (N/m), see JointFlags.ForceBased
	public float damping;           // Force-based spring (N s/m)

	public float impulse;           // Accumulated solver impulse (row 0, warm start)
	public float reactionImpulse;   // Accumulated impulse copied out at publish
}


// ---------------------------------------------------------------------------
// src/Joints/FrictionJoint.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Tuned data of one Friction joint. Two linear rows drive the relative velocity
// of the body-local anchors to zero and one angular row drives the relative
// angular velocity to zero, each clamped per axis by maxForce * dt /
// maxTorque * dt. Unlike a weld, a friction joint adds no position constraint,
// so it resists sliding and spin without fixing the relative pose. The
// accumulated impulses live here for warm starting, snapshots and the state
// hash.
[System.Reflect(.NonStaticFields)]
public struct FrictionJoint
{
	public Vector2D localAnchorA;
	public Vector2D localAnchorB;
	public Vector2D worldAnchorB;      // Fixed world point when bodyB is Invalid

	public float maxForce;             // Per-axis linear impulse cap (N)
	public float maxTorque;            // Angular impulse cap (N m)

	public Vector2D linearImpulse;     // Accumulated linear-row impulses (X/Y)
	public float angularImpulse;       // Accumulated angular-row impulse

	public float reactionImpulse;      // Linear-impulse magnitude
	public float reactionTorqueImpulse; // Angular-impulse magnitude
}


// ---------------------------------------------------------------------------
// src/Joints/GearJoint.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Tuned data of one Gear joint. It references two existing Revolute or Prismatic
// joints and couples their measured coordinates with
// coordinateA + ratio * coordinateB = constant, where a revolute coordinate is
// its relative angle (rotationB - rotationA - referenceAngle, or body A's angle
// when world anchored) and a prismatic coordinate is its translation along the
// slider axis. The joint therefore carries no tuning of its own beyond the ratio
// and the captured constant; the referenced JointIds are stored generational
// handles so a snapshot can serialize them directly. Destroying a referenced
// joint destroys this gear (see JointStorage.Destroy), so the handles never
// outlive the joint they name.
[System.Reflect(.NonStaticFields)]
public struct GearJoint
{
	public JointId jointA;             // Referenced Revolute or Prismatic joint
	public JointId jointB;             // Referenced Revolute or Prismatic joint
	public float ratio;                // coordinateA + ratio * coordinateB = constant
	public float constant;             // Captured at creation

	public float impulse;              // Accumulated solver impulse (warm start)
	public float reactionImpulse;      // Accumulated impulse copied out at publish
}


// ---------------------------------------------------------------------------
// src/Joints/GenericJoint.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Per-degree-of-freedom behaviour of a Generic joint, Rapier-style. The two
// linear degrees of freedom run along body A's local X and Y axes and the
// angular degree of freedom is the relative rotation, so the three rows span
// every relative motion of a planar joint.
public enum JointDofMode : uint8
{
	Free = 0,      // No row: the degree of freedom is unconstrained.
	Locked = 1,    // Equality row at the zero coordinate.
	Limited = 2,   // Active-set row inside [lower, upper].
	Spring = 3,    // Soft row pulling the coordinate toward zero.
	Motor = 4      // Velocity row targeting motorSpeed with a force cap.
}

// One configurable degree of freedom. Linear axes use Newtons and metres per
// second; the angular axis uses Newton-metres and radians per second.
[System.Reflect(.NonStaticFields)]
public struct GenericAxis
{
	public JointDofMode mode;
	public float lower;
	public float upper;
	public float stiffness;            // Spring stiffness (0 = soft row is free)
	public float damping;              // Spring damping
	public float motorSpeed;           // Target relative velocity
	public float maxMotorForce;        // Force/torque cap for the motor row

	public static GenericAxis FreeAxis()
	{
		GenericAxis axis = .();
		axis.mode = .Free;
		return axis;
	}

	public static GenericAxis LockedAxis()
	{
		GenericAxis axis = .();
		axis.mode = .Locked;
		return axis;
	}

	public static GenericAxis LimitedAxis(float lower, float upper)
	{
		GenericAxis axis = .();
		axis.mode = .Limited;
		axis.lower = lower;
		axis.upper = upper;
		return axis;
	}

	public static GenericAxis SpringAxis(float stiffness, float damping)
	{
		GenericAxis axis = .();
		axis.mode = .Spring;
		axis.stiffness = stiffness;
		axis.damping = damping;
		return axis;
	}

	public static GenericAxis MotorAxis(float speed, float maxForce)
	{
		GenericAxis axis = .();
		axis.mode = .Motor;
		axis.motorSpeed = speed;
		axis.maxMotorForce = maxForce;
		return axis;
	}
}

// Tuned data of one Generic joint: two linear degrees of freedom along body A's
// local X/Y axes plus the relative angular degree of freedom, each configured
// independently as free, locked, limited, spring or motor. The joint composes
// the same point/limit/soft/motor row forms as the specialised joints, so a
// Generic with both linear axes locked and the angular axis free behaves like a
// hinge, and one with only linear Y and the angular axis locked behaves like a
// slider. The accumulators are stored here for warm starting, snapshots and the
// state hash.
[System.Reflect(.NonStaticFields)]
public struct GenericJoint
{
	public Vector2D localAnchorA;
	public Vector2D localAnchorB;
	public Vector2D worldAnchorB;      // Fixed world point when bodyB is Invalid

	public float referenceAngle;       // Captured relative angle at creation

	public GenericAxis linearX;
	public GenericAxis linearY;
	public GenericAxis angular;

	public Vector2D linearImpulse;     // Accumulated X/Y linear-row impulses
	public float angularImpulse;       // Accumulated angular-row impulse

	public float reactionImpulse;      // Combined linear impulse magnitude
	public float reactionTorqueImpulse; // |angular impulse|
}


// ---------------------------------------------------------------------------
// src/Joints/GrooveJoint.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Tuned data of one Groove joint. Body A carries a straight groove segment in
// its local frame and body B's anchor must stay on that segment. The
// perpendicular row keeps the anchor on the groove line, while a single
// active-set axial row stops the anchor at either endpoint. The anchor may slide
// freely between the endpoints but can never leave the segment. The accumulators
// live here for warm starting, snapshots and the state hash.
[System.Reflect(.NonStaticFields)]
public struct GrooveJoint
{
	public Vector2D localAnchorA;      // Groove start (body A local)
	public Vector2D localGrooveB;      // Groove end (body A local)
	public Vector2D localAnchorB;      // Body B anchor (body B local)
	public Vector2D worldAnchorB;      // Fixed world point when bodyB is Invalid

	public float perpImpulse;          // Accumulated perpendicular-row impulse
	public float axialImpulse;         // Axial limit impulse (>= 0 lower, <= 0 upper)

	public float reactionImpulse;      // Combined linear impulse magnitude
}


// ---------------------------------------------------------------------------
// src/Joints/JointDefs.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Authoring data for a Distance / Rope / Spring joint. Local anchors are stored
// directly; FromWorldAnchors() converts a pair of world-space anchors into the
// local form using the body transforms at creation time. bodyB == Invalid means
// the joint is anchored to the fixed world point worldAnchorB.
public struct DistanceJointDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public Vector2D localAnchorA;
	public Vector2D localAnchorB;
	public Vector2D worldAnchorB;

	public float restLength;        // Negative = derive from the anchors
	public float minLength;         // Negative = 0
	public float maxLength;         // Negative = restLength
	public bool hasLengthBounds;    // false = hard equality at restLength

	public bool useSpring;
	public float frequency;
	public float dampingRatio;

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static DistanceJointDef Default()
	{
		DistanceJointDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.restLength = -1.0f;
		def.minLength = -1.0f;
		def.maxLength = -1.0f;
		def.hasLengthBounds = false;
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}

	// Rigid distance joint: the anchor distance is held exactly at restLength
	// (derived from the current anchors when negative).
	public static DistanceJointDef Hard(BodyId bodyA, BodyId bodyB, Vector2D localAnchorA, Vector2D localAnchorB, float restLength = -1.0f)
	{
		DistanceJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;
		def.localAnchorA = localAnchorA;
		def.localAnchorB = localAnchorB;
		def.restLength = restLength;
		return def;
	}

	// Rope joint: free to compress, pulls only when the length exceeds maxLength.
	public static DistanceJointDef Rope(BodyId bodyA, BodyId bodyB, Vector2D localAnchorA, Vector2D localAnchorB, float maxLength)
	{
		DistanceJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;
		def.localAnchorA = localAnchorA;
		def.localAnchorB = localAnchorB;
		def.minLength = 0.0f;
		def.maxLength = maxLength;
		def.restLength = maxLength;
		def.hasLengthBounds = true;
		return def;
	}

	// Soft spring joint targeting restLength with a frequency (Hz) and damping
	// ratio. frequency 0 falls back to a rigid joint.
	public static DistanceJointDef Spring(BodyId bodyA, BodyId bodyB, Vector2D localAnchorA, Vector2D localAnchorB, float restLength, float frequency, float dampingRatio)
	{
		DistanceJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;
		def.localAnchorA = localAnchorA;
		def.localAnchorB = localAnchorB;
		def.restLength = restLength;
		def.useSpring = true;
		def.frequency = frequency;
		def.dampingRatio = dampingRatio;
		return def;
	}

	// Converts a pair of world-space anchors into the body-local form. A missing
	// (invalid/stale) body B turns the joint into a world-anchored joint whose
	// fixed point is worldAnchorB.
	public static DistanceJointDef FromWorldAnchors(BodyStorage storage, BodyId bodyA, BodyId bodyB, Vector2D worldAnchorA, Vector2D worldAnchorB)
	{
		DistanceJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;

		int indexA;
		if (storage.TryGetIndex(bodyA, out indexA))
			def.localAnchorA = (worldAnchorA - storage.positions[indexA]).InvRotate(storage.rotations[indexA]);
		else
			def.localAnchorA = worldAnchorA;

		int indexB;
		if (storage.TryGetIndex(bodyB, out indexB))
		{
			def.localAnchorB = (worldAnchorB - storage.positions[indexB]).InvRotate(storage.rotations[indexB]);
		}
		else
		{
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = worldAnchorB;
		}

		def.restLength = (worldAnchorB - worldAnchorA).Length;
		return def;
	}
}

// Authoring data for a Revolute (hinge/pin) joint. The two body-local anchors
// become coincident; the relative angle may be limited and/or driven by a motor.
// bodyB == Invalid anchors the joint to worldAnchorB, in which case the joint
// angle follows body A's rotation relative to the captured reference angle.
public struct RevoluteJointDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public Vector2D localAnchorA;
	public Vector2D localAnchorB;
	public Vector2D worldAnchorB;

	public float referenceAngle;    // Used when captureReferenceAngle is false
	public bool captureReferenceAngle; // true = derive from the body rotations

	public bool enableLimit;
	public float lowerAngle;
	public float upperAngle;

	public bool enableMotor;
	public float motorSpeed;
	public float maxMotorTorque;

	public float frequency;         // Soft-limit frequency (0 = hard limit)
	public float dampingRatio;

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static RevoluteJointDef Default()
	{
		RevoluteJointDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.captureReferenceAngle = true;
		def.lowerAngle = -PhysicsMath.Pi;
		def.upperAngle = PhysicsMath.Pi;
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}

	// Converts a single shared world anchor into the body-local form. A missing
	// (invalid/stale) body B turns the joint into a world-anchored hinge whose
	// fixed point is worldAnchorB.
	public static RevoluteJointDef FromWorldAnchor(BodyStorage storage, BodyId bodyA, BodyId bodyB, Vector2D worldAnchor)
	{
		RevoluteJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;

		int indexA;
		if (storage.TryGetIndex(bodyA, out indexA))
			def.localAnchorA = (worldAnchor - storage.positions[indexA]).InvRotate(storage.rotations[indexA]);
		else
			def.localAnchorA = worldAnchor;

		int indexB;
		if (storage.TryGetIndex(bodyB, out indexB))
			def.localAnchorB = (worldAnchor - storage.positions[indexB]).InvRotate(storage.rotations[indexB]);
		else
		{
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = worldAnchor;
		}

		return def;
	}
}

// Authoring data for a DampedRotarySpring: one soft angular row pulls the
// relative angle to restAngle (measured from the reference angle captured at
// creation) with a frequency in Hz and a damping ratio. There is no anchor row,
// so the bodies' relative position is untouched. bodyB == Invalid makes the
// spring act between body A and the fixed world orientation.
public struct DampedRotarySpringDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public float referenceAngle;       // Used when captureReferenceAngle is false
	public bool captureReferenceAngle;

	public float restAngle;            // Target relative angle offset (radians)
	public float frequency;            // Spring frequency in Hz (0 = no row)
	public float dampingRatio;         // 0 = undamped, 1 = critical

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static DampedRotarySpringDef Default()
	{
		DampedRotarySpringDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.captureReferenceAngle = true;
		def.frequency = 2.0f;
		def.dampingRatio = 0.5f;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}
}

// Authoring data for a RotaryLimit: clamps the relative angle to
// [lowerAngle, upperAngle] without anchoring either body. bodyB == Invalid
// limits body A's rotation relative to its creation orientation.
public struct RotaryLimitDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public float referenceAngle;       // Used when captureReferenceAngle is false
	public bool captureReferenceAngle;

	public float lowerAngle;           // Lower bound (radians)
	public float upperAngle;           // Upper bound (radians)

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static RotaryLimitDef Default()
	{
		RotaryLimitDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.captureReferenceAngle = true;
		def.lowerAngle = -PhysicsMath.Pi;
		def.upperAngle = PhysicsMath.Pi;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}
}

// Authoring data for a SimpleMotor: drives the relative angular velocity to
// motorSpeed, with each tick's angular impulse capped at maxMotorTorque * dt.
// The motor adds no positional or angular constraint of its own.
public struct SimpleMotorDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public float referenceAngle;       // Used when captureReferenceAngle is false
	public bool captureReferenceAngle;

	public float motorSpeed;           // Target relative angular velocity (rad/s)
	public float maxMotorTorque;       // Torque cap (N m)

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static SimpleMotorDef Default()
	{
		SimpleMotorDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.captureReferenceAngle = true;
		def.maxMotorTorque = 1.0f;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}
}

// Authoring data for a Prismatic (slider) joint. The anchors are kept on the
// axis, the relative angle is held at referenceAngle, and the translation along
// the axis may be limited and/or driven by a motor. localAxisA is a direction in
// body A's local space; FromWorldAnchor() converts a world axis into it.
public struct PrismaticJointDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public Vector2D localAnchorA;
	public Vector2D localAnchorB;
	public Vector2D worldAnchorB;

	public Vector2D localAxisA;        // Unit slider axis in body A local space

	public float referenceAngle;       // Used when captureReferenceAngle is false
	public bool captureReferenceAngle;

	public bool enableLimit;
	public float lowerTranslation;     // Lower limit along the axis (m)
	public float upperTranslation;     // Upper limit along the axis (m)

	public bool enableMotor;
	public float motorSpeed;           // Target axial speed (m/s)
	public float maxMotorForce;        // Axial force cap (N)

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static PrismaticJointDef Default()
	{
		PrismaticJointDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.localAxisA = .(1.0f, 0.0f);
		def.captureReferenceAngle = true;
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}

	// Converts a single shared world anchor and a world-space axis into the
	// body-local form. A missing (invalid/stale) body B turns the joint into a
	// slider anchored to the fixed point worldAnchorB.
	public static PrismaticJointDef FromWorldAnchor(BodyStorage storage, BodyId bodyA, BodyId bodyB, Vector2D worldAnchor, Vector2D worldAxis)
	{
		PrismaticJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;

		Vector2D axis = worldAxis.Normalized;
		if (axis.LengthSquared <= 0.0f)
			axis = .(1.0f, 0.0f);

		int indexA;
		if (storage.TryGetIndex(bodyA, out indexA))
		{
			def.localAnchorA = (worldAnchor - storage.positions[indexA]).InvRotate(storage.rotations[indexA]);
			def.localAxisA = axis.InvRotate(storage.rotations[indexA]).Normalized;
		}
		else
		{
			def.localAnchorA = worldAnchor;
			def.localAxisA = axis;
		}

		int indexB;
		if (storage.TryGetIndex(bodyB, out indexB))
			def.localAnchorB = (worldAnchor - storage.positions[indexB]).InvRotate(storage.rotations[indexB]);
		else
		{
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = worldAnchor;
		}

		return def;
	}
}

// Authoring data for a Wheel joint. The perpendicular row locks the wheel to the
// axle, the spring row along the axis is the suspension, and the motor drives
// the relative angular velocity. localAxisA is the suspension direction in body
// A's local space; FromWorldAnchor() converts a world axis into it.
public struct WheelJointDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public Vector2D localAnchorA;
	public Vector2D localAnchorB;
	public Vector2D worldAnchorB;

	public Vector2D localAxisA;        // Unit suspension axis in body A local space

	public float frequency;            // Suspension frequency in Hz (0 = rigid)
	public float dampingRatio;         // Suspension damping ratio

	public bool enableMotor;
	public float motorSpeed;           // Target relative angular velocity (rad/s)
	public float maxMotorTorque;       // Torque cap (N m)

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static WheelJointDef Default()
	{
		WheelJointDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.localAxisA = .(0.0f, 1.0f);
		def.frequency = 4.0f;
		def.dampingRatio = 0.7f;
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}

	// Converts a single shared world anchor and a world-space suspension axis
	// into the body-local form. A missing (invalid/stale) body B turns the joint
	// into a wheel anchored to the fixed point worldAnchorB.
	public static WheelJointDef FromWorldAnchor(BodyStorage storage, BodyId bodyA, BodyId bodyB, Vector2D worldAnchor, Vector2D worldAxis)
	{
		WheelJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;

		Vector2D axis = worldAxis.Normalized;
		if (axis.LengthSquared <= 0.0f)
			axis = .(0.0f, 1.0f);

		int indexA;
		if (storage.TryGetIndex(bodyA, out indexA))
		{
			def.localAnchorA = (worldAnchor - storage.positions[indexA]).InvRotate(storage.rotations[indexA]);
			def.localAxisA = axis.InvRotate(storage.rotations[indexA]).Normalized;
		}
		else
		{
			def.localAnchorA = worldAnchor;
			def.localAxisA = axis;
		}

		int indexB;
		if (storage.TryGetIndex(bodyB, out indexB))
			def.localAnchorB = (worldAnchor - storage.positions[indexB]).InvRotate(storage.rotations[indexB]);
		else
		{
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = worldAnchor;
		}

		return def;
	}
}

// Authoring data for a Weld (fixed) joint. Two body-local anchors become
// coincident and the relative angle is held at the captured reference angle, so
// the bodies move as one rigid body. A positive stiffness/damping pair turns
// every row soft (deflect-and-recover). bodyB == Invalid anchors the joint to
// the fixed world point worldAnchorB.
public struct WeldJointDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public Vector2D localAnchorA;
	public Vector2D localAnchorB;
	public Vector2D worldAnchorB;

	public float referenceAngle;       // Used when captureReferenceAngle is false
	public bool captureReferenceAngle;

	public float stiffness;            // Soft-weld stiffness (0 = rigid)
	public float damping;              // Soft-weld damping

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static WeldJointDef Default()
	{
		WeldJointDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.captureReferenceAngle = true;
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}

	// Converts a single shared world anchor into the body-local form. A missing
	// (invalid/stale) body B turns the joint into a weld to the fixed point.
	public static WeldJointDef FromWorldAnchor(BodyStorage storage, BodyId bodyA, BodyId bodyB, Vector2D worldAnchor)
	{
		WeldJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;

		int indexA;
		if (storage.TryGetIndex(bodyA, out indexA))
			def.localAnchorA = (worldAnchor - storage.positions[indexA]).InvRotate(storage.rotations[indexA]);
		else
			def.localAnchorA = worldAnchor;

		int indexB;
		if (storage.TryGetIndex(bodyB, out indexB))
			def.localAnchorB = (worldAnchor - storage.positions[indexB]).InvRotate(storage.rotations[indexB]);
		else
		{
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = worldAnchor;
		}

		return def;
	}
}

// Authoring data for a Friction joint. Two linear rows damp the relative
// velocity of the body-local anchors and one angular row damps the relative
// angular velocity, each clamped by maxForce * dt / maxTorque * dt. The joint
// adds no position constraint. bodyB == Invalid anchors the linear rows to the
// fixed world point worldAnchorB.
public struct FrictionJointDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public Vector2D localAnchorA;
	public Vector2D localAnchorB;
	public Vector2D worldAnchorB;

	public float maxForce;             // Per-axis linear impulse cap (N)
	public float maxTorque;            // Angular impulse cap (N m)

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static FrictionJointDef Default()
	{
		FrictionJointDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.maxForce = 0.0f;
		def.maxTorque = 0.0f;
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}

	// Converts a single shared world anchor into the body-local form. A missing
	// (invalid/stale) body B turns the joint into a damper against the fixed
	// world point worldAnchorB.
	public static FrictionJointDef FromWorldAnchor(BodyStorage storage, BodyId bodyA, BodyId bodyB, Vector2D worldAnchor)
	{
		FrictionJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;

		int indexA;
		if (storage.TryGetIndex(bodyA, out indexA))
			def.localAnchorA = (worldAnchor - storage.positions[indexA]).InvRotate(storage.rotations[indexA]);
		else
			def.localAnchorA = worldAnchor;

		int indexB;
		if (storage.TryGetIndex(bodyB, out indexB))
			def.localAnchorB = (worldAnchor - storage.positions[indexB]).InvRotate(storage.rotations[indexB]);
		else
		{
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = worldAnchor;
		}

		return def;
	}
}

// Authoring data for a Mouse (drag) joint. The body-local anchor is pulled
// towards the world-space target by two soft rows; maxForce caps the impulse.
public struct MouseJointDef
{
	public BodyId body;

	public Vector2D localAnchor;    // Body-local grabbed point (Zero = center)
	public Vector2D target;         // World-space target

	public float maxForce;
	public float frequency;
	public float dampingRatio;

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static MouseJointDef Default()
	{
		MouseJointDef def = .();
		def.body = BodyId.Invalid;
		def.maxForce = 1000.0f;
		def.frequency = 5.0f;
		def.dampingRatio = 0.7f;
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}
}

// Authoring data for a Pulley joint. Each body has a body-local anchor pulled
// towards its own fixed ground anchor; the rope lengths obey
// lengthA + ratio * lengthB = constant. lengthA/lengthB may be supplied
// explicitly (a negative value derives them from the current anchor distances)
// and constant may be supplied explicitly (a negative value derives it from the
// two lengths). The pulley always connects two live bodies. FromWorldAnchors()
// converts the two world-space body anchor points into the local form.
public struct PulleyJointDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public Vector2D groundAnchorA;      // Fixed world point for body A's rope
	public Vector2D groundAnchorB;      // Fixed world point for body B's rope
	public Vector2D localAnchorA;       // Body-A-local anchor
	public Vector2D localAnchorB;       // Body-B-local anchor

	public float lengthA;               // Negative = derive from the anchors
	public float lengthB;               // Negative = derive from the anchors
	public float ratio;                 // lengthA + ratio * lengthB = constant
	public float constant;              // Negative = derive as lengthA + ratio * lengthB

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static PulleyJointDef Default()
	{
		PulleyJointDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.lengthA = -1.0f;
		def.lengthB = -1.0f;
		def.ratio = 1.0f;
		def.constant = -1.0f;
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}

	// Converts a pair of world-space body anchors into the body-local form. The
	// ground anchors are already world points and are stored unchanged.
	public static PulleyJointDef FromWorldAnchors(BodyStorage storage, BodyId bodyA, BodyId bodyB,
		Vector2D groundAnchorA, Vector2D groundAnchorB, Vector2D worldAnchorA, Vector2D worldAnchorB, float ratio = 1.0f)
	{
		PulleyJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;
		def.groundAnchorA = groundAnchorA;
		def.groundAnchorB = groundAnchorB;
		def.ratio = ratio;

		int indexA;
		if (storage.TryGetIndex(bodyA, out indexA))
			def.localAnchorA = (worldAnchorA - storage.positions[indexA]).InvRotate(storage.rotations[indexA]);
		else
			def.localAnchorA = worldAnchorA;

		int indexB;
		if (storage.TryGetIndex(bodyB, out indexB))
			def.localAnchorB = (worldAnchorB - storage.positions[indexB]).InvRotate(storage.rotations[indexB]);
		else
			def.localAnchorB = worldAnchorB;

		return def;
	}
}

// Authoring data for a Gear joint. It names two existing Revolute or Prismatic
// joints and couples their coordinates by ratio; the constant is captured from
// the current transforms at creation. Creation fails (returns JointId.Invalid)
// when either reference is missing, is not a Revolute/Prismatic joint, or names
// the same moving body twice.
public struct GearJointDef
{
	public JointId jointA;
	public JointId jointB;
	public float ratio;                 // coordinateA + ratio * coordinateB = constant

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static GearJointDef Default()
	{
		GearJointDef def = .();
		def.jointA = JointId.Invalid;
		def.jointB = JointId.Invalid;
		def.ratio = 1.0f;
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}
}

// Authoring data for a Groove joint. The groove is the segment from
// localAnchorA (start) to localGrooveB (end) in body A's local frame; body B's
// anchor is free to slide along it but cannot leave it. FromWorldAnchors()
// converts a world-space groove segment plus world anchor into the local form,
// and an invalid body B turns the moving anchor into the fixed world point
// worldAnchorB.
public struct GrooveJointDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public Vector2D localAnchorA;      // Groove start (body A local)
	public Vector2D localGrooveB;      // Groove end (body A local)
	public Vector2D localAnchorB;      // Body B anchor (body B local)
	public Vector2D worldAnchorB;

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static GrooveJointDef Default()
	{
		GrooveJointDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.localGrooveB = .(1.0f, 0.0f);
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}

	// Converts a world-space groove segment and a world-space body anchor into
	// the body-local form used by the solver.
	public static GrooveJointDef FromWorldAnchors(BodyStorage storage, BodyId bodyA, BodyId bodyB,
		Vector2D worldGrooveA, Vector2D worldGrooveB, Vector2D worldAnchorB)
	{
		GrooveJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;

		int indexA;
		if (storage.TryGetIndex(bodyA, out indexA))
		{
			def.localAnchorA = (worldGrooveA - storage.positions[indexA]).InvRotate(storage.rotations[indexA]);
			def.localGrooveB = (worldGrooveB - storage.positions[indexA]).InvRotate(storage.rotations[indexA]);
		}
		else
		{
			def.localAnchorA = worldGrooveA;
			def.localGrooveB = worldGrooveB;
		}

		int indexB;
		if (storage.TryGetIndex(bodyB, out indexB))
			def.localAnchorB = (worldAnchorB - storage.positions[indexB]).InvRotate(storage.rotations[indexB]);
		else
		{
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = worldAnchorB;
		}

		return def;
	}
}

// Authoring data for a Ratchet joint. The relative angle may increase freely,
// while backward rotation is blocked at the current tooth. `pitch` is the tooth
// spacing in radians and `phase` shifts the tooth pattern; both are stored in
// the relative-angle frame defined by referenceAngle.
public struct RatchetJointDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public float referenceAngle;       // Used when captureReferenceAngle is false
	public bool captureReferenceAngle;

	public float pitch;                // Tooth spacing (rad), must be positive
	public float phase;                // Tooth offset (rad)

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static RatchetJointDef Default()
	{
		RatchetJointDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.captureReferenceAngle = true;
		def.pitch = 0.1f;
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}
}

// Authoring data for a Generic joint. The three degrees of freedom are body A's
// local X and Y translation and the relative angle. The Default() leaves every
// degree of freedom free; Hinge() and Slider() build the two common
// compositions used by the tests.
public struct GenericJointDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public Vector2D localAnchorA;
	public Vector2D localAnchorB;
	public Vector2D worldAnchorB;

	public float referenceAngle;       // Used when captureReferenceAngle is false
	public bool captureReferenceAngle;

	public GenericAxis linearX;
	public GenericAxis linearY;
	public GenericAxis angular;

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static GenericJointDef Default()
	{
		GenericJointDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.captureReferenceAngle = true;
		def.linearX = GenericAxis.FreeAxis();
		def.linearY = GenericAxis.FreeAxis();
		def.angular = GenericAxis.FreeAxis();
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}

	// Converts a shared world anchor into the body-local form. A missing body B
	// turns the joint into one anchored to the fixed world point.
	public static GenericJointDef FromWorldAnchor(BodyStorage storage, BodyId bodyA, BodyId bodyB, Vector2D worldAnchor)
	{
		GenericJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;

		int indexA;
		if (storage.TryGetIndex(bodyA, out indexA))
			def.localAnchorA = (worldAnchor - storage.positions[indexA]).InvRotate(storage.rotations[indexA]);
		else
			def.localAnchorA = worldAnchor;

		int indexB;
		if (storage.TryGetIndex(bodyB, out indexB))
			def.localAnchorB = (worldAnchor - storage.positions[indexB]).InvRotate(storage.rotations[indexB]);
		else
		{
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = worldAnchor;
		}

		return def;
	}

	// Hinge composition: both linear axes locked, rotation free.
	public static GenericJointDef Hinge(BodyId bodyA, BodyId bodyB, Vector2D localAnchorA, Vector2D localAnchorB)
	{
		GenericJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;
		def.localAnchorA = localAnchorA;
		def.localAnchorB = localAnchorB;
		def.linearX = GenericAxis.LockedAxis();
		def.linearY = GenericAxis.LockedAxis();
		return def;
	}

	// Slider composition: translation along body A's local X axis, with the
	// perpendicular translation and the relative rotation locked.
	public static GenericJointDef Slider(BodyId bodyA, BodyId bodyB, Vector2D localAnchorA, Vector2D localAnchorB)
	{
		GenericJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;
		def.localAnchorA = localAnchorA;
		def.localAnchorB = localAnchorB;
		def.linearY = GenericAxis.LockedAxis();
		def.angular = GenericAxis.LockedAxis();
		return def;
	}
}


// ---------------------------------------------------------------------------
// src/Joints/JointEvents.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// One break reported by the joint solver after the velocity solve. Events are
// collected serially, sorted by JointId, and converted into DestroyJoint
// commands stamped tickCount + 1 so a break never changes the current tick's
// state hash on any worker count.
public struct JointBreakEvent
{
	public JointId joint;
	public float reactionForce;
	public float reactionTorque;
	public uint32 jointToken;
	public uint32 tokenA;
	public uint32 tokenB; // 0 for a world anchor
}

// Reusable per-tick break-event buffer. Cleared at the start of every Step().
public class JointEventBuffer
{
	public List<JointBreakEvent> breakEvents = new .() ~ delete _;

	public void Clear()
	{
		breakEvents.Clear();
	}

	public void Add(JointId joint, float reactionForce, float reactionTorque)
	{
		JointBreakEvent event = .();
		event.joint = joint;
		event.reactionForce = reactionForce;
		event.reactionTorque = reactionTorque;
		breakEvents.Add(event);
	}

	// Sorts events by JointId so downstream destroy commands are deterministic.
	public void SortByJointId()
	{
		for (int i = 1; i < breakEvents.Count; i++)
		{
			JointBreakEvent value = breakEvents[i];
			int j = i - 1;
			while (j >= 0 && Compare(breakEvents[j], value) > 0)
			{
				breakEvents[j + 1] = breakEvents[j];
				j--;
			}
			breakEvents[j + 1] = value;
		}
	}

	private static int Compare(JointBreakEvent lhs, JointBreakEvent rhs)
	{
		if (lhs.joint.index < rhs.joint.index)
			return -1;
		if (lhs.joint.index > rhs.joint.index)
			return 1;
		if (lhs.joint.generation < rhs.joint.generation)
			return -1;
		if (lhs.joint.generation > rhs.joint.generation)
			return 1;
		return 0;
	}

	public int GetBufferCapacity()
	{
		return breakEvents.Capacity;
	}
}


// ---------------------------------------------------------------------------
// src/Joints/JointId.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Generational handle into JointStorage. The slot index addresses the JointMeta
// arrays while the generation invalidates handles whose joint has been destroyed
// and whose slot has since been reused by an unrelated joint.
public struct JointId
{
	public uint32 index;
	public uint32 generation;

	public this(uint32 index, uint32 generation)
	{
		this.index = index;
		this.generation = generation;
	}

	public bool IsValid => generation != 0 && index != uint32.MaxValue;

	public static JointId Invalid => .(uint32.MaxValue, 0);

	public bool Equals(JointId other)
	{
		return index == other.index && generation == other.generation;
	}

	public int GetHashCode()
	{
		uint64 hash = ((uint64)generation << 32) | (uint64)index;
		return (int)(hash ^ (hash >> 32));
	}

	public static bool operator==(JointId lhs, JointId rhs)
	{
		return lhs.index == rhs.index && lhs.generation == rhs.generation;
	}

	public static bool operator!=(JointId lhs, JointId rhs)
	{
		return !(lhs == rhs);
	}
}


// ---------------------------------------------------------------------------
// src/Joints/JointSolver.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Per-row bookkeeping for the NGS position pass and the publish phase.
// For Distance rows mode is: 0 = rigid equality, 1 = rope max (pull only),
// 2 = rope min (push only), 3 = soft spring row (no NGS). For Revolute rows the
// same field carries the row role (point X/Y, lower/upper limit, motor) and for
// Mouse rows it carries the soft axis (X/Y).
public struct JointRowInfo
{
	public int jointIndex;
	public uint8 mode;
	public float target;
	public bool positionSolve;
}

// Accumulated Jacobian of a Gear row. A gear couples the coordinates of two
// referenced joints, so up to four distinct bodies contribute; contributions on
// the same body are merged into one slot. Built as a local value inside the
// assembly and NGS callbacks, so two gear blocks running on different workers
// never share scratch state.
public struct GearTerms
{
	public const int MaxBodies = 4;

	public int count;
	public float coordinate;
	public int[MaxBodies] indices;
	public Vector2D[MaxBodies] linears;
	public float[MaxBodies] angulars;

	public void Add(int index, Vector2D linear, float angular) mut
	{
		if (index < 0)
			return;

		for (int i = 0; i < count; i++)
		{
			if (indices[i] == index)
			{
				linears[i] += linear;
				angulars[i] += angular;
				return;
			}
		}

		if (count >= MaxBodies)
			return;

		indices[count] = index;
		linears[count] = linear;
		angulars[count] = angular;
		count++;
	}

	public float ComputeInverseMass(BodyStorage storage)
	{
		float inverseMass = 0.0f;
		for (int i = 0; i < count; i++)
		{
			int index = indices[i];
			inverseMass += storage.invMasses[index] * linears[i].LengthSquared
				+ storage.invInertias[index] * angulars[i] * angulars[i];
		}
		return inverseMass;
	}
}

// Builds the shared ConstraintRow array for active joints, warm starts it, runs
// the sequential-impulse velocity and NGS position passes, then writes the
// accumulated impulses, reaction forces and break events back. Rows are grouped
// per joint and assembled in deterministic (JointType, jointIndex) order. The
// world colors each group together with the contact blocks and dispatches it
// like any other block, so a joint's rows always execute in order on one worker.
public class JointSolver
{
	const float Epsilon = 0.00001f;

	// NGS joint recovery. Matches the contact position solver's fraction/cap so
	// anchors converge at the same rate as contact penetration.
	public float jointRecovery = 0.2f;
	public float maxCorrection = 0.2f;

	// Row roles carried by JointRowInfo.mode for the non-distance types.
	const uint8 RolePointX = 0;
	const uint8 RolePointY = 1;
	const uint8 RoleLimitLower = 2;
	const uint8 RoleLimitUpper = 3;
	const uint8 RoleMotor = 4;
	const uint8 RoleSpring = 5;

	// Prismatic/Wheel rows whose impulses are not angular-only. The perpendicular
	// rows and the prismatic angular-equality row need their own roles so Publish
	// can write each accumulator back to the matching field.
	const uint8 RolePrismaticPerp = 6;
	const uint8 RolePrismaticAngular = 7;
	const uint8 RoleWheelPerp = 8;
	const uint8 RoleAngular = 9;

	// Single-row coupled joints: the pulley length relation and the gear
	// coordinate relation each own one row.
	const uint8 RolePulley = 10;
	const uint8 RoleGear = 11;

	// Groove, ratchet and generic rows. The generic joint uses one role per
	// degree of freedom so Publish can rebuild its per-axis accumulators.
	const uint8 RoleGroovePerp = 12;
	const uint8 RoleGrooveAxial = 13;
	const uint8 RoleRatchet = 14;
	const uint8 RoleGenericX = 15;
	const uint8 RoleGenericY = 16;
	const uint8 RoleGenericAngular = 17;

	// Box2D's b2_maxAngularCorrection (8 degrees), used by the Motor joint's
	// angular velocity bias so a large pose error cannot inject a huge velocity.
	const float MaxMotorAngularCorrection = 0.13962634f;

	const uint8 MouseRowX = 0;
	const uint8 MouseRowY = 1;

	private List<ConstraintRow> rows = new .() ~ delete _;
	private List<JointRowInfo> rowInfos = new .() ~ delete _;

	// Per joint slot: first row index and row count of the current tick (-1 / 0
	// when the joint produced no rows, e.g. a slack rope).
	private List<int> rowStarts = new .() ~ delete _;
	private List<int> rowCounts = new .() ~ delete _;

	private List<int> assemblyOrder = new .() ~ delete _;

	// Non-owning references captured by Assemble(); the solve callbacks run on
	// worker threads and only read from them.
	private JointStorage joints;
	private BodyStorage storage;

	public int RowCount => rows.Count;

	public int GetRowStart(int jointIndex)
	{
		if (jointIndex < 0 || jointIndex >= rowStarts.Count)
			return -1;
		return rowStarts[jointIndex];
	}

	public int GetRowCount(int jointIndex)
	{
		if (jointIndex < 0 || jointIndex >= rowCounts.Count)
			return 0;
		return rowCounts[jointIndex];
	}

	// Body slots of a joint's first row. The coloring pass uses these instead of
	// the meta bodies so a Gear joint (whose row can weigh four bodies) blocks
	// every body it actually writes. Returns false when the joint produced no
	// rows this tick.
	public bool TryGetRowBodySlots(int jointIndex, out int indexA, out int indexB, out int indexC, out int indexD)
	{
		indexA = -1;
		indexB = -1;
		indexC = -1;
		indexD = -1;

		if (jointIndex < 0 || jointIndex >= rowStarts.Count)
			return false;

		int start = rowStarts[jointIndex];
		if (start < 0 || start >= rows.Count)
			return false;

		ConstraintRow row = rows[start];
		indexA = row.indexA;
		indexB = row.indexB;
		indexC = row.indexC;
		indexD = row.indexD;
		return true;
	}

	// Clears last tick's rows and rebuilds them from the active, enabled joints.
	public void Assemble(BodyStorage storage, JointStorage joints, float deltaTime)
	{
		this.storage = storage;
		this.joints = joints;

		rows.Clear();
		rowInfos.Clear();
		assemblyOrder.Clear();

		rowStarts.Resize(joints.metas.Count);
		rowCounts.Resize(joints.metas.Count);
		for (int i = 0; i < joints.metas.Count; i++)
		{
			rowStarts[i] = -1;
			rowCounts[i] = 0;
		}

		for (int i = 0; i < joints.metas.Count; i++)
		{
			JointMeta meta = joints.metas[i];
			if (!meta.active || !meta.flags.HasFlag(.Enabled))
				continue;
			if (meta.type == .None)
				continue;
			assemblyOrder.Add(i);
		}

		// Deterministic (uint8)type, jointIndex order.
		for (int i = 1; i < assemblyOrder.Count; i++)
		{
			int value = assemblyOrder[i];
			int j = i - 1;
			while (j >= 0 && CompareJoints(joints.metas[assemblyOrder[j]], joints.metas[value]) > 0)
			{
				assemblyOrder[j + 1] = assemblyOrder[j];
				j--;
			}
			assemblyOrder[j + 1] = value;
		}

		for (int i = 0; i < assemblyOrder.Count; i++)
		{
			int jointIndex = assemblyOrder[i];
			rowStarts[jointIndex] = rows.Count;
			AssembleJoint(jointIndex, deltaTime);
			rowCounts[jointIndex] = rows.Count - rowStarts[jointIndex];
		}
	}

	private static int CompareJoints(JointMeta lhs, JointMeta rhs)
	{
		if ((uint8)lhs.type < (uint8)rhs.type)
			return -1;
		if ((uint8)lhs.type > (uint8)rhs.type)
			return 1;
		return 0;
	}

	private void AssembleJoint(int jointIndex, float deltaTime)
	{
		JointMeta meta = joints.metas[jointIndex];
		switch (meta.type)
		{
		case .Distance:
			AssembleDistance(jointIndex, meta, deltaTime);
		case .Revolute:
			AssembleRevolute(jointIndex, meta, deltaTime);
		case .Prismatic:
			AssemblePrismatic(jointIndex, meta, deltaTime);
		case .Wheel:
			AssembleWheel(jointIndex, meta, deltaTime);
		case .Mouse:
			AssembleMouse(jointIndex, meta, deltaTime);
		case .DampedRotarySpring:
			AssembleDampedRotarySpring(jointIndex, meta, deltaTime);
		case .RotaryLimit:
			AssembleRotaryLimit(jointIndex, meta, deltaTime);
		case .SimpleMotor:
			AssembleSimpleMotor(jointIndex, meta, deltaTime);
		case .Weld:
			AssembleWeld(jointIndex, meta, deltaTime);
		case .Friction:
			AssembleFriction(jointIndex, meta, deltaTime);
		case .Motor:
			AssembleMotor(jointIndex, meta, deltaTime);
		case .Pulley:
			AssemblePulley(jointIndex, meta, deltaTime);
		case .Gear:
			AssembleGear(jointIndex, meta, deltaTime);
		case .Groove:
			AssembleGroove(jointIndex, meta, deltaTime);
		case .Ratchet:
			AssembleRatchet(jointIndex, meta, deltaTime);
		case .Generic:
			AssembleGeneric(jointIndex, meta, deltaTime);
		default:
			break;
		}
	}

	// Local transform snapshot shared by the Groove and Generic assemblers. It is
	// a stack value, so two blocks running on different workers never share it.
	private struct JointFrame
	{
		public int indexA;
		public int indexB;
		public bool hasBodyB;

		public Vector2D positionA;
		public Vector2D positionB;
		public Vector2D worldA;
		public Vector2D worldB;
		public Vector2D rA;
		public Vector2D rB;
		public Vector2D d;

		public float rotationA;
		public float rotationB;
		public float invMassA;
		public float invMassB;
		public float invInertiaA;
		public float invInertiaB;
	}

	// Box2D soft-constraint coefficients shared by every spring-style row: the
	// natural frequency in radians (omega = 2*pi*f), the damping and spring terms
	// scaled by the row's inverse mass, and the resulting gamma/bias. Adding gamma
	// to the row's inverse K softens it exactly as Box2D's b2Softness does.
	private static void ComputeSoftRow(float deltaTime, float inverseK, float frequency, float dampingRatio, float error, out float gamma, out float bias)
	{
		float omega = PhysicsMath.TwoPi * frequency;
		float invK = 1.0f / inverseK;
		float dampingTerm = 2.0f * invK * dampingRatio * omega;
		float springTerm = invK * omega * omega;
		float gammaDenominator = deltaTime * (dampingTerm + deltaTime * springTerm);
		gamma = gammaDenominator != 0.0f ? 1.0f / gammaDenominator : 0.0f;
		bias = error * deltaTime * springTerm * gamma;
	}

	// Appends one row plus its bookkeeping. Keeping this in one place guarantees
	// rows and rowInfos stay index-aligned for the position pass and publish.
	private void AddRow(ConstraintRow row, int jointIndex, uint8 role, float target, bool positionSolve)
	{
		rows.Add(row);
		JointRowInfo info = .();
		info.jointIndex = jointIndex;
		info.mode = role;
		info.target = target;
		info.positionSolve = positionSolve;
		rowInfos.Add(info);
	}

	// Distance / Rope / Spring assembly: one linear row along the anchor axis.
	// Rigid joints solve the length error in NGS; rope rows are clamped so they
	// can only pull at maxLength or push at minLength; spring rows are soft and
	// skip NGS entirely.
	private void AssembleDistance(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.distanceJoints.Count)
			return;

		var joint = ref joints.distanceJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.impulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		Vector2D positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		Vector2D worldA = positionA + joint.localAnchorA.Rotate(rotationA);

		Vector2D worldB;
		if (hasBodyB)
			worldB = storage.positions[indexB] + joint.localAnchorB.Rotate(storage.rotations[indexB]);
		else
			worldB = joint.worldAnchorB;

		Vector2D delta = worldB - worldA;
		float length = delta.Length;
		Vector2D axis = length > Epsilon ? delta / length : .(0.0f, 1.0f);

		bool forceSpring = meta.flags.HasFlag(.UseSpring) && meta.flags.HasFlag(.ForceBased);
		if (forceSpring && joint.stiffness <= 0.0f && joint.damping <= 0.0f)
		{
			joint.impulse = 0.0f;
			return;
		}
		bool soft = forceSpring || (meta.flags.HasFlag(.UseSpring) && joint.frequency > 0.0f);

		uint8 mode;
		float target;
		float lower = -float.MaxValue;
		float upper = float.MaxValue;
		bool positionSolve = true;

		if (soft)
		{
			mode = 3;
			target = joint.restLength;
			positionSolve = false;
		}
		else if (joint.maxLength - joint.minLength <= Epsilon)
		{
			// Rigid distance joint: exact equality at the rest length.
			mode = 0;
			target = joint.maxLength;
		}
		else if (length > joint.maxLength + PhysicsSettings.JointLinearSlop)
		{
			// Rope taut: pull only.
			mode = 1;
			target = joint.maxLength;
			upper = 0.0f;
		}
		else if (length < joint.minLength - PhysicsSettings.JointLinearSlop)
		{
			// Below the lower bound: push only.
			mode = 2;
			target = joint.minLength;
			lower = 0.0f;
		}
		else
		{
			// Slack rope: no constraint this tick.
			joint.impulse = 0.0f;
			return;
		}

		Vector2D rA = worldA - positionA;
		Vector2D rB = hasBodyB ? worldB - storage.positions[indexB] : .Zero;

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		float angularA = -Vector2D.Cross(rA, axis);
		float angularB = hasBodyB ? Vector2D.Cross(rB, axis) : 0.0f;

		float inverseK = invMassA + invMassB
			+ invInertiaA * angularA * angularA
			+ invInertiaB * angularB * angularB;
		if (inverseK <= Epsilon)
		{
			joint.impulse = 0.0f;
			return;
		}

		float bias = 0.0f;
		float gamma = 0.0f;
		if (soft)
		{
			if (forceSpring)
				ComputeStiffnessRow(deltaTime, joint.stiffness, joint.damping, length - target, out gamma, out bias);
			else
				ComputeSoftRow(deltaTime, inverseK, joint.frequency, joint.dampingRatio, length - target, out gamma, out bias);
			inverseK += gamma;
		}

		ConstraintRow row = ConstraintRow.New();
		row.indexA = indexA;
		row.indexB = hasBodyB ? indexB : -1;
		row.linearA = -axis;
		row.linearB = axis;
		row.angularA = angularA;
		row.angularB = angularB;
		row.effectiveMass = 1.0f / inverseK;
		row.bias = bias;
		row.gamma = gamma;
		row.lowerImpulse = lower;
		row.upperImpulse = upper;
		row.accumulatedImpulse = Math.Clamp(joint.impulse, lower, upper);

		JointRowInfo info = .();
		info.jointIndex = jointIndex;
		info.mode = mode;
		info.target = target;
		info.positionSolve = positionSolve;

		rows.Add(row);
		rowInfos.Add(info);
	}

	// Revolute assembly: two point rows keeping the anchors coincident, an
	// optional active-set angle-limit row, and an optional motor row capped by
	// maxMotorTorque * dt. The limit row is selected from the current angle with
	// an angular-slop margin to avoid chattering at a bound; soft limits use a
	// spring bias/gamma and skip NGS.
	private void AssembleRevolute(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.revoluteJoints.Count)
			return;

		var joint = ref joints.revoluteJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.pointImpulse = .Zero;
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
			joint.motorImpulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		Vector2D positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		Vector2D worldA = positionA + joint.localAnchorA.Rotate(rotationA);

		Vector2D positionB = .Zero;
		float rotationB = 0.0f;
		Vector2D worldB;
		if (hasBodyB)
		{
			positionB = storage.positions[indexB];
			rotationB = storage.rotations[indexB];
			worldB = positionB + joint.localAnchorB.Rotate(rotationB);
		}
		else
			worldB = joint.worldAnchorB;

		Vector2D rA = worldA - positionA;
		Vector2D rB = hasBodyB ? worldB - positionB : .Zero;

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		float k11 = invMassA + invMassB + invInertiaA * rA.y * rA.y + invInertiaB * rB.y * rB.y;
		float k22 = invMassA + invMassB + invInertiaA * rA.x * rA.x + invInertiaB * rB.x * rB.x;

		// Point row X.
		ConstraintRow rowX = ConstraintRow.New();
		rowX.indexA = indexA;
		rowX.indexB = hasBodyB ? indexB : -1;
		rowX.linearA = .(-1.0f, 0.0f);
		rowX.linearB = .(1.0f, 0.0f);
		rowX.angularA = rA.y;
		rowX.angularB = -rB.y;
		rowX.effectiveMass = k11 > Epsilon ? 1.0f / k11 : 0.0f;
		rowX.lowerImpulse = -float.MaxValue;
		rowX.upperImpulse = float.MaxValue;
		rowX.accumulatedImpulse = rowX.effectiveMass > 0.0f ? joint.pointImpulse.x : 0.0f;
		AddRow(rowX, jointIndex, RolePointX, 0.0f, true);

		// Point row Y.
		ConstraintRow rowY = ConstraintRow.New();
		rowY.indexA = indexA;
		rowY.indexB = hasBodyB ? indexB : -1;
		rowY.linearA = .(0.0f, -1.0f);
		rowY.linearB = .(0.0f, 1.0f);
		rowY.angularA = -rA.x;
		rowY.angularB = rB.x;
		rowY.effectiveMass = k22 > Epsilon ? 1.0f / k22 : 0.0f;
		rowY.lowerImpulse = -float.MaxValue;
		rowY.upperImpulse = float.MaxValue;
		rowY.accumulatedImpulse = rowY.effectiveMass > 0.0f ? joint.pointImpulse.y : 0.0f;
		AddRow(rowY, jointIndex, RolePointY, 0.0f, true);

		float angularMass = invInertiaA + invInertiaB;
		float angle = hasBodyB
			? rotationB - rotationA - joint.referenceAngle
			: rotationA - joint.referenceAngle;

		bool useLimit = meta.flags.HasFlag(.EnableLimit);
		bool softLimit = joint.frequency > 0.0f;

		if (useLimit && angularMass > Epsilon)
		{
			float slop = PhysicsSettings.JointAngularSlop;
			bool isLower = softLimit
				? angle < joint.lowerAngle
				: angle <= joint.lowerAngle + slop;
			bool isUpper = !isLower && (softLimit
				? angle > joint.upperAngle
				: angle >= joint.upperAngle - slop);

			if (isLower || isUpper)
			{
				float target = isLower ? joint.lowerAngle : joint.upperAngle;
				float c = angle - target;
				float inverseK = angularMass;
				float bias = 0.0f;
				float gamma = 0.0f;

				if (softLimit)
				{
					ComputeSoftRow(deltaTime, inverseK, joint.frequency, joint.dampingRatio, c, out gamma, out bias);
					inverseK += gamma;
				}

				ConstraintRow row = ConstraintRow.New();
				row.indexA = indexA;
				row.indexB = hasBodyB ? indexB : -1;
				row.angularA = hasBodyB ? -1.0f : 1.0f;
				row.angularB = hasBodyB ? 1.0f : 0.0f;
				row.effectiveMass = 1.0f / inverseK;
				row.bias = bias;
				row.gamma = gamma;
				row.lowerImpulse = isLower ? 0.0f : -float.MaxValue;
				row.upperImpulse = isLower ? float.MaxValue : 0.0f;

				float accumulated = isLower ? joint.lowerImpulse : joint.upperImpulse;
				row.accumulatedImpulse = Math.Clamp(accumulated, row.lowerImpulse, row.upperImpulse);

				AddRow(row, jointIndex, isLower ? RoleLimitLower : RoleLimitUpper, target, !softLimit);
			}
			else
			{
				joint.lowerImpulse = 0.0f;
				joint.upperImpulse = 0.0f;
			}
		}
		else
		{
			// Disabled limits must not warm-start stale impulses when re-enabled.
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
		}

		bool forceMotor = meta.flags.HasFlag(.ForceBased);
		bool useMotor = meta.flags.HasFlag(.EnableMotor) && joint.maxMotorTorque > 0.0f
			&& (!forceMotor || joint.motorStiffness > 0.0f || joint.motorDamping > 0.0f);
		if (useMotor && angularMass > Epsilon)
		{
			float maxImpulse = joint.maxMotorTorque * deltaTime;
			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.angularA = hasBodyB ? -1.0f : 1.0f;
			row.angularB = hasBodyB ? 1.0f : 0.0f;
			row.effectiveMass = 1.0f / angularMass;
			row.bias = -joint.motorSpeed;
			if (forceMotor)
			{
				float gamma;
				float bias;
				ComputeStiffnessRow(deltaTime, joint.motorStiffness, joint.motorDamping, angle - joint.motorTarget, out gamma, out bias);
				row.gamma = gamma;
				row.bias = bias - gamma * deltaTime * joint.motorDamping * joint.motorSpeed;
				row.effectiveMass = 1.0f / (angularMass + gamma);
			}
			row.lowerImpulse = -maxImpulse;
			row.upperImpulse = maxImpulse;
			row.accumulatedImpulse = Math.Clamp(joint.motorImpulse, -maxImpulse, maxImpulse);
			AddRow(row, jointIndex, RoleMotor, joint.motorSpeed, false);
		}
		else
			joint.motorImpulse = 0.0f;
	}

	// Prismatic assembly: one perpendicular row keeps the anchors on the axis,
	// one angular row holds the relative angle, an optional active-set limit row
	// clamps the translation, and an optional motor row drives the translation
	// capped by maxMotorForce * dt. The slider axis is a body-A-local direction
	// rotated into the world, so a rotating body A carries its axis with it.
	private void AssemblePrismatic(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.prismaticJoints.Count)
			return;

		var joint = ref joints.prismaticJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.perpImpulse = 0.0f;
			joint.angularImpulse = 0.0f;
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
			joint.motorImpulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		Vector2D positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		Vector2D worldA = positionA + joint.localAnchorA.Rotate(rotationA);

		Vector2D positionB = .Zero;
		float rotationB = 0.0f;
		Vector2D worldB;
		if (hasBodyB)
		{
			positionB = storage.positions[indexB];
			rotationB = storage.rotations[indexB];
			worldB = positionB + joint.localAnchorB.Rotate(rotationB);
		}
		else
			worldB = joint.worldAnchorB;

		Vector2D rA = worldA - positionA;
		Vector2D rB = hasBodyB ? worldB - positionB : .Zero;
		Vector2D d = worldB - worldA;

		Vector2D axis = joint.localAxisA.Rotate(rotationA);
		Vector2D perp = .(axis.y, -axis.x);

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		// Perpendicular row: the anchors may not separate across the axis.
		float s1 = Vector2D.Cross(d + rA, perp);
		float s2 = hasBodyB ? Vector2D.Cross(rB, perp) : 0.0f;
		float perpInverseK = invMassA + invMassB + invInertiaA * s1 * s1 + invInertiaB * s2 * s2;
		if (perpInverseK > Epsilon)
		{
			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.linearA = -perp;
			row.linearB = perp;
			row.angularA = -s1;
			row.angularB = s2;
			row.effectiveMass = 1.0f / perpInverseK;
			row.lowerImpulse = -float.MaxValue;
			row.upperImpulse = float.MaxValue;
			row.accumulatedImpulse = joint.perpImpulse;
			AddRow(row, jointIndex, RolePrismaticPerp, 0.0f, true);
		}
		else
			joint.perpImpulse = 0.0f;

		// Angular row: the relative angle is held at referenceAngle. A world
		// anchored slider instead holds body A's absolute rotation.
		float angularMass = invInertiaA + invInertiaB;
		if (angularMass > Epsilon)
		{
			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.angularA = hasBodyB ? -1.0f : 1.0f;
			row.angularB = hasBodyB ? 1.0f : 0.0f;
			row.effectiveMass = 1.0f / angularMass;
			row.lowerImpulse = -float.MaxValue;
			row.upperImpulse = float.MaxValue;
			row.accumulatedImpulse = joint.angularImpulse;
			AddRow(row, jointIndex, RolePrismaticAngular, joint.referenceAngle, true);
		}
		else
			joint.angularImpulse = 0.0f;

		// Axial jacobian shared by the limit and motor rows.
		float a1 = Vector2D.Cross(d + rA, axis);
		float a2 = hasBodyB ? Vector2D.Cross(rB, axis) : 0.0f;
		float axialInverseK = invMassA + invMassB + invInertiaA * a1 * a1 + invInertiaB * a2 * a2;

		float translation = Vector2D.Dot(axis, d);
		bool useLimit = meta.flags.HasFlag(.EnableLimit);

		if (useLimit && axialInverseK > Epsilon)
		{
			float slop = PhysicsSettings.JointLinearSlop;
			bool isLower = translation <= joint.lowerTranslation + slop;
			bool isUpper = !isLower && translation >= joint.upperTranslation - slop;

			if (isLower || isUpper)
			{
				float target = isLower ? joint.lowerTranslation : joint.upperTranslation;
				ConstraintRow row = ConstraintRow.New();
				row.indexA = indexA;
				row.indexB = hasBodyB ? indexB : -1;
				row.linearA = -axis;
				row.linearB = axis;
				row.angularA = -a1;
				row.angularB = a2;
				row.effectiveMass = 1.0f / axialInverseK;
				row.lowerImpulse = isLower ? 0.0f : -float.MaxValue;
				row.upperImpulse = isLower ? float.MaxValue : 0.0f;

				float accumulated = isLower ? joint.lowerImpulse : joint.upperImpulse;
				row.accumulatedImpulse = Math.Clamp(accumulated, row.lowerImpulse, row.upperImpulse);
				AddRow(row, jointIndex, isLower ? RoleLimitLower : RoleLimitUpper, target, true);
			}
			else
			{
				joint.lowerImpulse = 0.0f;
				joint.upperImpulse = 0.0f;
			}
		}
		else
		{
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
		}

		bool forceMotor = meta.flags.HasFlag(.ForceBased);
		bool useMotor = meta.flags.HasFlag(.EnableMotor) && joint.maxMotorForce > 0.0f
			&& (!forceMotor || joint.motorStiffness > 0.0f || joint.motorDamping > 0.0f);
		if (useMotor && axialInverseK > Epsilon)
		{
			float maxImpulse = joint.maxMotorForce * deltaTime;
			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.linearA = -axis;
			row.linearB = axis;
			row.angularA = -a1;
			row.angularB = a2;
			row.effectiveMass = 1.0f / axialInverseK;
			row.bias = -joint.motorSpeed;
			if (forceMotor)
			{
				float gamma;
				float bias;
				ComputeStiffnessRow(deltaTime, joint.motorStiffness, joint.motorDamping, translation - joint.motorTarget, out gamma, out bias);
				row.gamma = gamma;
				row.bias = bias - gamma * deltaTime * joint.motorDamping * joint.motorSpeed;
				row.effectiveMass = 1.0f / (axialInverseK + gamma);
			}
			row.lowerImpulse = -maxImpulse;
			row.upperImpulse = maxImpulse;
			row.accumulatedImpulse = Math.Clamp(joint.motorImpulse, -maxImpulse, maxImpulse);
			AddRow(row, jointIndex, RoleMotor, joint.motorSpeed, false);
		}
		else
			joint.motorImpulse = 0.0f;
	}

	// Wheel assembly: one perpendicular row locks the wheel to its axle, one soft
	// spring row along the axis is the suspension (rest translation 0), and one
	// motor row drives the relative angular velocity capped by maxMotorTorque *
	// dt. A zero suspension frequency turns the axial row into a rigid equality.
	private void AssembleWheel(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.wheelJoints.Count)
			return;

		var joint = ref joints.wheelJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.perpImpulse = 0.0f;
			joint.springImpulse = 0.0f;
			joint.motorImpulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		Vector2D positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		Vector2D worldA = positionA + joint.localAnchorA.Rotate(rotationA);

		Vector2D positionB = .Zero;
		float rotationB = 0.0f;
		Vector2D worldB;
		if (hasBodyB)
		{
			positionB = storage.positions[indexB];
			rotationB = storage.rotations[indexB];
			worldB = positionB + joint.localAnchorB.Rotate(rotationB);
		}
		else
			worldB = joint.worldAnchorB;

		Vector2D rA = worldA - positionA;
		Vector2D rB = hasBodyB ? worldB - positionB : .Zero;
		Vector2D d = worldB - worldA;

		Vector2D axis = joint.localAxisA.Rotate(rotationA);
		Vector2D perp = .(axis.y, -axis.x);

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		// Perpendicular row: the wheel may not leave its axle sideways.
		float sAy = Vector2D.Cross(d + rA, perp);
		float sBy = hasBodyB ? Vector2D.Cross(rB, perp) : 0.0f;
		float perpInverseK = invMassA + invMassB + invInertiaA * sAy * sAy + invInertiaB * sBy * sBy;
		if (perpInverseK > Epsilon)
		{
			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.linearA = -perp;
			row.linearB = perp;
			row.angularA = -sAy;
			row.angularB = sBy;
			row.effectiveMass = 1.0f / perpInverseK;
			row.lowerImpulse = -float.MaxValue;
			row.upperImpulse = float.MaxValue;
			row.accumulatedImpulse = joint.perpImpulse;
			AddRow(row, jointIndex, RoleWheelPerp, 0.0f, true);
		}
		else
			joint.perpImpulse = 0.0f;

		// Suspension row along the axle. The measured error is the current
		// anchor separation projected onto the axis, so the rest position is
		// anchor coincidence.
		float sAx = Vector2D.Cross(d + rA, axis);
		float sBx = hasBodyB ? Vector2D.Cross(rB, axis) : 0.0f;
		float springInverseK = invMassA + invMassB + invInertiaA * sAx * sAx + invInertiaB * sBx * sBx;

		if (springInverseK > Epsilon)
		{
			float gamma = 0.0f;
			float bias = 0.0f;
			bool soft = joint.frequency > 0.0f;
			if (soft)
			{
				ComputeSoftRow(deltaTime, springInverseK, joint.frequency, joint.dampingRatio, Vector2D.Dot(axis, d), out gamma, out bias);
				springInverseK += gamma;
			}

			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.linearA = -axis;
			row.linearB = axis;
			row.angularA = -sAx;
			row.angularB = sBx;
			row.effectiveMass = 1.0f / springInverseK;
			row.bias = bias;
			row.gamma = gamma;
			row.lowerImpulse = -float.MaxValue;
			row.upperImpulse = float.MaxValue;
			row.accumulatedImpulse = joint.springImpulse;
			AddRow(row, jointIndex, RoleSpring, 0.0f, !soft);
		}
		else
			joint.springImpulse = 0.0f;

		// Motor row: relative angular velocity driven to motorSpeed.
		float angularMass = invInertiaA + invInertiaB;
		bool useMotor = meta.flags.HasFlag(.EnableMotor) && joint.maxMotorTorque > 0.0f;
		if (useMotor && angularMass > Epsilon)
		{
			float maxImpulse = joint.maxMotorTorque * deltaTime;
			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.angularA = hasBodyB ? -1.0f : 1.0f;
			row.angularB = hasBodyB ? 1.0f : 0.0f;
			row.effectiveMass = 1.0f / angularMass;
			row.bias = -joint.motorSpeed;
			row.lowerImpulse = -maxImpulse;
			row.upperImpulse = maxImpulse;
			row.accumulatedImpulse = Math.Clamp(joint.motorImpulse, -maxImpulse, maxImpulse);
			AddRow(row, jointIndex, RoleMotor, joint.motorSpeed, false);
		}
		else
			joint.motorImpulse = 0.0f;
	}

	// Mouse assembly: two independent soft rows pulling the body-local anchor to
	// the world target. Each row is force-capped at maxForce * dt and skipped by
	// NGS; the spring frequency/damping produce the Box2D-style gamma/bias.
	private void AssembleMouse(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.mouseJoints.Count)
			return;

		var joint = ref joints.mouseJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.pointImpulse = .Zero;
			return;
		}

		Vector2D positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		Vector2D worldA = positionA + joint.localAnchorA.Rotate(rotationA);
		Vector2D rA = worldA - positionA;

		Vector2D delta = joint.target - worldA;
		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float maxImpulse = joint.maxForce * deltaTime;

		AssembleMouseAxis(jointIndex, indexA, rA, delta, .(1.0f, 0.0f), invMassA, invInertiaA, ref joint, deltaTime, maxImpulse, MouseRowX);
		AssembleMouseAxis(jointIndex, indexA, rA, delta, .(0.0f, 1.0f), invMassA, invInertiaA, ref joint, deltaTime, maxImpulse, MouseRowY);
	}

	private void AssembleMouseAxis(int jointIndex, int indexA, Vector2D rA, Vector2D delta, Vector2D axis, float invMassA, float invInertiaA, ref MouseJoint joint, float deltaTime, float maxImpulse, uint8 role)
	{
		float angularA = -Vector2D.Cross(rA, axis);
		float inverseK = invMassA + invInertiaA * angularA * angularA;
		if (inverseK <= Epsilon)
			return;

		float gamma;
		float bias;
		ComputeSoftRow(deltaTime, inverseK, joint.frequency, joint.dampingRatio, Vector2D.Dot(delta, axis), out gamma, out bias);
		inverseK += gamma;

		ConstraintRow row = ConstraintRow.New();
		row.indexA = indexA;
		row.indexB = -1;
		row.linearA = -axis;
		row.angularA = angularA;
		row.effectiveMass = 1.0f / inverseK;
		row.bias = bias;
		row.gamma = gamma;
		row.lowerImpulse = -maxImpulse;
		row.upperImpulse = maxImpulse;
		float accumulated = role == MouseRowX ? joint.pointImpulse.x : joint.pointImpulse.y;
		row.accumulatedImpulse = Math.Clamp(accumulated, row.lowerImpulse, row.upperImpulse);
		AddRow(row, jointIndex, role, 0.0f, false);
	}

	// DampedRotarySpring assembly: one soft angular row whose error is the
	// relative angle displacement past restAngle. The row drives relative angular
	// velocity and is skipped by NGS; Box2D's gamma/bias give the requested
	// frequency and damping ratio.
	private void AssembleDampedRotarySpring(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.auxJoints.Count)
			return;

		var joint = ref joints.auxJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.springImpulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		float angularMass = storage.invInertias[indexA]
			+ (hasBodyB ? storage.invInertias[indexB] : 0.0f);
		if (joint.frequency <= 0.0f || angularMass <= Epsilon)
		{
			joint.springImpulse = 0.0f;
			return;
		}

		float relativeAngle = hasBodyB
			? storage.rotations[indexB] - storage.rotations[indexA]
			: storage.rotations[indexA];
		float error = relativeAngle - joint.referenceAngle - joint.restAngle;

		float inverseK = angularMass;
		float gamma;
		float bias;
		ComputeSoftRow(deltaTime, inverseK, joint.frequency, joint.dampingRatio, error, out gamma, out bias);
		inverseK += gamma;

		ConstraintRow row = ConstraintRow.New();
		row.indexA = indexA;
		row.indexB = hasBodyB ? indexB : -1;
		row.angularA = hasBodyB ? -1.0f : 1.0f;
		row.angularB = hasBodyB ? 1.0f : 0.0f;
		row.effectiveMass = 1.0f / inverseK;
		row.bias = bias;
		row.gamma = gamma;
		row.lowerImpulse = -float.MaxValue;
		row.upperImpulse = float.MaxValue;
		row.accumulatedImpulse = joint.springImpulse;
		AddRow(row, jointIndex, RoleSpring, joint.restAngle, false);
	}

	// RotaryLimit assembly: one hard angular row selected from the current
	// relative angle, with an angular-slop active set so the bound does not
	// chatter. There is no anchor row; NGS corrects the angle when the row is
	// active.
	private void AssembleRotaryLimit(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.auxJoints.Count)
			return;

		var joint = ref joints.auxJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		float angularMass = storage.invInertias[indexA]
			+ (hasBodyB ? storage.invInertias[indexB] : 0.0f);
		if (!meta.flags.HasFlag(.EnableLimit) || angularMass <= Epsilon)
		{
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
			return;
		}

		float relativeAngle = hasBodyB
			? storage.rotations[indexB] - storage.rotations[indexA]
			: storage.rotations[indexA];
		float angle = relativeAngle - joint.referenceAngle;

		float slop = PhysicsSettings.JointAngularSlop;
		bool isLower = angle <= joint.lowerAngle + slop;
		bool isUpper = !isLower && angle >= joint.upperAngle - slop;
		if (!isLower && !isUpper)
		{
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
			return;
		}

		float target = isLower ? joint.lowerAngle : joint.upperAngle;
		ConstraintRow row = ConstraintRow.New();
		row.indexA = indexA;
		row.indexB = hasBodyB ? indexB : -1;
		row.angularA = hasBodyB ? -1.0f : 1.0f;
		row.angularB = hasBodyB ? 1.0f : 0.0f;
		row.effectiveMass = 1.0f / angularMass;
		row.lowerImpulse = isLower ? 0.0f : -float.MaxValue;
		row.upperImpulse = isLower ? float.MaxValue : 0.0f;

		float accumulated = isLower ? joint.lowerImpulse : joint.upperImpulse;
		row.accumulatedImpulse = Math.Clamp(accumulated, row.lowerImpulse, row.upperImpulse);

		AddRow(row, jointIndex, isLower ? RoleLimitLower : RoleLimitUpper, target, true);
	}

	// SimpleMotor assembly: one angular row driving the relative angular
	// velocity to motorSpeed. The per-tick impulse is capped at
	// maxMotorTorque * dt, so the motor can never exceed its torque budget.
	private void AssembleSimpleMotor(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.auxJoints.Count)
			return;

		var joint = ref joints.auxJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.motorImpulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		float angularMass = storage.invInertias[indexA]
			+ (hasBodyB ? storage.invInertias[indexB] : 0.0f);
		if (!meta.flags.HasFlag(.EnableMotor) || joint.maxMotorTorque <= 0.0f || angularMass <= Epsilon)
		{
			joint.motorImpulse = 0.0f;
			return;
		}

		float maxImpulse = joint.maxMotorTorque * deltaTime;
		ConstraintRow row = ConstraintRow.New();
		row.indexA = indexA;
		row.indexB = hasBodyB ? indexB : -1;
		row.angularA = hasBodyB ? -1.0f : 1.0f;
		row.angularB = hasBodyB ? 1.0f : 0.0f;
		row.effectiveMass = 1.0f / angularMass;
		row.bias = -joint.motorSpeed;
		row.lowerImpulse = -maxImpulse;
		row.upperImpulse = maxImpulse;
		row.accumulatedImpulse = Math.Clamp(joint.motorImpulse, -maxImpulse, maxImpulse);
		AddRow(row, jointIndex, RoleMotor, joint.motorSpeed, false);
	}

	// Direct spring/damper softness for the weld rows: stiffness k (N/m for a
	// linear row, N m/rad for the angular row) and damping c (N s/m, N m s/rad).
	// This is ComputeSoftRow with the physical spring and damper substituted for
	// (frequency, dampingRatio): gamma = 1 / (dt * (c + dt * k)) and
	// bias = error * dt * k * gamma, which has exactly the units the row solve
	// expects.
	private static void ComputeStiffnessRow(float deltaTime, float stiffness, float damping, float error, out float gamma, out float bias)
	{
		float denominator = deltaTime * (damping + deltaTime * stiffness);
		gamma = denominator != 0.0f ? 1.0f / denominator : 0.0f;
		bias = error * deltaTime * stiffness * gamma;
	}

	// Weld assembly: two point rows make the anchors coincident and one angular
	// row holds referenceAngle. A positive stiffness/damping pair turns all three
	// rows into soft spring rows that skip NGS; stiffness 0 keeps the weld rigid
	// and NGS removes the remaining pose error. A world-anchored weld holds body
	// A's absolute rotation at referenceAngle.
	private void AssembleWeld(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.weldJoints.Count)
			return;

		var joint = ref joints.weldJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.pointImpulse = .Zero;
			joint.angularImpulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		Vector2D positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		Vector2D worldA = positionA + joint.localAnchorA.Rotate(rotationA);

		Vector2D positionB = .Zero;
		float rotationB = 0.0f;
		Vector2D worldB;
		if (hasBodyB)
		{
			positionB = storage.positions[indexB];
			rotationB = storage.rotations[indexB];
			worldB = positionB + joint.localAnchorB.Rotate(rotationB);
		}
		else
			worldB = joint.worldAnchorB;

		Vector2D rA = worldA - positionA;
		Vector2D rB = hasBodyB ? worldB - positionB : .Zero;
		Vector2D separation = worldB - worldA;

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		bool soft = joint.stiffness > 0.0f;

		// Point row X.
		float k11 = invMassA + invMassB + invInertiaA * rA.y * rA.y + invInertiaB * rB.y * rB.y;
		if (k11 > Epsilon)
		{
			float gamma = 0.0f;
			float bias = 0.0f;
			float inverseK = k11;
			if (soft)
			{
				ComputeStiffnessRow(deltaTime, joint.stiffness, joint.damping, separation.x, out gamma, out bias);
				inverseK += gamma;
			}

			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.linearA = .(-1.0f, 0.0f);
			row.linearB = .(1.0f, 0.0f);
			row.angularA = rA.y;
			row.angularB = -rB.y;
			row.effectiveMass = 1.0f / inverseK;
			row.bias = bias;
			row.gamma = gamma;
			row.lowerImpulse = -float.MaxValue;
			row.upperImpulse = float.MaxValue;
			row.accumulatedImpulse = joint.pointImpulse.x;
			AddRow(row, jointIndex, RolePointX, 0.0f, !soft);
		}
		else
			joint.pointImpulse.x = 0.0f;

		// Point row Y.
		float k22 = invMassA + invMassB + invInertiaA * rA.x * rA.x + invInertiaB * rB.x * rB.x;
		if (k22 > Epsilon)
		{
			float gamma = 0.0f;
			float bias = 0.0f;
			float inverseK = k22;
			if (soft)
			{
				ComputeStiffnessRow(deltaTime, joint.stiffness, joint.damping, separation.y, out gamma, out bias);
				inverseK += gamma;
			}

			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.linearA = .(0.0f, -1.0f);
			row.linearB = .(0.0f, 1.0f);
			row.angularA = -rA.x;
			row.angularB = rB.x;
			row.effectiveMass = 1.0f / inverseK;
			row.bias = bias;
			row.gamma = gamma;
			row.lowerImpulse = -float.MaxValue;
			row.upperImpulse = float.MaxValue;
			row.accumulatedImpulse = joint.pointImpulse.y;
			AddRow(row, jointIndex, RolePointY, 0.0f, !soft);
		}
		else
			joint.pointImpulse.y = 0.0f;

		// Angular row: the relative angle (or body A's absolute angle when world
		// anchored) is held at referenceAngle.
		float angularMass = invInertiaA + invInertiaB;
		float angle = hasBodyB
			? rotationB - rotationA - joint.referenceAngle
			: rotationA - joint.referenceAngle;
		if (angularMass > Epsilon)
		{
			float gamma = 0.0f;
			float bias = 0.0f;
			float inverseK = angularMass;
			if (soft)
			{
				ComputeStiffnessRow(deltaTime, joint.stiffness, joint.damping, angle, out gamma, out bias);
				inverseK += gamma;
			}

			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.angularA = hasBodyB ? -1.0f : 1.0f;
			row.angularB = hasBodyB ? 1.0f : 0.0f;
			row.effectiveMass = 1.0f / inverseK;
			row.bias = bias;
			row.gamma = gamma;
			row.lowerImpulse = -float.MaxValue;
			row.upperImpulse = float.MaxValue;
			row.accumulatedImpulse = joint.angularImpulse;
			AddRow(row, jointIndex, RoleAngular, joint.referenceAngle, !soft);
		}
		else
			joint.angularImpulse = 0.0f;
	}

	// Friction assembly: two linear rows drive the relative anchor velocity to
	// zero and one angular row drives the relative angular velocity to zero. Each
	// row is clamped per axis by maxForce * dt / maxTorque * dt and has no bias,
	// so the joint resists motion without fixing the pose (no NGS).
	private void AssembleFriction(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.frictionJoints.Count)
			return;

		var joint = ref joints.frictionJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.linearImpulse = .Zero;
			joint.angularImpulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		Vector2D positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		Vector2D worldA = positionA + joint.localAnchorA.Rotate(rotationA);

		Vector2D positionB = .Zero;
		Vector2D worldB;
		if (hasBodyB)
		{
			positionB = storage.positions[indexB];
			worldB = positionB + joint.localAnchorB.Rotate(storage.rotations[indexB]);
		}
		else
			worldB = joint.worldAnchorB;

		Vector2D rA = worldA - positionA;
		Vector2D rB = hasBodyB ? worldB - positionB : .Zero;

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		float maxLinearImpulse = joint.maxForce * deltaTime;
		if (maxLinearImpulse > 0.0f)
		{
			float k11 = invMassA + invMassB + invInertiaA * rA.y * rA.y + invInertiaB * rB.y * rB.y;
			if (k11 > Epsilon)
			{
				ConstraintRow row = ConstraintRow.New();
				row.indexA = indexA;
				row.indexB = hasBodyB ? indexB : -1;
				row.linearA = .(-1.0f, 0.0f);
				row.linearB = .(1.0f, 0.0f);
				row.angularA = rA.y;
				row.angularB = -rB.y;
				row.effectiveMass = 1.0f / k11;
				row.lowerImpulse = -maxLinearImpulse;
				row.upperImpulse = maxLinearImpulse;
				row.accumulatedImpulse = Math.Clamp(joint.linearImpulse.x, row.lowerImpulse, row.upperImpulse);
				AddRow(row, jointIndex, RolePointX, 0.0f, false);
			}
			else
				joint.linearImpulse.x = 0.0f;

			float k22 = invMassA + invMassB + invInertiaA * rA.x * rA.x + invInertiaB * rB.x * rB.x;
			if (k22 > Epsilon)
			{
				ConstraintRow row = ConstraintRow.New();
				row.indexA = indexA;
				row.indexB = hasBodyB ? indexB : -1;
				row.linearA = .(0.0f, -1.0f);
				row.linearB = .(0.0f, 1.0f);
				row.angularA = -rA.x;
				row.angularB = rB.x;
				row.effectiveMass = 1.0f / k22;
				row.lowerImpulse = -maxLinearImpulse;
				row.upperImpulse = maxLinearImpulse;
				row.accumulatedImpulse = Math.Clamp(joint.linearImpulse.y, row.lowerImpulse, row.upperImpulse);
				AddRow(row, jointIndex, RolePointY, 0.0f, false);
			}
			else
				joint.linearImpulse.y = 0.0f;
		}
		else
			joint.linearImpulse = .Zero;

		float maxAngularImpulse = joint.maxTorque * deltaTime;
		float angularMass = invInertiaA + invInertiaB;
		if (maxAngularImpulse > 0.0f && angularMass > Epsilon)
		{
			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.angularA = hasBodyB ? -1.0f : 1.0f;
			row.angularB = hasBodyB ? 1.0f : 0.0f;
			row.effectiveMass = 1.0f / angularMass;
			row.lowerImpulse = -maxAngularImpulse;
			row.upperImpulse = maxAngularImpulse;
			row.accumulatedImpulse = Math.Clamp(joint.angularImpulse, row.lowerImpulse, row.upperImpulse);
			AddRow(row, jointIndex, RoleAngular, 0.0f, false);
		}
		else
			joint.angularImpulse = 0.0f;
	}

	// Box2D-style Motor assembly: two linear rows drive body B's origin toward
	// body A's origin plus linearOffset (body A local space) and one angular row
	// drives the relative angle toward angularOffset. The pose error enters as a
	// correctionFactor-scaled velocity bias capped by Box2D's maximum linear and
	// angular correction, and every row is clamped by maxForce * dt per axis /
	// maxTorque * dt. There is no NGS.
	private void AssembleMotor(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.motorJoints.Count)
			return;

		var joint = ref joints.motorJoints[poolIndex];

		int indexA;
		int indexB = -1;
		if (!storage.TryGetIndex(meta.bodyA, out indexA) || !storage.TryGetIndex(meta.bodyB, out indexB))
		{
			joint.linearImpulse = .Zero;
			joint.angularImpulse = 0.0f;
			return;
		}

		Vector2D positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		Vector2D positionB = storage.positions[indexB];
		float rotationB = storage.rotations[indexB];

		// rA points from body A's origin to the target point of body B's origin,
		// so the linear error is the actual offset minus the requested one. The
		// angular terms of body B vanish because its anchor is its own origin.
		Vector2D rA = joint.linearOffset.Rotate(rotationA);
		Vector2D rB = .Zero;
		Vector2D error = positionB - positionA - rA;

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = storage.invMasses[indexB];
		float invInertiaB = storage.invInertias[indexB];

		float inverseDt = deltaTime > 0.0f ? 1.0f / deltaTime : 0.0f;
		float maxLinearImpulse = joint.maxForce * deltaTime;
		if (maxLinearImpulse > 0.0f)
		{
			float k11 = invMassA + invMassB + invInertiaA * rA.y * rA.y + invInertiaB * rB.y * rB.y;
			if (k11 > Epsilon)
			{
				float bias = Math.Clamp(joint.correctionFactor * error.x, -maxCorrection, maxCorrection) * inverseDt;

				ConstraintRow row = ConstraintRow.New();
				row.indexA = indexA;
				row.indexB = indexB;
				row.linearA = .(-1.0f, 0.0f);
				row.linearB = .(1.0f, 0.0f);
				row.angularA = rA.y;
				row.angularB = -rB.y;
				row.effectiveMass = 1.0f / k11;
				row.bias = bias;
				row.lowerImpulse = -maxLinearImpulse;
				row.upperImpulse = maxLinearImpulse;
				row.accumulatedImpulse = Math.Clamp(joint.linearImpulse.x, row.lowerImpulse, row.upperImpulse);
				AddRow(row, jointIndex, RolePointX, 0.0f, false);
			}
			else
				joint.linearImpulse.x = 0.0f;

			float k22 = invMassA + invMassB + invInertiaA * rA.x * rA.x + invInertiaB * rB.x * rB.x;
			if (k22 > Epsilon)
			{
				float bias = Math.Clamp(joint.correctionFactor * error.y, -maxCorrection, maxCorrection) * inverseDt;

				ConstraintRow row = ConstraintRow.New();
				row.indexA = indexA;
				row.indexB = indexB;
				row.linearA = .(0.0f, -1.0f);
				row.linearB = .(0.0f, 1.0f);
				row.angularA = -rA.x;
				row.angularB = rB.x;
				row.effectiveMass = 1.0f / k22;
				row.bias = bias;
				row.lowerImpulse = -maxLinearImpulse;
				row.upperImpulse = maxLinearImpulse;
				row.accumulatedImpulse = Math.Clamp(joint.linearImpulse.y, row.lowerImpulse, row.upperImpulse);
				AddRow(row, jointIndex, RolePointY, 0.0f, false);
			}
			else
				joint.linearImpulse.y = 0.0f;
		}
		else
			joint.linearImpulse = .Zero;

		float maxAngularImpulse = joint.maxTorque * deltaTime;
		float angularMass = invInertiaA + invInertiaB;
		if (maxAngularImpulse > 0.0f && angularMass > Epsilon)
		{
			float angleError = rotationB - rotationA - joint.angularOffset;
			float bias = Math.Clamp(joint.correctionFactor * angleError, -MaxMotorAngularCorrection, MaxMotorAngularCorrection) * inverseDt;

			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = indexB;
			row.angularA = -1.0f;
			row.angularB = 1.0f;
			row.effectiveMass = 1.0f / angularMass;
			row.bias = bias;
			row.lowerImpulse = -maxAngularImpulse;
			row.upperImpulse = maxAngularImpulse;
			row.accumulatedImpulse = Math.Clamp(joint.angularImpulse, row.lowerImpulse, row.upperImpulse);
			AddRow(row, jointIndex, RoleAngular, joint.angularOffset, false);
		}
		else
			joint.angularImpulse = 0.0f;
	}

	// Pulley assembly: one row holds lengthA + ratio * lengthB at the captured
	// constant. Each rope direction is measured from its fixed ground anchor to
	// the body anchor; the Jacobian on body B is scaled by ratio, which is what
	// gives body B ratio times the rope tension of body A (block-and-tackle).
	// The current rope lengths are refreshed so queries and hashes see the state.
	private void AssemblePulley(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.pulleyJoints.Count)
			return;

		var joint = ref joints.pulleyJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.impulse = 0.0f;
			return;
		}

		int indexB;
		if (!storage.TryGetIndex(meta.bodyB, out indexB) || indexA == indexB)
		{
			joint.impulse = 0.0f;
			return;
		}

		Vector2D positionA = storage.positions[indexA];
		Vector2D positionB = storage.positions[indexB];
		Vector2D worldA = positionA + joint.localAnchorA.Rotate(storage.rotations[indexA]);
		Vector2D worldB = positionB + joint.localAnchorB.Rotate(storage.rotations[indexB]);

		Vector2D ropeA = worldA - joint.groundAnchorA;
		Vector2D ropeB = worldB - joint.groundAnchorB;
		float lengthA = ropeA.Length;
		float lengthB = ropeB.Length;
		Vector2D uA = lengthA > Epsilon ? ropeA / lengthA : .(0.0f, 1.0f);
		Vector2D uB = lengthB > Epsilon ? ropeB / lengthB : .(0.0f, 1.0f);

		joint.lengthA = lengthA;
		joint.lengthB = lengthB;

		Vector2D rA = worldA - positionA;
		Vector2D rB = worldB - positionB;
		float ruA = Vector2D.Cross(rA, uA);
		float ruB = Vector2D.Cross(rB, uB);

		float ratio = joint.ratio;
		float inverseK = storage.invMasses[indexA] + storage.invInertias[indexA] * ruA * ruA
			+ ratio * ratio * (storage.invMasses[indexB] + storage.invInertias[indexB] * ruB * ruB);
		if (inverseK <= Epsilon)
		{
			joint.impulse = 0.0f;
			return;
		}

		ConstraintRow row = ConstraintRow.New();
		row.indexA = indexA;
		row.indexB = indexB;
		row.linearA = -uA;
		row.angularA = -ruA;
		row.linearB = -uB * ratio;
		row.angularB = -ruB * ratio;
		row.effectiveMass = 1.0f / inverseK;
		row.lowerImpulse = -float.MaxValue;
		row.upperImpulse = float.MaxValue;
		row.accumulatedImpulse = joint.impulse;
		AddRow(row, jointIndex, RolePulley, joint.constant, true);
	}

	// Gear assembly: one row enforces coordinateA + ratio * coordinateB = constant.
	// The row collects the referenced joints' coordinate Jacobians, so it can
	// weigh up to four bodies. Body A of each referenced joint contributes the
	// opposite sign of body B, exactly like the referenced joint's own rows.
	private void AssembleGear(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.gearJoints.Count)
			return;

		var joint = ref joints.gearJoints[poolIndex];

		GearTerms terms = .();
		if (!AddGearReference(ref terms, joint.jointA, 1.0f)
			|| !AddGearReference(ref terms, joint.jointB, joint.ratio))
		{
			joint.impulse = 0.0f;
			return;
		}

		float inverseK = terms.ComputeInverseMass(storage);
		if (inverseK <= Epsilon)
		{
			joint.impulse = 0.0f;
			return;
		}

		ConstraintRow row = ConstraintRow.New();
		if (terms.count > 0)
		{
			row.indexA = terms.indices[0];
			row.linearA = terms.linears[0];
			row.angularA = terms.angulars[0];
		}
		if (terms.count > 1)
		{
			row.indexB = terms.indices[1];
			row.linearB = terms.linears[1];
			row.angularB = terms.angulars[1];
		}
		if (terms.count > 2)
		{
			row.indexC = terms.indices[2];
			row.linearC = terms.linears[2];
			row.angularC = terms.angulars[2];
		}
		if (terms.count > 3)
		{
			row.indexD = terms.indices[3];
			row.linearD = terms.linears[3];
			row.angularD = terms.angulars[3];
		}

		row.effectiveMass = 1.0f / inverseK;
		row.lowerImpulse = -float.MaxValue;
		row.upperImpulse = float.MaxValue;
		row.accumulatedImpulse = joint.impulse;
		AddRow(row, jointIndex, RoleGear, joint.constant, true);
	}

	// Adds one referenced joint's coordinate Jacobian to the gear terms, scaled
	// by weight. Revolute coordinates are angles; prismatic coordinates are the
	// translation along the slider axis (the same measure AssemblePrismatic uses).
	private bool AddGearReference(ref GearTerms terms, JointId id, float weight)
	{
		int jointIndex;
		if (!joints.TryGetMeta(id, out jointIndex))
			return false;

		JointMeta meta = joints.metas[jointIndex];
		if (meta.poolIndex < 0)
			return false;

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return false;

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		if (meta.type == .Revolute)
		{
			if (meta.poolIndex >= joints.revoluteJoints.Count)
				return false;

			RevoluteJoint joint = joints.revoluteJoints[meta.poolIndex];
			if (hasBodyB)
			{
				terms.coordinate = storage.rotations[indexB] - storage.rotations[indexA] - joint.referenceAngle;
				terms.Add(indexA, .Zero, -weight);
				terms.Add(indexB, .Zero, weight);
			}
			else
			{
				terms.coordinate = storage.rotations[indexA] - joint.referenceAngle;
				terms.Add(indexA, .Zero, weight);
			}
			return true;
		}

		if (meta.type == .Prismatic)
		{
			if (meta.poolIndex >= joints.prismaticJoints.Count)
				return false;

			PrismaticJoint joint = joints.prismaticJoints[meta.poolIndex];
			Vector2D positionA = storage.positions[indexA];
			float rotationA = storage.rotations[indexA];
			Vector2D worldA = positionA + joint.localAnchorA.Rotate(rotationA);

			Vector2D worldB;
			Vector2D rB = .Zero;
			if (hasBodyB)
			{
				Vector2D positionB = storage.positions[indexB];
				worldB = positionB + joint.localAnchorB.Rotate(storage.rotations[indexB]);
				rB = worldB - positionB;
			}
			else
				worldB = joint.worldAnchorB;

			Vector2D rA = worldA - positionA;
			Vector2D d = worldB - worldA;
			Vector2D axis = joint.localAxisA.Rotate(rotationA);

			terms.coordinate = Vector2D.Dot(axis, d);
			float angularA = -Vector2D.Cross(d + rA, axis);
			terms.Add(indexA, -axis * weight, angularA * weight);
			if (hasBodyB)
				terms.Add(indexB, axis * weight, Vector2D.Cross(rB, axis) * weight);
			return true;
		}

		return false;
	}

	// True when a referenced joint (still) is a revolute joint; used to pick the
	// angular slop for the gear's NGS correction.
	private bool IsRevoluteReference(JointId id)
	{
		int jointIndex;
		return joints.TryGetMeta(id, out jointIndex) && joints.metas[jointIndex].type == .Revolute;
	}

	// Computes the start-of-tick transforms shared by the Groove and Generic
	// assemblers. Returns false when body A is gone, which releases every row of
	// the joint for this tick.
	private bool BuildJointFrame(JointMeta meta, Vector2D localAnchorA, Vector2D localAnchorB, Vector2D worldAnchorB, out JointFrame frame)
	{
		frame = default;

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return false;

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		frame.indexA = indexA;
		frame.indexB = hasBodyB ? indexB : -1;
		frame.hasBodyB = hasBodyB;

		frame.positionA = storage.positions[indexA];
		frame.rotationA = storage.rotations[indexA];
		frame.worldA = frame.positionA + localAnchorA.Rotate(frame.rotationA);

		if (hasBodyB)
		{
			frame.positionB = storage.positions[indexB];
			frame.rotationB = storage.rotations[indexB];
			frame.worldB = frame.positionB + localAnchorB.Rotate(frame.rotationB);
		}
		else
			frame.worldB = worldAnchorB;

		frame.rA = frame.worldA - frame.positionA;
		frame.rB = hasBodyB ? frame.worldB - frame.positionB : .Zero;
		frame.d = frame.worldB - frame.worldA;

		frame.invMassA = storage.invMasses[indexA];
		frame.invInertiaA = storage.invInertias[indexA];
		frame.invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		frame.invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;
		return true;
	}

	// Groove assembly: one perpendicular row keeps body B's anchor on the groove
	// line and one active-set axial row clamps the anchor to [0, grooveLength].
	// The axial row is only present when the anchor reaches an endpoint, exactly
	// like a prismatic limit, so the anchor slides freely inside the segment.
	private void AssembleGroove(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.grooveJoints.Count)
			return;

		var joint = ref joints.grooveJoints[poolIndex];

		JointFrame frame;
		if (!BuildJointFrame(meta, joint.localAnchorA, joint.localAnchorB, joint.worldAnchorB, out frame))
		{
			joint.perpImpulse = 0.0f;
			joint.axialImpulse = 0.0f;
			return;
		}

		Vector2D grooveEnd = frame.positionA + joint.localGrooveB.Rotate(frame.rotationA);
		Vector2D grooveDelta = grooveEnd - frame.worldA;
		float grooveLength = grooveDelta.Length;
		if (grooveLength <= Epsilon)
		{
			joint.perpImpulse = 0.0f;
			joint.axialImpulse = 0.0f;
			return;
		}

		Vector2D axis = grooveDelta / grooveLength;
		Vector2D perp = .(axis.y, -axis.x);

		// Perpendicular row: the anchor may not leave the groove line.
		float s1 = Vector2D.Cross(frame.d + frame.rA, perp);
		float s2 = frame.hasBodyB ? Vector2D.Cross(frame.rB, perp) : 0.0f;
		float perpInverseK = frame.invMassA + frame.invMassB
			+ frame.invInertiaA * s1 * s1 + frame.invInertiaB * s2 * s2;
		if (perpInverseK > Epsilon)
		{
			ConstraintRow row = ConstraintRow.New();
			row.indexA = frame.indexA;
			row.indexB = frame.indexB;
			row.linearA = -perp;
			row.linearB = perp;
			row.angularA = -s1;
			row.angularB = s2;
			row.effectiveMass = 1.0f / perpInverseK;
			row.lowerImpulse = -float.MaxValue;
			row.upperImpulse = float.MaxValue;
			row.accumulatedImpulse = joint.perpImpulse;
			AddRow(row, jointIndex, RoleGroovePerp, 0.0f, true);
		}
		else
			joint.perpImpulse = 0.0f;

		// Axial active-set row: lower bound 0 (impulse >= 0) at the groove start
		// and upper bound grooveLength (impulse <= 0) at the end.
		float a1 = Vector2D.Cross(frame.d + frame.rA, axis);
		float a2 = frame.hasBodyB ? Vector2D.Cross(frame.rB, axis) : 0.0f;
		float axialInverseK = frame.invMassA + frame.invMassB
			+ frame.invInertiaA * a1 * a1 + frame.invInertiaB * a2 * a2;

		float offset = Vector2D.Dot(axis, frame.d);
		float slop = PhysicsSettings.JointLinearSlop;
		bool atLower = offset <= slop;
		bool atUpper = !atLower && offset >= grooveLength - slop;

		if ((atLower || atUpper) && axialInverseK > Epsilon)
		{
			float target = atLower ? 0.0f : grooveLength;
			ConstraintRow row = ConstraintRow.New();
			row.indexA = frame.indexA;
			row.indexB = frame.indexB;
			row.linearA = -axis;
			row.linearB = axis;
			row.angularA = -a1;
			row.angularB = a2;
			row.effectiveMass = 1.0f / axialInverseK;
			row.lowerImpulse = atLower ? 0.0f : -float.MaxValue;
			row.upperImpulse = atLower ? float.MaxValue : 0.0f;
			row.accumulatedImpulse = Math.Clamp(joint.axialImpulse, row.lowerImpulse, row.upperImpulse);
			AddRow(row, jointIndex, RoleGrooveAxial, target, true);
		}
		else
			joint.axialImpulse = 0.0f;
	}

	// Ratchet assembly: a single unilateral angular row with a non-negative
	// impulse blocks backward rotation below the latched tooth. Forward rotation
	// advances the tooth by whole pitches (clearing the warm-start impulse because
	// the target moved), so the pawl climbs freely and never drives backward.
	private void AssembleRatchet(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.ratchetJoints.Count)
			return;

		var joint = ref joints.ratchetJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.impulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		float rotationA = storage.rotations[indexA];
		float rotationB = hasBodyB ? storage.rotations[indexB] : 0.0f;
		float theta = hasBodyB
			? rotationB - rotationA - joint.referenceAngle
			: rotationA - joint.referenceAngle;

		// Climb whole teeth when the relative angle moved forward past the next
		// tooth. The floor is exact and monotone, so every worker agrees.
		if (theta > joint.toothAngle + joint.pitch)
		{
			float teeth = PhysicsMath.Floor((theta - joint.toothAngle) / joint.pitch);
			if (teeth > 0.0f)
			{
				joint.toothAngle += teeth * joint.pitch;
				joint.impulse = 0.0f;
			}
		}

		float angularMass = storage.invInertias[indexA] + (hasBodyB ? storage.invInertias[indexB] : 0.0f);
		if (angularMass <= Epsilon)
		{
			joint.impulse = 0.0f;
			return;
		}

		ConstraintRow row = ConstraintRow.New();
		row.indexA = indexA;
		row.indexB = hasBodyB ? indexB : -1;
		row.angularA = hasBodyB ? -1.0f : 1.0f;
		row.angularB = hasBodyB ? 1.0f : 0.0f;
		row.effectiveMass = 1.0f / angularMass;
		row.lowerImpulse = 0.0f;
		row.upperImpulse = float.MaxValue;
		row.accumulatedImpulse = Math.Max(joint.impulse, 0.0f);
		AddRow(row, jointIndex, RoleRatchet, joint.toothAngle, true);
	}

	// Generic assembly: body A's local X/Y linear degrees of freedom plus the
	// relative angle, each configured independently. Locked axes get an equality
	// row removed by NGS, limited axes an active-set row, spring axes the soft
	// row form and motor axes a capped velocity row.
	private void AssembleGeneric(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.genericJoints.Count)
			return;

		var joint = ref joints.genericJoints[poolIndex];

		JointFrame frame;
		if (!BuildJointFrame(meta, joint.localAnchorA, joint.localAnchorB, joint.worldAnchorB, out frame))
		{
			joint.linearImpulse = .Zero;
			joint.angularImpulse = 0.0f;
			return;
		}

		Vector2D axisX = Vector2D(1.0f, 0.0f).Rotate(frame.rotationA);
		Vector2D axisY = Vector2D(0.0f, 1.0f).Rotate(frame.rotationA);

		float impulseX;
		AppendGenericLinearRow(jointIndex, ref frame, axisX, joint.linearX, joint.linearImpulse.x,
			RoleGenericX, deltaTime, out impulseX);

		float impulseY;
		AppendGenericLinearRow(jointIndex, ref frame, axisY, joint.linearY, joint.linearImpulse.y,
			RoleGenericY, deltaTime, out impulseY);

		float theta = frame.hasBodyB
			? frame.rotationB - frame.rotationA - joint.referenceAngle
			: frame.rotationA - joint.referenceAngle;

		float angularImpulse;
		AppendGenericAngularRow(jointIndex, ref frame, theta, joint.angular, joint.angularImpulse, deltaTime, out angularImpulse);

		joint.linearImpulse = .(impulseX, impulseY);
		joint.angularImpulse = angularImpulse;
	}

	// Appends one Generic linear row and reports the accumulator to store back.
	// The axis is a world-space unit vector that rotates with body A.
	private void AppendGenericLinearRow(int jointIndex, ref JointFrame frame, Vector2D axis, GenericAxis config,
		float accumulated, uint8 role, float deltaTime, out float storedImpulse)
	{
		storedImpulse = 0.0f;

		float a1 = Vector2D.Cross(frame.d + frame.rA, axis);
		float a2 = frame.hasBodyB ? Vector2D.Cross(frame.rB, axis) : 0.0f;
		float inverseK = frame.invMassA + frame.invMassB
			+ frame.invInertiaA * a1 * a1 + frame.invInertiaB * a2 * a2;
		if (inverseK <= Epsilon)
			return;

		float coordinate = Vector2D.Dot(axis, frame.d);
		float target = 0.0f;
		float lower = -float.MaxValue;
		float upper = float.MaxValue;
		float bias = 0.0f;
		float gamma = 0.0f;
		bool positionSolve = true;
		float slop = PhysicsSettings.JointLinearSlop;

		switch (config.mode)
		{
		case .Locked:
			target = 0.0f;
		case .Limited:
			if (coordinate > config.upper + slop)
			{
				target = config.upper;
				upper = 0.0f;
			}
			else if (coordinate < config.lower - slop)
			{
				target = config.lower;
				lower = 0.0f;
			}
			else
				return;
		case .Spring:
			{
				if (config.stiffness <= 0.0f && config.damping <= 0.0f)
					return;
				ComputeStiffnessRow(deltaTime, config.stiffness, config.damping, coordinate, out gamma, out bias);
				inverseK += gamma;
				positionSolve = false;
			}
		case .Motor:
			{
				if (config.maxMotorForce <= 0.0f)
					return;
				float maxImpulse = config.maxMotorForce * deltaTime;
				lower = -maxImpulse;
				upper = maxImpulse;
				bias = -config.motorSpeed;
				positionSolve = false;
			}
		default:
			return;
		}

		ConstraintRow row = ConstraintRow.New();
		row.indexA = frame.indexA;
		row.indexB = frame.indexB;
		row.linearA = -axis;
		row.linearB = axis;
		row.angularA = -a1;
		row.angularB = a2;
		row.effectiveMass = 1.0f / inverseK;
		row.bias = bias;
		row.gamma = gamma;
		row.lowerImpulse = lower;
		row.upperImpulse = upper;
		row.accumulatedImpulse = Math.Clamp(accumulated, lower, upper);
		AddRow(row, jointIndex, role, target, positionSolve);
		storedImpulse = row.accumulatedImpulse;
	}

	// Appends the Generic angular row for the configured angular mode.
	private void AppendGenericAngularRow(int jointIndex, ref JointFrame frame, float theta, GenericAxis config,
		float accumulated, float deltaTime, out float storedImpulse)
	{
		storedImpulse = 0.0f;

		float angularMass = frame.invInertiaA + frame.invInertiaB;
		if (angularMass <= Epsilon)
			return;

		float target = 0.0f;
		float lower = -float.MaxValue;
		float upper = float.MaxValue;
		float bias = 0.0f;
		float gamma = 0.0f;
		bool positionSolve = true;
		float slop = PhysicsSettings.JointAngularSlop;

		switch (config.mode)
		{
		case .Locked:
			target = 0.0f;
		case .Limited:
			if (theta > config.upper + slop)
			{
				target = config.upper;
				upper = 0.0f;
			}
			else if (theta < config.lower - slop)
			{
				target = config.lower;
				lower = 0.0f;
			}
			else
				return;
		case .Spring:
			{
				if (config.stiffness <= 0.0f && config.damping <= 0.0f)
					return;
				ComputeStiffnessRow(deltaTime, config.stiffness, config.damping, theta, out gamma, out bias);
				angularMass += gamma;
				positionSolve = false;
			}
		case .Motor:
			{
				if (config.maxMotorForce <= 0.0f)
					return;
				float maxImpulse = config.maxMotorForce * deltaTime;
				lower = -maxImpulse;
				upper = maxImpulse;
				bias = -config.motorSpeed;
				positionSolve = false;
			}
		default:
			return;
		}

		ConstraintRow row = ConstraintRow.New();
		row.indexA = frame.indexA;
		row.indexB = frame.indexB;
		row.angularA = frame.hasBodyB ? -1.0f : 1.0f;
		row.angularB = frame.hasBodyB ? 1.0f : 0.0f;
		row.effectiveMass = 1.0f / angularMass;
		row.bias = bias;
		row.gamma = gamma;
		row.lowerImpulse = lower;
		row.upperImpulse = upper;
		row.accumulatedImpulse = Math.Clamp(accumulated, lower, upper);
		AddRow(row, jointIndex, RoleGenericAngular, target, positionSolve);
		storedImpulse = row.accumulatedImpulse;
	}

	// Applies every row's cached impulse once before the first velocity pass.
	public void WarmStart(BodyStorage storage)
	{
		for (int i = 0; i < rows.Count; i++)
		{
			ConstraintRow row = rows[i];
			if (row.accumulatedImpulse != 0.0f)
				ApplyRowImpulse(storage, row, row.accumulatedImpulse);
		}
	}

	public void SolveVelocityRows(BodyStorage storage, int start, int count)
	{
		int end = start + count;
		if (end > rows.Count)
			end = rows.Count;
		for (int i = start; i < end; i++)
			SolveVelocityRow(storage, ref rows[i]);
	}

	private static void SolveVelocityRow(BodyStorage storage, ref ConstraintRow row)
	{
		float cdot = 0.0f;
		if (row.indexA >= 0)
		{
			cdot += Vector2D.Dot(row.linearA, storage.velocities[row.indexA])
				+ row.angularA * storage.angularVelocities[row.indexA];
		}
		if (row.indexB >= 0)
		{
			cdot += Vector2D.Dot(row.linearB, storage.velocities[row.indexB])
				+ row.angularB * storage.angularVelocities[row.indexB];
		}
		if (row.indexC >= 0)
		{
			cdot += Vector2D.Dot(row.linearC, storage.velocities[row.indexC])
				+ row.angularC * storage.angularVelocities[row.indexC];
		}
		if (row.indexD >= 0)
		{
			cdot += Vector2D.Dot(row.linearD, storage.velocities[row.indexD])
				+ row.angularD * storage.angularVelocities[row.indexD];
		}

		float delta = -row.effectiveMass * (cdot + row.bias + row.gamma * row.accumulatedImpulse);
		float newImpulse = Math.Clamp(row.accumulatedImpulse + delta, row.lowerImpulse, row.upperImpulse);
		float applied = newImpulse - row.accumulatedImpulse;
		row.accumulatedImpulse = newImpulse;
		ApplyRowImpulse(storage, row, applied);
	}

	private static void ApplyRowImpulse(BodyStorage storage, ConstraintRow row, float impulse)
	{
		ApplyRowBodyImpulse(storage, row.indexA, row.linearA, row.angularA, impulse);
		ApplyRowBodyImpulse(storage, row.indexB, row.linearB, row.angularB, impulse);
		ApplyRowBodyImpulse(storage, row.indexC, row.linearC, row.angularC, impulse);
		ApplyRowBodyImpulse(storage, row.indexD, row.linearD, row.angularD, impulse);
	}

	// Applies one body's share of a row impulse. Zero inverse mass/inertia means
	// the body is static and stays read-only, exactly like the contact path.
	private static void ApplyRowBodyImpulse(BodyStorage storage, int index, Vector2D linear, float angular, float impulse)
	{
		if (index < 0)
			return;

		float invMass = storage.invMasses[index];
		float invInertia = storage.invInertias[index];
		if (invMass != 0.0f)
			storage.velocities[index] += linear * (impulse * invMass);
		if (invInertia != 0.0f)
			storage.angularVelocities[index] += angular * impulse * invInertia;
	}

	// NGS position pass. Anchors are recomputed from the current transforms;
	// rigid/rope rows remove the length error beyond JointLinearSlop while
	// spring rows are left entirely to the velocity solve.
	public void SolvePositionRows(BodyStorage storage, int start, int count)
	{
		if (joints == null)
			return;

		int end = start + count;
		if (end > rows.Count)
			end = rows.Count;

		for (int i = start; i < end; i++)
		{
			JointRowInfo info = rowInfos[i];
			if (!info.positionSolve)
				continue;

			ConstraintRow row = rows[i];
			if (row.indexA < 0)
				continue;

			JointMeta meta = joints.metas[info.jointIndex];
			if (meta.poolIndex < 0)
				continue;

			if (meta.type == .Revolute)
			{
				// One correction per joint, triggered by its first (point) row.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolveRevolutePosition(storage, meta);
				continue;
			}

			if (meta.type == .RotaryLimit)
			{
				// One angular correction per joint, triggered by its only row.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolveRotaryLimitPosition(storage, meta);
				continue;
			}

			if (meta.type == .Prismatic)
			{
				// One combined correction per joint, triggered by its first row.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolvePrismaticPosition(storage, meta);
				continue;
			}

			if (meta.type == .Wheel)
			{
				// One correction per joint, triggered by its perpendicular row.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolveWheelPosition(storage, meta);
				continue;
			}

			if (meta.type == .Weld)
			{
				// One combined correction per joint, triggered by its first row.
				// Soft welds mark every row positionSolve = false and never reach
				// this branch.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolveWeldPosition(storage, meta);
				continue;
			}

			if (meta.type == .Pulley)
			{
				// One length-relation correction per joint.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolvePulleyPosition(storage, meta);
				continue;
			}

			if (meta.type == .Gear)
			{
				// One coordinate-relation correction per joint.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolveGearPosition(storage, meta);
				continue;
			}

			if (meta.type == .Groove)
			{
				// One combined correction per joint, triggered by its first row.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolveGroovePosition(storage, meta);
				continue;
			}

			if (meta.type == .Ratchet)
			{
				// One angular correction per joint (its only row).
				if (i != rowStarts[info.jointIndex])
					continue;
				SolveRatchetPosition(storage, meta);
				continue;
			}

			if (meta.type == .Generic)
			{
				// One correction for the whole joint, triggered by its first row.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolveGenericPosition(storage, meta);
				continue;
			}

			if (meta.type != .Distance)
				continue;

			var joint = ref joints.distanceJoints[meta.poolIndex];

			int indexA;
			if (!storage.TryGetIndex(meta.bodyA, out indexA))
				continue;

			int indexB = -1;
			bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

			Vector2D positionA = storage.positions[indexA];
			float rotationA = storage.rotations[indexA];
			Vector2D worldA = positionA + joint.localAnchorA.Rotate(rotationA);

			Vector2D worldB;
			Vector2D positionB = .Zero;
			float rotationB = 0.0f;
			if (hasBodyB)
			{
				positionB = storage.positions[indexB];
				rotationB = storage.rotations[indexB];
				worldB = positionB + joint.localAnchorB.Rotate(rotationB);
			}
			else
				worldB = joint.worldAnchorB;

			Vector2D delta = worldB - worldA;
			float length = delta.Length;
			if (length <= Epsilon)
				continue;

			Vector2D axis = delta / length;
			float c = length - info.target;
			float slop = PhysicsSettings.JointLinearSlop;

			bool active;
			if (info.mode == 0)
				active = Math.Abs(c) > slop;
			else if (info.mode == 1)
				active = c > slop;
			else if (info.mode == 2)
				active = c < -slop;
			else
				active = false;
			if (!active)
				continue;

			float corrected = c > 0.0f ? c - slop : c + slop;

			Vector2D rA = worldA - positionA;
			Vector2D rB = hasBodyB ? worldB - positionB : .Zero;
			float invMassA = storage.invMasses[indexA];
			float invInertiaA = storage.invInertias[indexA];
			float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
			float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;
			float angularA = -Vector2D.Cross(rA, axis);
			float angularB = hasBodyB ? Vector2D.Cross(rB, axis) : 0.0f;

			float inverseK = invMassA + invMassB
				+ invInertiaA * angularA * angularA
				+ invInertiaB * angularB * angularB;
			if (inverseK <= Epsilon)
				continue;

			float correction = Math.Min(jointRecovery * corrected, maxCorrection) / inverseK;

			if (invMassA != 0.0f)
				storage.positions[indexA] = positionA + axis * (correction * invMassA);
			if (invInertiaA != 0.0f)
				storage.rotations[indexA] = rotationA - angularA * correction * invInertiaA;

			if (hasBodyB)
			{
				if (invMassB != 0.0f)
					storage.positions[indexB] = positionB - axis * (correction * invMassB);
				if (invInertiaB != 0.0f)
					storage.rotations[indexB] = rotationB - angularB * correction * invInertiaB;
			}
		}
	}

	// NGS correction for a Pulley joint. Recomputes the two rope lengths from the
	// current transforms and removes the relation error
	// lengthA + ratio * lengthB - constant beyond the linear slop, applying the
	// same Jacobian as the velocity row.
	private void SolvePulleyPosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.pulleyJoints.Count)
			return;

		var joint = ref joints.pulleyJoints[meta.poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return;

		int indexB;
		if (!storage.TryGetIndex(meta.bodyB, out indexB) || indexA == indexB)
			return;

		Vector2D positionA = storage.positions[indexA];
		Vector2D positionB = storage.positions[indexB];
		Vector2D worldA = positionA + joint.localAnchorA.Rotate(storage.rotations[indexA]);
		Vector2D worldB = positionB + joint.localAnchorB.Rotate(storage.rotations[indexB]);

		Vector2D ropeA = worldA - joint.groundAnchorA;
		Vector2D ropeB = worldB - joint.groundAnchorB;
		float lengthA = ropeA.Length;
		float lengthB = ropeB.Length;
		if (lengthA <= Epsilon || lengthB <= Epsilon)
			return;

		Vector2D uA = ropeA / lengthA;
		Vector2D uB = ropeB / lengthB;

		Vector2D rA = worldA - positionA;
		Vector2D rB = worldB - positionB;
		float ruA = Vector2D.Cross(rA, uA);
		float ruB = Vector2D.Cross(rB, uB);
		float ratio = joint.ratio;

		float inverseK = storage.invMasses[indexA] + storage.invInertias[indexA] * ruA * ruA
			+ ratio * ratio * (storage.invMasses[indexB] + storage.invInertias[indexB] * ruB * ruB);
		if (inverseK <= Epsilon)
			return;

		float error = lengthA + ratio * lengthB - joint.constant;
		float slop = PhysicsSettings.JointLinearSlop;
		if (Math.Abs(error) <= slop)
			return;

		float corrected = error > 0.0f ? error - slop : error + slop;
		float correction = Math.Min(jointRecovery * corrected, maxCorrection) / inverseK;

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = storage.invMasses[indexB];
		float invInertiaB = storage.invInertias[indexB];

		// uA/uB point from each ground anchor to its body, so the rope grows when
		// the body moves along +u. A positive error (rope too long) must therefore
		// move both bodies along -u, back toward their anchors. Applying +u here
		// ratchets the rope longer every over-stretched tick instead of recovering.
		if (invMassA != 0.0f)
			storage.positions[indexA] = positionA - uA * (correction * invMassA);
		if (invInertiaA != 0.0f)
			storage.rotations[indexA] = storage.rotations[indexA] - ruA * correction * invInertiaA;
		if (invMassB != 0.0f)
			storage.positions[indexB] = positionB - uB * (ratio * correction * invMassB);
		if (invInertiaB != 0.0f)
			storage.rotations[indexB] = storage.rotations[indexB] - ratio * ruB * correction * invInertiaB;
	}

	// NGS correction for a Gear joint. Coordinate drift is what a pure velocity
	// gear constraint accumulates, so this positional pass keeps a long gear train
	// locked without drift. The correction walks the same up-to-four-body Jacobian
	// the assembly built.
	private void SolveGearPosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.gearJoints.Count)
			return;

		var joint = ref joints.gearJoints[meta.poolIndex];

		GearTerms terms = .();
		if (!AddGearReference(ref terms, joint.jointA, 1.0f))
			return;
		float error = terms.coordinate;
		if (!AddGearReference(ref terms, joint.jointB, joint.ratio))
			return;
		error += joint.ratio * terms.coordinate;
		error -= joint.constant;

		bool bothRevolute = IsRevoluteReference(joint.jointA) && IsRevoluteReference(joint.jointB);
		float slop = bothRevolute ? PhysicsSettings.JointAngularSlop : PhysicsSettings.JointLinearSlop;
		if (Math.Abs(error) <= slop)
			return;

		float inverseK = terms.ComputeInverseMass(storage);
		if (inverseK <= Epsilon)
			return;

		float corrected = error > 0.0f ? error - slop : error + slop;
		float correction = Math.Min(jointRecovery * corrected, maxCorrection) / inverseK;

		for (int i = 0; i < terms.count; i++)
		{
			int index = terms.indices[i];
			float invMass = storage.invMasses[index];
			float invInertia = storage.invInertias[index];
			if (invMass != 0.0f)
				storage.positions[index] = storage.positions[index] - terms.linears[i] * (correction * invMass);
			if (invInertia != 0.0f)
				storage.rotations[index] = storage.rotations[index] - terms.angulars[i] * correction * invInertia;
		}
	}

	// NGS position correction for a Groove joint: remove the perpendicular
	// separation, then clamp the along-groove offset back into [0, grooveLength].
	// It uses the same jacobians as the velocity rows so the anchor converges on
	// the segment at the usual NGS rate.
	private void SolveGroovePosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.grooveJoints.Count)
			return;

		var joint = ref joints.grooveJoints[meta.poolIndex];

		JointFrame frame;
		if (!BuildJointFrame(meta, joint.localAnchorA, joint.localAnchorB, joint.worldAnchorB, out frame))
			return;

		Vector2D grooveEnd = frame.positionA + joint.localGrooveB.Rotate(frame.rotationA);
		Vector2D grooveDelta = grooveEnd - frame.worldA;
		float grooveLength = grooveDelta.Length;
		if (grooveLength <= Epsilon)
			return;

		Vector2D axis = grooveDelta / grooveLength;
		Vector2D perp = .(axis.y, -axis.x);
		float slop = PhysicsSettings.JointLinearSlop;

		// --- Perpendicular separation ---
		float perpError = Vector2D.Dot(perp, frame.d);
		if (Math.Abs(perpError) > slop)
		{
			float s1 = Vector2D.Cross(frame.d + frame.rA, perp);
			float s2 = frame.hasBodyB ? Vector2D.Cross(frame.rB, perp) : 0.0f;
			float inverseK = frame.invMassA + frame.invMassB
				+ frame.invInertiaA * s1 * s1 + frame.invInertiaB * s2 * s2;
			if (inverseK > Epsilon)
			{
				float corrected = perpError > 0.0f ? perpError - slop : perpError + slop;
				float limited = Math.Clamp(corrected * jointRecovery, -maxCorrection, maxCorrection);
				float correction = limited / inverseK;

				if (frame.invMassA != 0.0f)
					storage.positions[frame.indexA] = frame.positionA + perp * (correction * frame.invMassA);
				if (frame.invInertiaA != 0.0f)
					storage.rotations[frame.indexA] = frame.rotationA + s1 * correction * frame.invInertiaA;
				if (frame.hasBodyB)
				{
					if (frame.invMassB != 0.0f)
						storage.positions[frame.indexB] = frame.positionB - perp * (correction * frame.invMassB);
					if (frame.invInertiaB != 0.0f)
						storage.rotations[frame.indexB] = frame.rotationB - s2 * correction * frame.invInertiaB;
				}
			}
		}

		// --- Axial range ---
		if (!BuildJointFrame(meta, joint.localAnchorA, joint.localAnchorB, joint.worldAnchorB, out frame))
			return;

		grooveEnd = frame.positionA + joint.localGrooveB.Rotate(frame.rotationA);
		grooveDelta = grooveEnd - frame.worldA;
		grooveLength = grooveDelta.Length;
		if (grooveLength <= Epsilon)
			return;

		axis = grooveDelta / grooveLength;
		float offset = Vector2D.Dot(axis, frame.d);

		float target;
		if (offset > grooveLength + slop)
			target = grooveLength;
		else if (offset < -slop)
			target = 0.0f;
		else
			return;

		float error = offset - target;
		float corrected = error > 0.0f ? error - slop : error + slop;
		float a1 = Vector2D.Cross(frame.d + frame.rA, axis);
		float a2 = frame.hasBodyB ? Vector2D.Cross(frame.rB, axis) : 0.0f;
		float axialInverseK = frame.invMassA + frame.invMassB
			+ frame.invInertiaA * a1 * a1 + frame.invInertiaB * a2 * a2;
		if (axialInverseK <= Epsilon)
			return;

		float limited = Math.Clamp(corrected * jointRecovery, -maxCorrection, maxCorrection);
		float axialCorrection = limited / axialInverseK;

		if (frame.invMassA != 0.0f)
			storage.positions[frame.indexA] = frame.positionA + axis * (axialCorrection * frame.invMassA);
		if (frame.invInertiaA != 0.0f)
			storage.rotations[frame.indexA] = frame.rotationA + a1 * axialCorrection * frame.invInertiaA;
		if (frame.hasBodyB)
		{
			if (frame.invMassB != 0.0f)
				storage.positions[frame.indexB] = frame.positionB - axis * (axialCorrection * frame.invMassB);
			if (frame.invInertiaB != 0.0f)
				storage.rotations[frame.indexB] = frame.rotationB - a2 * axialCorrection * frame.invInertiaB;
		}
	}

	// NGS correction for a Ratchet joint: a relative angle that dropped below the
	// latched tooth is pushed back up to the tooth. Forward error is never
	// corrected, so the one-way property survives position correction.
	private void SolveRatchetPosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.ratchetJoints.Count)
			return;

		var joint = ref joints.ratchetJoints[meta.poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return;

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		float rotationA = storage.rotations[indexA];
		float rotationB = hasBodyB ? storage.rotations[indexB] : 0.0f;
		float theta = hasBodyB
			? rotationB - rotationA - joint.referenceAngle
			: rotationA - joint.referenceAngle;

		float slop = PhysicsSettings.JointAngularSlop;
		if (theta >= joint.toothAngle - slop)
			return;

		float corrected = joint.toothAngle - theta - slop;
		if (corrected <= 0.0f)
			return;

		float limited = Math.Min(corrected * jointRecovery, maxCorrection);
		float angularMass = storage.invInertias[indexA] + (hasBodyB ? storage.invInertias[indexB] : 0.0f);
		if (angularMass <= Epsilon)
			return;

		float lambda = limited / angularMass;
		if (storage.invInertias[indexA] != 0.0f)
			storage.rotations[indexA] = rotationA - lambda * storage.invInertias[indexA];
		if (hasBodyB && storage.invInertias[indexB] != 0.0f)
			storage.rotations[indexB] = rotationB + lambda * storage.invInertias[indexB];
	}

	// NGS correction for a Generic joint. Each locked or limited degree of freedom
	// is corrected with the same jacobian its velocity row used; free, spring and
	// motor degrees of freedom are left to the velocity solve.
	private void SolveGenericPosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.genericJoints.Count)
			return;

		var joint = ref joints.genericJoints[meta.poolIndex];

		JointFrame frame;
		if (BuildJointFrame(meta, joint.localAnchorA, joint.localAnchorB, joint.worldAnchorB, out frame))
		{
			Vector2D axisX = Vector2D(1.0f, 0.0f).Rotate(frame.rotationA);
			Vector2D axisY = Vector2D(0.0f, 1.0f).Rotate(frame.rotationA);
			float slop = PhysicsSettings.JointLinearSlop;

			float errorX;
			float errorY;
			bool activeX = GenericLinearPositionError(joint.linearX, Vector2D.Dot(axisX, frame.d), slop, out errorX);
			bool activeY = GenericLinearPositionError(joint.linearY, Vector2D.Dot(axisY, frame.d), slop, out errorY);

			if (activeX && activeY)
			{
				// Both linear degrees of freedom are constrained this iteration:
				// solve the coupled 2x2 point system in body A's local axis frame,
				// exactly like the revolute position pass. The sequential 1D form
				// leaves a visible residual on a fast-swinging hinge.
				float rAx = Vector2D.Dot(frame.rA, axisX);
				float rAy = Vector2D.Dot(frame.rA, axisY);
				float rBx = Vector2D.Dot(frame.rB, axisX);
				float rBy = Vector2D.Dot(frame.rB, axisY);

				float k11 = frame.invMassA + frame.invMassB + frame.invInertiaA * rAy * rAy + frame.invInertiaB * rBy * rBy;
				float k22 = frame.invMassA + frame.invMassB + frame.invInertiaA * rAx * rAx + frame.invInertiaB * rBx * rBx;
				float k12 = -frame.invInertiaA * rAx * rAy - frame.invInertiaB * rBx * rBy;
				float det = k11 * k22 - k12 * k12;

				if (Math.Abs(det) > Epsilon)
				{
					Vector2D desired = .(errorX * jointRecovery, errorY * jointRecovery);
					float desiredLength = desired.Length;
					if (desiredLength > maxCorrection)
						desired *= maxCorrection / desiredLength;

					float impulseX = -(k22 * desired.x - k12 * desired.y) / det;
					float impulseY = -(-k12 * desired.x + k11 * desired.y) / det;
					Vector2D impulse = .(impulseX, impulseY);
					Vector2D impulseWorld = axisX * impulseX + axisY * impulseY;

					if (frame.invMassA != 0.0f)
						storage.positions[frame.indexA] = frame.positionA - impulseWorld * frame.invMassA;
					if (frame.invInertiaA != 0.0f)
						storage.rotations[frame.indexA] = frame.rotationA - Vector2D.Cross(frame.rA, impulse) * frame.invInertiaA;
					if (frame.hasBodyB)
					{
						if (frame.invMassB != 0.0f)
							storage.positions[frame.indexB] = frame.positionB + impulseWorld * frame.invMassB;
						if (frame.invInertiaB != 0.0f)
							storage.rotations[frame.indexB] = frame.rotationB + Vector2D.Cross(frame.rB, impulse) * frame.invInertiaB;
					}
				}
			}
			else if (activeX)
				SolveGenericLinearPosition(storage, meta, 0);
			else if (activeY)
				SolveGenericLinearPosition(storage, meta, 1);
		}

		SolveGenericAngularPosition(storage, meta);
	}

	// Reports whether a linear degree of freedom needs a position correction this
	// iteration and returns the slop-reduced signed error toward its target.
	private static bool GenericLinearPositionError(GenericAxis config, float coordinate, float slop, out float error)
	{
		error = 0.0f;
		if (config.mode == .Locked)
			error = coordinate;
		else if (config.mode == .Limited)
		{
			if (coordinate > config.upper + slop)
				error = coordinate - config.upper;
			else if (coordinate < config.lower - slop)
				error = coordinate - config.lower;
			else
				return false;
		}
		else
			return false;

		if (Math.Abs(error) <= slop)
		{
			error = 0.0f;
			return false;
		}
		error = error > 0.0f ? error - slop : error + slop;
		return true;
	}

	// One Generic linear degree of freedom: 0 = body A local X, 1 = local Y.
	private void SolveGenericLinearPosition(BodyStorage storage, JointMeta meta, int axisIndex)
	{
		var joint = ref joints.genericJoints[meta.poolIndex];

		GenericAxis config;
		if (axisIndex == 0)
			config = joint.linearX;
		else
			config = joint.linearY;

		if (config.mode != .Locked && config.mode != .Limited)
			return;

		JointFrame frame;
		if (!BuildJointFrame(meta, joint.localAnchorA, joint.localAnchorB, joint.worldAnchorB, out frame))
			return;

		Vector2D axis = axisIndex == 0
			? Vector2D(1.0f, 0.0f).Rotate(frame.rotationA)
			: Vector2D(0.0f, 1.0f).Rotate(frame.rotationA);

		float slop = PhysicsSettings.JointLinearSlop;
		float coordinate = Vector2D.Dot(axis, frame.d);
		float target;

		if (config.mode == .Locked)
			target = 0.0f;
		else if (coordinate > config.upper + slop)
			target = config.upper;
		else if (coordinate < config.lower - slop)
			target = config.lower;
		else
			return;

		float error = coordinate - target;
		if (Math.Abs(error) <= slop)
			return;

		float corrected = error > 0.0f ? error - slop : error + slop;
		float a1 = Vector2D.Cross(frame.d + frame.rA, axis);
		float a2 = frame.hasBodyB ? Vector2D.Cross(frame.rB, axis) : 0.0f;
		float inverseK = frame.invMassA + frame.invMassB
			+ frame.invInertiaA * a1 * a1 + frame.invInertiaB * a2 * a2;
		if (inverseK <= Epsilon)
			return;

		float limited = Math.Clamp(corrected * jointRecovery, -maxCorrection, maxCorrection);
		float correction = limited / inverseK;

		if (frame.invMassA != 0.0f)
			storage.positions[frame.indexA] = frame.positionA + axis * (correction * frame.invMassA);
		if (frame.invInertiaA != 0.0f)
			storage.rotations[frame.indexA] = frame.rotationA + a1 * correction * frame.invInertiaA;
		if (frame.hasBodyB)
		{
			if (frame.invMassB != 0.0f)
				storage.positions[frame.indexB] = frame.positionB - axis * (correction * frame.invMassB);
			if (frame.invInertiaB != 0.0f)
				storage.rotations[frame.indexB] = frame.rotationB - a2 * correction * frame.invInertiaB;
		}
	}

	private void SolveGenericAngularPosition(BodyStorage storage, JointMeta meta)
	{
		var joint = ref joints.genericJoints[meta.poolIndex];
		GenericAxis config = joint.angular;
		if (config.mode != .Locked && config.mode != .Limited)
			return;

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return;

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		float rotationA = storage.rotations[indexA];
		float rotationB = hasBodyB ? storage.rotations[indexB] : 0.0f;
		float theta = hasBodyB
			? rotationB - rotationA - joint.referenceAngle
			: rotationA - joint.referenceAngle;

		float slop = PhysicsSettings.JointAngularSlop;
		float target;
		if (config.mode == .Locked)
			target = 0.0f;
		else if (theta > config.upper + slop)
			target = config.upper;
		else if (theta < config.lower - slop)
			target = config.lower;
		else
			return;

		float error = theta - target;
		if (Math.Abs(error) <= slop)
			return;

		float corrected = error > 0.0f ? error - slop : error + slop;
		float positionDelta = -corrected * jointRecovery;
		positionDelta = Math.Clamp(positionDelta, -maxCorrection, maxCorrection);

		if (hasBodyB)
		{
			float angularMass = storage.invInertias[indexA] + storage.invInertias[indexB];
			if (angularMass <= Epsilon)
				return;
			float lambda = positionDelta / angularMass;
			if (storage.invInertias[indexA] != 0.0f)
				storage.rotations[indexA] = rotationA - lambda * storage.invInertias[indexA];
			if (storage.invInertias[indexB] != 0.0f)
				storage.rotations[indexB] = rotationB + lambda * storage.invInertias[indexB];
		}
		else if (storage.invInertias[indexA] != 0.0f)
			storage.rotations[indexA] = rotationA + positionDelta;
	}

	// NGS position correction for a Prismatic joint: remove the perpendicular
	// separation, restore the relative angle to referenceAngle, then clamp the
	// translation to the limit range. All three use the same row jacobians as the
	// velocity pass so the correction converges at the usual NGS rate.
	private void SolvePrismaticPosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.prismaticJoints.Count)
			return;

		var joint = ref joints.prismaticJoints[meta.poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return;

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		float slop = PhysicsSettings.JointLinearSlop;

		// --- Perpendicular separation ---
		Vector2D positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		Vector2D worldA = positionA + joint.localAnchorA.Rotate(rotationA);

		Vector2D positionB = .Zero;
		float rotationB = 0.0f;
		Vector2D worldB;
		if (hasBodyB)
		{
			positionB = storage.positions[indexB];
			rotationB = storage.rotations[indexB];
			worldB = positionB + joint.localAnchorB.Rotate(rotationB);
		}
		else
			worldB = joint.worldAnchorB;

		Vector2D rA = worldA - positionA;
		Vector2D rB = hasBodyB ? worldB - positionB : .Zero;
		Vector2D d = worldB - worldA;
		Vector2D axis = joint.localAxisA.Rotate(rotationA);
		Vector2D perp = .(axis.y, -axis.x);

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		float perpError = Vector2D.Dot(perp, d);
		if (Math.Abs(perpError) > slop)
		{
			float s1 = Vector2D.Cross(d + rA, perp);
			float s2 = hasBodyB ? Vector2D.Cross(rB, perp) : 0.0f;
			float inverseK = invMassA + invMassB + invInertiaA * s1 * s1 + invInertiaB * s2 * s2;
			if (inverseK > Epsilon)
			{
				float corrected = perpError > 0.0f ? perpError - slop : perpError + slop;
				float limited = Math.Clamp(corrected * jointRecovery, -maxCorrection, maxCorrection);
				float correction = limited / inverseK;

				if (invMassA != 0.0f)
					storage.positions[indexA] = positionA + perp * (correction * invMassA);
				if (invInertiaA != 0.0f)
					storage.rotations[indexA] = rotationA + s1 * correction * invInertiaA;
				if (hasBodyB)
				{
					if (invMassB != 0.0f)
						storage.positions[indexB] = positionB - perp * (correction * invMassB);
					if (invInertiaB != 0.0f)
						storage.rotations[indexB] = rotationB - s2 * correction * invInertiaB;
				}
			}
		}

		// --- Relative angle equality ---
		float currentRotationA = storage.rotations[indexA];
		float currentRotationB = hasBodyB ? storage.rotations[indexB] : 0.0f;
		float angle = hasBodyB
			? currentRotationB - currentRotationA - joint.referenceAngle
			: currentRotationA - joint.referenceAngle;

		float angularSlop = PhysicsSettings.JointAngularSlop;
		float positionDelta = 0.0f;
		if (angle > angularSlop)
			positionDelta = -(angle - angularSlop) * jointRecovery;
		else if (angle < -angularSlop)
			positionDelta = -(angle + angularSlop) * jointRecovery;
		else
			positionDelta = 0.0f;

		if (positionDelta != 0.0f)
		{
			positionDelta = Math.Clamp(positionDelta, -maxCorrection, maxCorrection);
			if (hasBodyB)
			{
				float angularMass = invInertiaA + invInertiaB;
				if (angularMass > Epsilon)
				{
					float lambda = positionDelta / angularMass;
					if (invInertiaA != 0.0f)
						storage.rotations[indexA] = currentRotationA - lambda * invInertiaA;
					if (invInertiaB != 0.0f)
						storage.rotations[indexB] = currentRotationB + lambda * invInertiaB;
				}
			}
			else if (invInertiaA != 0.0f)
				storage.rotations[indexA] = currentRotationA + positionDelta;
		}

		// --- Translation limits ---
		if (!meta.flags.HasFlag(.EnableLimit))
			return;

		positionA = storage.positions[indexA];
		rotationA = storage.rotations[indexA];
		worldA = positionA + joint.localAnchorA.Rotate(rotationA);
		if (hasBodyB)
		{
			positionB = storage.positions[indexB];
			rotationB = storage.rotations[indexB];
			worldB = positionB + joint.localAnchorB.Rotate(rotationB);
		}
		else
			worldB = joint.worldAnchorB;

		rA = worldA - positionA;
		rB = hasBodyB ? worldB - positionB : .Zero;
		d = worldB - worldA;
		axis = joint.localAxisA.Rotate(rotationA);

		float translation = Vector2D.Dot(axis, d);
		float target;
		if (translation > joint.upperTranslation + slop)
			target = joint.upperTranslation;
		else if (translation < joint.lowerTranslation - slop)
			target = joint.lowerTranslation;
		else
			return;

		float error = translation - target;
		float corrected = error > 0.0f ? error - slop : error + slop;
		float a1 = Vector2D.Cross(d + rA, axis);
		float a2 = hasBodyB ? Vector2D.Cross(rB, axis) : 0.0f;
		float axialInverseK = invMassA + invMassB + invInertiaA * a1 * a1 + invInertiaB * a2 * a2;
		if (axialInverseK <= Epsilon)
			return;

		float limited = Math.Clamp(corrected * jointRecovery, -maxCorrection, maxCorrection);
		float axialCorrection = limited / axialInverseK;

		if (invMassA != 0.0f)
			storage.positions[indexA] = positionA + axis * (axialCorrection * invMassA);
		if (invInertiaA != 0.0f)
			storage.rotations[indexA] = rotationA + a1 * axialCorrection * invInertiaA;
		if (hasBodyB)
		{
			if (invMassB != 0.0f)
				storage.positions[indexB] = positionB - axis * (axialCorrection * invMassB);
			if (invInertiaB != 0.0f)
				storage.rotations[indexB] = rotationB - a2 * axialCorrection * invInertiaB;
		}
	}

	// NGS position correction for a Wheel joint: the soft suspension is
	// velocity-only, so only the perpendicular lock is corrected; a rigid
	// suspension (frequency 0) also removes the axial separation.
	private void SolveWheelPosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.wheelJoints.Count)
			return;

		var joint = ref joints.wheelJoints[meta.poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return;

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		Vector2D positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		Vector2D worldA = positionA + joint.localAnchorA.Rotate(rotationA);

		Vector2D positionB = .Zero;
		float rotationB = 0.0f;
		Vector2D worldB;
		if (hasBodyB)
		{
			positionB = storage.positions[indexB];
			rotationB = storage.rotations[indexB];
			worldB = positionB + joint.localAnchorB.Rotate(rotationB);
		}
		else
			worldB = joint.worldAnchorB;

		Vector2D rA = worldA - positionA;
		Vector2D rB = hasBodyB ? worldB - positionB : .Zero;
		Vector2D d = worldB - worldA;
		Vector2D axis = joint.localAxisA.Rotate(rotationA);
		Vector2D perp = .(axis.y, -axis.x);

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		float slop = PhysicsSettings.JointLinearSlop;
		float perpError = Vector2D.Dot(perp, d);
		if (Math.Abs(perpError) > slop)
		{
			float s1 = Vector2D.Cross(d + rA, perp);
			float s2 = hasBodyB ? Vector2D.Cross(rB, perp) : 0.0f;
			float inverseK = invMassA + invMassB + invInertiaA * s1 * s1 + invInertiaB * s2 * s2;
			if (inverseK > Epsilon)
			{
				float corrected = perpError > 0.0f ? perpError - slop : perpError + slop;
				float limited = Math.Clamp(corrected * jointRecovery, -maxCorrection, maxCorrection);
				float correction = limited / inverseK;

				if (invMassA != 0.0f)
					storage.positions[indexA] = positionA + perp * (correction * invMassA);
				if (invInertiaA != 0.0f)
					storage.rotations[indexA] = rotationA + s1 * correction * invInertiaA;
				if (hasBodyB)
				{
					if (invMassB != 0.0f)
						storage.positions[indexB] = positionB - perp * (correction * invMassB);
					if (invInertiaB != 0.0f)
						storage.rotations[indexB] = rotationB - s2 * correction * invInertiaB;
				}
			}
		}

		// A rigid suspension (frequency 0) also closes the axial separation.
		if (joint.frequency <= 0.0f)
		{
			positionA = storage.positions[indexA];
			rotationA = storage.rotations[indexA];
			worldA = positionA + joint.localAnchorA.Rotate(rotationA);
			if (hasBodyB)
			{
				positionB = storage.positions[indexB];
				rotationB = storage.rotations[indexB];
				worldB = positionB + joint.localAnchorB.Rotate(rotationB);
			}
			else
				worldB = joint.worldAnchorB;

			rA = worldA - positionA;
			rB = hasBodyB ? worldB - positionB : .Zero;
			d = worldB - worldA;
			axis = joint.localAxisA.Rotate(rotationA);

			float axialError = Vector2D.Dot(axis, d);
			if (Math.Abs(axialError) > slop)
			{
				float a1 = Vector2D.Cross(d + rA, axis);
				float a2 = hasBodyB ? Vector2D.Cross(rB, axis) : 0.0f;
				float inverseK = invMassA + invMassB + invInertiaA * a1 * a1 + invInertiaB * a2 * a2;
				if (inverseK > Epsilon)
				{
					float corrected = axialError > 0.0f ? axialError - slop : axialError + slop;
					float limited = Math.Clamp(corrected * jointRecovery, -maxCorrection, maxCorrection);
					float correction = limited / inverseK;

					if (invMassA != 0.0f)
						storage.positions[indexA] = positionA + axis * (correction * invMassA);
					if (invInertiaA != 0.0f)
						storage.rotations[indexA] = rotationA + a1 * correction * invInertiaA;
					if (hasBodyB)
					{
						if (invMassB != 0.0f)
							storage.positions[indexB] = positionB - axis * (correction * invMassB);
						if (invInertiaB != 0.0f)
							storage.rotations[indexB] = rotationB - a2 * correction * invInertiaB;
					}
				}
			}
		}
	}

	// NGS position correction for a rigid Weld joint: one 2x2 point correction
	// that makes the anchors coincident, followed by an angular-equality
	// correction that restores referenceAngle. Soft welds never reach this pass.
	private void SolveWeldPosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.weldJoints.Count)
			return;

		var joint = ref joints.weldJoints[meta.poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return;

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		Vector2D positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		Vector2D worldA = positionA + joint.localAnchorA.Rotate(rotationA);

		Vector2D positionB = .Zero;
		float rotationB = 0.0f;
		Vector2D worldB;
		if (hasBodyB)
		{
			positionB = storage.positions[indexB];
			rotationB = storage.rotations[indexB];
			worldB = positionB + joint.localAnchorB.Rotate(rotationB);
		}
		else
			worldB = joint.worldAnchorB;

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		Vector2D error = worldB - worldA;
		float length = error.Length;
		float slop = PhysicsSettings.JointLinearSlop;

		if (length > slop)
		{
			float corrected = length - slop;
			if (corrected > maxCorrection)
				corrected = maxCorrection;
			Vector2D correction = error * (corrected * jointRecovery / length);

			Vector2D rA = worldA - positionA;
			Vector2D rB = hasBodyB ? worldB - positionB : .Zero;

			float k11 = invMassA + invMassB + invInertiaA * rA.y * rA.y + invInertiaB * rB.y * rB.y;
			float k22 = invMassA + invMassB + invInertiaA * rA.x * rA.x + invInertiaB * rB.x * rB.x;
			float k12 = -invInertiaA * rA.x * rA.y - invInertiaB * rB.x * rB.y;
			float det = k11 * k22 - k12 * k12;

			if (Math.Abs(det) > Epsilon)
			{
				float impulseX = -(k22 * correction.x - k12 * correction.y) / det;
				float impulseY = -(-k12 * correction.x + k11 * correction.y) / det;
				Vector2D impulse = .(impulseX, impulseY);

				if (invMassA != 0.0f)
					storage.positions[indexA] = positionA - impulse * invMassA;
				if (invInertiaA != 0.0f)
					storage.rotations[indexA] = rotationA - Vector2D.Cross(rA, impulse) * invInertiaA;

				if (hasBodyB)
				{
					if (invMassB != 0.0f)
						storage.positions[indexB] = positionB + impulse * invMassB;
					if (invInertiaB != 0.0f)
						storage.rotations[indexB] = rotationB + Vector2D.Cross(rB, impulse) * invInertiaB;
				}
			}
		}

		// Angular equality at referenceAngle.
		float currentRotationA = storage.rotations[indexA];
		float currentRotationB = hasBodyB ? storage.rotations[indexB] : 0.0f;
		float angle = hasBodyB
			? currentRotationB - currentRotationA - joint.referenceAngle
			: currentRotationA - joint.referenceAngle;

		float angularSlop = PhysicsSettings.JointAngularSlop;
		float positionDelta = 0.0f;
		if (angle > angularSlop)
			positionDelta = -((angle - angularSlop) * jointRecovery);
		else if (angle < -angularSlop)
			positionDelta = -((angle + angularSlop) * jointRecovery);
		else
			return;

		if (positionDelta > maxCorrection)
			positionDelta = maxCorrection;
		else if (positionDelta < -maxCorrection)
			positionDelta = -maxCorrection;

		if (hasBodyB)
		{
			float angularMass = invInertiaA + invInertiaB;
			if (angularMass <= Epsilon)
				return;
			float lambda = positionDelta / angularMass;
			if (invInertiaA != 0.0f)
				storage.rotations[indexA] = currentRotationA - lambda * invInertiaA;
			if (invInertiaB != 0.0f)
				storage.rotations[indexB] = currentRotationB + lambda * invInertiaB;
		}
		else if (invInertiaA != 0.0f)
			storage.rotations[indexA] = currentRotationA + positionDelta;
	}

	// NGS position correction for a Revolute joint: one 2x2 point correction that
	// makes the anchors coincident, followed by a hard angle-limit correction.
	// Soft limits are velocity-only and therefore skip this pass.
	private void SolveRevolutePosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.revoluteJoints.Count)
			return;

		var joint = ref joints.revoluteJoints[meta.poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return;

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		Vector2D positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		Vector2D worldA = positionA + joint.localAnchorA.Rotate(rotationA);

		Vector2D positionB = .Zero;
		float rotationB = 0.0f;
		Vector2D worldB;
		if (hasBodyB)
		{
			positionB = storage.positions[indexB];
			rotationB = storage.rotations[indexB];
			worldB = positionB + joint.localAnchorB.Rotate(rotationB);
		}
		else
			worldB = joint.worldAnchorB;

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		Vector2D error = worldB - worldA;
		float length = error.Length;
		float slop = PhysicsSettings.JointLinearSlop;

		if (length > slop)
		{
			float corrected = length - slop;
			if (corrected > maxCorrection)
				corrected = maxCorrection;
			Vector2D correction = error * (corrected * jointRecovery / length);

			Vector2D rA = worldA - positionA;
			Vector2D rB = hasBodyB ? worldB - positionB : .Zero;

			float k11 = invMassA + invMassB + invInertiaA * rA.y * rA.y + invInertiaB * rB.y * rB.y;
			float k22 = invMassA + invMassB + invInertiaA * rA.x * rA.x + invInertiaB * rB.x * rB.x;
			float k12 = -invInertiaA * rA.x * rA.y - invInertiaB * rB.x * rB.y;
			float det = k11 * k22 - k12 * k12;

			if (Math.Abs(det) > Epsilon)
			{
				float impulseX = -(k22 * correction.x - k12 * correction.y) / det;
				float impulseY = -(-k12 * correction.x + k11 * correction.y) / det;
				Vector2D impulse = .(impulseX, impulseY);

				if (invMassA != 0.0f)
					storage.positions[indexA] = positionA - impulse * invMassA;
				if (invInertiaA != 0.0f)
					storage.rotations[indexA] = rotationA - Vector2D.Cross(rA, impulse) * invInertiaA;

				if (hasBodyB)
				{
					if (invMassB != 0.0f)
						storage.positions[indexB] = positionB + impulse * invMassB;
					if (invInertiaB != 0.0f)
						storage.rotations[indexB] = rotationB + Vector2D.Cross(rB, impulse) * invInertiaB;
				}
			}
		}

		if (!meta.flags.HasFlag(.EnableLimit) || joint.frequency > 0.0f)
			return;

		float currentRotationA = storage.rotations[indexA];
		float currentRotationB = hasBodyB ? storage.rotations[indexB] : 0.0f;
		float angle = hasBodyB
			? currentRotationB - currentRotationA - joint.referenceAngle
			: currentRotationA - joint.referenceAngle;

		float angularSlop = PhysicsSettings.JointAngularSlop;
		float positionDelta = 0.0f;
		if (angle < joint.lowerAngle - angularSlop)
			positionDelta = -((angle - joint.lowerAngle) + angularSlop) * jointRecovery;
		else if (angle > joint.upperAngle + angularSlop)
			positionDelta = -((angle - joint.upperAngle) - angularSlop) * jointRecovery;
		else
			return;

		if (positionDelta > maxCorrection)
			positionDelta = maxCorrection;
		else if (positionDelta < -maxCorrection)
			positionDelta = -maxCorrection;

		if (hasBodyB)
		{
			float angularMass = invInertiaA + invInertiaB;
			if (angularMass <= Epsilon)
				return;
			float lambda = positionDelta / angularMass;
			if (invInertiaA != 0.0f)
				storage.rotations[indexA] = currentRotationA - lambda * invInertiaA;
			if (invInertiaB != 0.0f)
				storage.rotations[indexB] = currentRotationB + lambda * invInertiaB;
		}
		else if (invInertiaA != 0.0f)
			storage.rotations[indexA] = currentRotationA + positionDelta;
	}

	// NGS position correction for a RotaryLimit: remove the angle error beyond
	// JointAngularSlop and distribute it by inverse inertia. World-anchored
	// joints rotate body A directly.
	private void SolveRotaryLimitPosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.auxJoints.Count)
			return;
		if (!meta.flags.HasFlag(.EnableLimit))
			return;

		var joint = ref joints.auxJoints[meta.poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return;

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		float currentRotationA = storage.rotations[indexA];
		float currentRotationB = hasBodyB ? storage.rotations[indexB] : 0.0f;
		float relativeAngle = hasBodyB ? currentRotationB - currentRotationA : currentRotationA;
		float angle = relativeAngle - joint.referenceAngle;

		float angularSlop = PhysicsSettings.JointAngularSlop;
		float positionDelta = 0.0f;
		if (angle < joint.lowerAngle - angularSlop)
			positionDelta = -((angle - joint.lowerAngle) + angularSlop) * jointRecovery;
		else if (angle > joint.upperAngle + angularSlop)
			positionDelta = -((angle - joint.upperAngle) - angularSlop) * jointRecovery;
		else
			return;

		if (positionDelta > maxCorrection)
			positionDelta = maxCorrection;
		else if (positionDelta < -maxCorrection)
			positionDelta = -maxCorrection;

		if (hasBodyB)
		{
			float angularMass = storage.invInertias[indexA] + storage.invInertias[indexB];
			if (angularMass <= Epsilon)
				return;
			float lambda = positionDelta / angularMass;
			if (storage.invInertias[indexA] != 0.0f)
				storage.rotations[indexA] = currentRotationA - lambda * storage.invInertias[indexA];
			if (storage.invInertias[indexB] != 0.0f)
				storage.rotations[indexB] = currentRotationB + lambda * storage.invInertias[indexB];
		}
		else if (storage.invInertias[indexA] != 0.0f)
			storage.rotations[indexA] = currentRotationA + positionDelta;
	}

	// Writes accumulated impulses back into the typed pools, evaluates reaction
	// force/torque and collects break events. Runs serially after the velocity
	// solve and is part of the deterministic publish phase.
	public void Publish(BodyStorage storage, JointStorage joints, float deltaTime, JointEventBuffer events)
	{
		for (int jointIndex = 0; jointIndex < joints.metas.Count; jointIndex++)
		{
			JointMeta meta = joints.metas[jointIndex];
			if (!meta.active)
				continue;

			bool hasRow = jointIndex < rowCounts.Count && rowCounts[jointIndex] > 0
				&& jointIndex < rowStarts.Count && rowStarts[jointIndex] >= 0;
			float impulse = hasRow ? rows[rowStarts[jointIndex]].accumulatedImpulse : 0.0f;

			float force = (hasRow && deltaTime > 0.0f) ? Math.Abs(impulse) / deltaTime : 0.0f;
			float torque = 0.0f;

			if (meta.type == .Distance && meta.poolIndex >= 0 && meta.poolIndex < joints.distanceJoints.Count)
			{
				var joint = ref joints.distanceJoints[meta.poolIndex];
				joint.impulse = impulse;
				joint.reactionImpulse = impulse;
			}
			else if (meta.type == .Revolute && meta.poolIndex >= 0 && meta.poolIndex < joints.revoluteJoints.Count)
			{
				var joint = ref joints.revoluteJoints[meta.poolIndex];
				Vector2D pointImpulse = .Zero;
				float lowerImpulse = 0.0f;
				float upperImpulse = 0.0f;
				float motorImpulse = 0.0f;

				if (hasRow)
				{
					int rowStart = rowStarts[jointIndex];
					int rowEnd = rowStart + rowCounts[jointIndex];
					if (rowEnd > rows.Count)
						rowEnd = rows.Count;
					for (int r = rowStart; r < rowEnd; r++)
					{
						uint8 role = rowInfos[r].mode;
						float accumulated = rows[r].accumulatedImpulse;
						switch (role)
						{
						case RolePointX:
							pointImpulse.x = accumulated;
						case RolePointY:
							pointImpulse.y = accumulated;
						case RoleLimitLower:
							lowerImpulse = accumulated;
						case RoleLimitUpper:
							upperImpulse = accumulated;
						case RoleMotor:
							motorImpulse = accumulated;
						default:
							break;
						}
					}
				}

				joint.pointImpulse = pointImpulse;
				joint.lowerImpulse = lowerImpulse;
				joint.upperImpulse = upperImpulse;
				joint.motorImpulse = motorImpulse;
				joint.reactionImpulse = pointImpulse.Length;
				joint.reactionTorqueImpulse = Math.Abs(lowerImpulse) + Math.Abs(upperImpulse) + Math.Abs(motorImpulse);

				if (deltaTime > 0.0f)
				{
					force = joint.reactionImpulse / deltaTime;
					torque = joint.reactionTorqueImpulse / deltaTime;
				}
				else
				{
					force = 0.0f;
					torque = 0.0f;
				}
			}
			else if (meta.type == .Prismatic && meta.poolIndex >= 0 && meta.poolIndex < joints.prismaticJoints.Count)
			{
				var joint = ref joints.prismaticJoints[meta.poolIndex];
				float perpImpulse = 0.0f;
				float angularImpulse = 0.0f;
				float lowerImpulse = 0.0f;
				float upperImpulse = 0.0f;
				float motorImpulse = 0.0f;

				if (hasRow)
				{
					int rowStart = rowStarts[jointIndex];
					int rowEnd = rowStart + rowCounts[jointIndex];
					if (rowEnd > rows.Count)
						rowEnd = rows.Count;
					for (int r = rowStart; r < rowEnd; r++)
					{
						float accumulated = rows[r].accumulatedImpulse;
						switch (rowInfos[r].mode)
						{
						case RolePrismaticPerp:
							perpImpulse = accumulated;
						case RolePrismaticAngular:
							angularImpulse = accumulated;
						case RoleLimitLower:
							lowerImpulse = accumulated;
						case RoleLimitUpper:
							upperImpulse = accumulated;
						case RoleMotor:
							motorImpulse = accumulated;
						default:
							break;
						}
					}
				}

				joint.perpImpulse = perpImpulse;
				joint.angularImpulse = angularImpulse;
				joint.lowerImpulse = lowerImpulse;
				joint.upperImpulse = upperImpulse;
				joint.motorImpulse = motorImpulse;

				float axialImpulse = Math.Abs(lowerImpulse) + Math.Abs(upperImpulse) + Math.Abs(motorImpulse);
				joint.reactionImpulse = Math.Sqrt(perpImpulse * perpImpulse + axialImpulse * axialImpulse);
				joint.reactionTorqueImpulse = Math.Abs(angularImpulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = deltaTime > 0.0f ? joint.reactionTorqueImpulse / deltaTime : 0.0f;
			}
			else if (meta.type == .Wheel && meta.poolIndex >= 0 && meta.poolIndex < joints.wheelJoints.Count)
			{
				var joint = ref joints.wheelJoints[meta.poolIndex];
				float perpImpulse = 0.0f;
				float springImpulse = 0.0f;
				float motorImpulse = 0.0f;

				if (hasRow)
				{
					int rowStart = rowStarts[jointIndex];
					int rowEnd = rowStart + rowCounts[jointIndex];
					if (rowEnd > rows.Count)
						rowEnd = rows.Count;
					for (int r = rowStart; r < rowEnd; r++)
					{
						float accumulated = rows[r].accumulatedImpulse;
						switch (rowInfos[r].mode)
						{
						case RoleWheelPerp:
							perpImpulse = accumulated;
						case RoleSpring:
							springImpulse = accumulated;
						case RoleMotor:
							motorImpulse = accumulated;
						default:
							break;
						}
					}
				}

				joint.perpImpulse = perpImpulse;
				joint.springImpulse = springImpulse;
				joint.motorImpulse = motorImpulse;
				joint.reactionImpulse = Math.Sqrt(perpImpulse * perpImpulse + springImpulse * springImpulse);
				joint.reactionTorqueImpulse = Math.Abs(motorImpulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = deltaTime > 0.0f ? joint.reactionTorqueImpulse / deltaTime : 0.0f;
			}
			else if (meta.type == .Weld && meta.poolIndex >= 0 && meta.poolIndex < joints.weldJoints.Count)
			{
				var joint = ref joints.weldJoints[meta.poolIndex];
				Vector2D pointImpulse = .Zero;
				float angularImpulse = 0.0f;

				if (hasRow)
				{
					int rowStart = rowStarts[jointIndex];
					int rowEnd = rowStart + rowCounts[jointIndex];
					if (rowEnd > rows.Count)
						rowEnd = rows.Count;
					for (int r = rowStart; r < rowEnd; r++)
					{
						float accumulated = rows[r].accumulatedImpulse;
						switch (rowInfos[r].mode)
						{
						case RolePointX:
							pointImpulse.x = accumulated;
						case RolePointY:
							pointImpulse.y = accumulated;
						case RoleAngular:
							angularImpulse = accumulated;
						default:
							break;
						}
					}
				}

				joint.pointImpulse = pointImpulse;
				joint.angularImpulse = angularImpulse;
				joint.reactionImpulse = pointImpulse.Length;
				joint.reactionTorqueImpulse = Math.Abs(angularImpulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = deltaTime > 0.0f ? joint.reactionTorqueImpulse / deltaTime : 0.0f;
			}
			else if (meta.type == .Friction && meta.poolIndex >= 0 && meta.poolIndex < joints.frictionJoints.Count)
			{
				var joint = ref joints.frictionJoints[meta.poolIndex];
				Vector2D linearImpulse = .Zero;
				float angularImpulse = 0.0f;

				if (hasRow)
				{
					int rowStart = rowStarts[jointIndex];
					int rowEnd = rowStart + rowCounts[jointIndex];
					if (rowEnd > rows.Count)
						rowEnd = rows.Count;
					for (int r = rowStart; r < rowEnd; r++)
					{
						float accumulated = rows[r].accumulatedImpulse;
						switch (rowInfos[r].mode)
						{
						case RolePointX:
							linearImpulse.x = accumulated;
						case RolePointY:
							linearImpulse.y = accumulated;
						case RoleAngular:
							angularImpulse = accumulated;
						default:
							break;
						}
					}
				}

				joint.linearImpulse = linearImpulse;
				joint.angularImpulse = angularImpulse;
				joint.reactionImpulse = linearImpulse.Length;
				joint.reactionTorqueImpulse = Math.Abs(angularImpulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = deltaTime > 0.0f ? joint.reactionTorqueImpulse / deltaTime : 0.0f;
			}
			else if (meta.type == .Motor && meta.poolIndex >= 0 && meta.poolIndex < joints.motorJoints.Count)
			{
				var joint = ref joints.motorJoints[meta.poolIndex];
				Vector2D linearImpulse = .Zero;
				float angularImpulse = 0.0f;

				if (hasRow)
				{
					int rowStart = rowStarts[jointIndex];
					int rowEnd = rowStart + rowCounts[jointIndex];
					if (rowEnd > rows.Count)
						rowEnd = rows.Count;
					for (int r = rowStart; r < rowEnd; r++)
					{
						float accumulated = rows[r].accumulatedImpulse;
						switch (rowInfos[r].mode)
						{
						case RolePointX:
							linearImpulse.x = accumulated;
						case RolePointY:
							linearImpulse.y = accumulated;
						case RoleAngular:
							angularImpulse = accumulated;
						default:
							break;
						}
					}
				}

				joint.linearImpulse = linearImpulse;
				joint.angularImpulse = angularImpulse;
				joint.reactionImpulse = linearImpulse.Length;
				joint.reactionTorqueImpulse = Math.Abs(angularImpulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = deltaTime > 0.0f ? joint.reactionTorqueImpulse / deltaTime : 0.0f;
			}
			else if (meta.type == .Pulley && meta.poolIndex >= 0 && meta.poolIndex < joints.pulleyJoints.Count)
			{
				var joint = ref joints.pulleyJoints[meta.poolIndex];
				joint.impulse = impulse;
				joint.reactionImpulse = Math.Abs(impulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = 0.0f;
			}
			else if (meta.type == .Gear && meta.poolIndex >= 0 && meta.poolIndex < joints.gearJoints.Count)
			{
				var joint = ref joints.gearJoints[meta.poolIndex];
				joint.impulse = impulse;
				joint.reactionImpulse = Math.Abs(impulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = 0.0f;
			}
			else if (meta.type == .Groove && meta.poolIndex >= 0 && meta.poolIndex < joints.grooveJoints.Count)
			{
				var joint = ref joints.grooveJoints[meta.poolIndex];
				float perpImpulse = 0.0f;
				float axialImpulse = 0.0f;

				if (hasRow)
				{
					int rowStart = rowStarts[jointIndex];
					int rowEnd = rowStart + rowCounts[jointIndex];
					if (rowEnd > rows.Count)
						rowEnd = rows.Count;
					for (int r = rowStart; r < rowEnd; r++)
					{
						float accumulated = rows[r].accumulatedImpulse;
						switch (rowInfos[r].mode)
						{
						case RoleGroovePerp:
							perpImpulse = accumulated;
						case RoleGrooveAxial:
							axialImpulse = accumulated;
						default:
							break;
						}
					}
				}

				joint.perpImpulse = perpImpulse;
				joint.axialImpulse = axialImpulse;
				joint.reactionImpulse = Math.Sqrt(perpImpulse * perpImpulse + axialImpulse * axialImpulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = 0.0f;
			}
			else if (meta.type == .Ratchet && meta.poolIndex >= 0 && meta.poolIndex < joints.ratchetJoints.Count)
			{
				var joint = ref joints.ratchetJoints[meta.poolIndex];
				joint.impulse = hasRow ? impulse : 0.0f;
				joint.reactionTorqueImpulse = Math.Abs(joint.impulse);
				force = 0.0f;
				torque = deltaTime > 0.0f ? joint.reactionTorqueImpulse / deltaTime : 0.0f;
			}
			else if (meta.type == .Generic && meta.poolIndex >= 0 && meta.poolIndex < joints.genericJoints.Count)
			{
				var joint = ref joints.genericJoints[meta.poolIndex];
				Vector2D linearImpulse = .Zero;
				float angularImpulse = 0.0f;

				if (hasRow)
				{
					int rowStart = rowStarts[jointIndex];
					int rowEnd = rowStart + rowCounts[jointIndex];
					if (rowEnd > rows.Count)
						rowEnd = rows.Count;
					for (int r = rowStart; r < rowEnd; r++)
					{
						float accumulated = rows[r].accumulatedImpulse;
						switch (rowInfos[r].mode)
						{
						case RoleGenericX:
							linearImpulse.x = accumulated;
						case RoleGenericY:
							linearImpulse.y = accumulated;
						case RoleGenericAngular:
							angularImpulse = accumulated;
						default:
							break;
						}
					}
				}

				joint.linearImpulse = linearImpulse;
				joint.angularImpulse = angularImpulse;
				joint.reactionImpulse = linearImpulse.Length;
				joint.reactionTorqueImpulse = Math.Abs(angularImpulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = deltaTime > 0.0f ? joint.reactionTorqueImpulse / deltaTime : 0.0f;
			}
			else if (meta.type == .Mouse && meta.poolIndex >= 0 && meta.poolIndex < joints.mouseJoints.Count)
			{
				var joint = ref joints.mouseJoints[meta.poolIndex];
				Vector2D pointImpulse = .Zero;

				if (hasRow)
				{
					int rowStart = rowStarts[jointIndex];
					int rowEnd = rowStart + rowCounts[jointIndex];
					if (rowEnd > rows.Count)
						rowEnd = rows.Count;
					for (int r = rowStart; r < rowEnd; r++)
					{
						if (rowInfos[r].mode == MouseRowX)
							pointImpulse.x = rows[r].accumulatedImpulse;
						else
							pointImpulse.y = rows[r].accumulatedImpulse;
					}
				}

				joint.pointImpulse = pointImpulse;
				joint.reactionImpulse = pointImpulse.Length;
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = 0.0f;
			}
			else if ((meta.type == .DampedRotarySpring || meta.type == .RotaryLimit || meta.type == .SimpleMotor)
				&& meta.poolIndex >= 0 && meta.poolIndex < joints.auxJoints.Count)
			{
				var joint = ref joints.auxJoints[meta.poolIndex];
				float springImpulse = 0.0f;
				float lowerImpulse = 0.0f;
				float upperImpulse = 0.0f;
				float motorImpulse = 0.0f;

				if (hasRow)
				{
					int rowStart = rowStarts[jointIndex];
					int rowEnd = rowStart + rowCounts[jointIndex];
					if (rowEnd > rows.Count)
						rowEnd = rows.Count;
					for (int r = rowStart; r < rowEnd; r++)
					{
						float accumulated = rows[r].accumulatedImpulse;
						switch (rowInfos[r].mode)
						{
						case RoleSpring:
							springImpulse = accumulated;
						case RoleLimitLower:
							lowerImpulse = accumulated;
						case RoleLimitUpper:
							upperImpulse = accumulated;
						case RoleMotor:
							motorImpulse = accumulated;
						default:
							break;
						}
					}
				}

				switch (meta.type)
				{
				case .DampedRotarySpring:
					joint.springImpulse = springImpulse;
					joint.reactionTorqueImpulse = Math.Abs(springImpulse);
				case .RotaryLimit:
					joint.lowerImpulse = lowerImpulse;
					joint.upperImpulse = upperImpulse;
					joint.reactionTorqueImpulse = Math.Abs(lowerImpulse) + Math.Abs(upperImpulse);
				case .SimpleMotor:
					joint.motorImpulse = motorImpulse;
					joint.reactionTorqueImpulse = Math.Abs(motorImpulse);
				default:
					break;
				}

				// Angular-only joints have no linear reaction.
				force = 0.0f;
				torque = deltaTime > 0.0f ? joint.reactionTorqueImpulse / deltaTime : 0.0f;
			}

			meta.reactionForce = force;
			meta.reactionTorque = torque;

			if (meta.flags.HasFlag(.Breakable) && (force > meta.breakForce || torque > meta.breakTorque))
				events.Add(.((uint32)jointIndex, meta.generation), force, torque);

			joints.metas[jointIndex] = meta;
		}
	}

	public int GetBufferCapacity()
	{
		return rows.Capacity + rowInfos.Capacity + rowStarts.Capacity
			+ rowCounts.Capacity + assemblyOrder.Capacity;
	}
}


// ---------------------------------------------------------------------------
// src/Joints/JointStorage.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Metadata shared by every joint type. Typed tuning data lives in the matching
// per-type pool (poolIndex), exactly like ShapeStorage. The two intrusive links
// place the joint in its bodyA and bodyB lists; BodyStorage.firstJointIndices
// stores the heads, so a joint between two bodies is reachable from either one.
[System.Reflect(.NonStaticFields)]
public struct JointMeta
{
	public JointType type;
	public BodyId bodyA;
	public BodyId bodyB;              // Invalid = anchored to the world point
	public int poolIndex;
	public int nextJointIndexA;
	public int nextJointIndexB;
	public uint32 generation;
	public bool active;
	public JointFlags flags;
	public float breakForce;          // float.MaxValue = unbreakable
	public float breakTorque;
	public float reactionForce;       // |accumulated impulse| / dt, last tick
	public float reactionTorque;
}

// Deterministic joint storage: a shared JointMeta slot array plus one typed pool
// per joint type. Slots are reused through a LIFO free list; generations make
// stale JointIds harmless. All per-body relationships are maintained here so the
// broadphase (collideConnected), the wake pass and the sleep islands can walk
// them without touching the typed pools.
public class JointStorage
{
	// (1e-5 m)^2: a shorter groove has no usable axis.
	const float MinGrooveLengthSquared = 0.0000001f;

	public BodyStorage bodies;

	public List<JointMeta> metas = new .() ~ delete _;
	public List<DistanceJoint> distanceJoints = new .() ~ delete _;
	public List<RevoluteJoint> revoluteJoints = new .() ~ delete _;
	public List<PrismaticJoint> prismaticJoints = new .() ~ delete _;
	public List<WheelJoint> wheelJoints = new .() ~ delete _;
	public List<MouseJoint> mouseJoints = new .() ~ delete _;
	public List<AuxJoint> auxJoints = new .() ~ delete _;
	public List<WeldJoint> weldJoints = new .() ~ delete _;
	public List<FrictionJoint> frictionJoints = new .() ~ delete _;
	public List<MotorJoint> motorJoints = new .() ~ delete _;
	public List<PulleyJoint> pulleyJoints = new .() ~ delete _;
	public List<GearJoint> gearJoints = new .() ~ delete _;
	public List<GrooveJoint> grooveJoints = new .() ~ delete _;
	public List<RatchetJoint> ratchetJoints = new .() ~ delete _;
	public List<GenericJoint> genericJoints = new .() ~ delete _;

	public List<int> freeMetas = new .() ~ delete _;
	// World-scoped never-reused joint token per slot, assigned at ReserveSlot.
	public List<uint32> tokens = new .() ~ delete _;
	public List<int> freeDistanceJoints = new .() ~ delete _;
	public List<int> freeRevoluteJoints = new .() ~ delete _;
	public List<int> freePrismaticJoints = new .() ~ delete _;
	public List<int> freeWheelJoints = new .() ~ delete _;
	public List<int> freeMouseJoints = new .() ~ delete _;
	public List<int> freeAuxJoints = new .() ~ delete _;
	public List<int> freeWeldJoints = new .() ~ delete _;
	public List<int> freeFrictionJoints = new .() ~ delete _;
	public List<int> freeMotorJoints = new .() ~ delete _;
	public List<int> freePulleyJoints = new .() ~ delete _;
	public List<int> freeGearJoints = new .() ~ delete _;
	public List<int> freeGrooveJoints = new .() ~ delete _;
	public List<int> freeRatchetJoints = new .() ~ delete _;
	public List<int> freeGenericJoints = new .() ~ delete _;

	// Scratch list used by DestroyJointsOfBody, kept so body destruction does
	// not allocate in steady state.
	private List<int> destroyScratch = new .() ~ delete _;

	// Gear joints that reference a joint being destroyed. Filled in ascending
	// joint-slot order so dependent destruction is deterministic.
	private List<JointId> dependentGears = new .() ~ delete _;

	public this(BodyStorage bodies)
	{
		this.bodies = bodies;
	}

	public int SlotCount => metas.Count;

	public int GetActiveJointCount()
	{
		int count = 0;
		for (int i = 0; i < metas.Count; i++)
		{
			if (metas[i].active)
				count++;
		}
		return count;
	}

	public bool IsValid(JointId id)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return false;
		return metas[index].active && metas[index].generation == id.generation;
	}

	public bool TryGetMeta(JointId id, out int index)
	{
		index = (int)id.index;
		if (!IsValid(id))
			return false;
		return true;
	}

	// Reserves a slot with a fresh generation without activating it. Queued
	// CreateJoint commands carry this pre-assigned handle so lockstep peers agree
	// on the id before the joint exists.
	public JointId ReserveSlot()
	{
		int index;
		if (freeMetas.Count > 0)
			index = freeMetas.PopBack();
		else
		{
			index = metas.Count;
			JointMeta fresh = default;
			metas.Add(fresh);
		}
		while (tokens.Count < metas.Count)
			tokens.Add(0);
		tokens[index] = TokenSource.Next();

		JointMeta meta = default;
		meta.bodyA = BodyId.Invalid;
		meta.bodyB = BodyId.Invalid;
		meta.poolIndex = -1;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = metas[index].generation;
		meta.generation++;
		if (meta.generation == 0)
			meta.generation = 1;
		meta.type = .None;
		meta.active = false;
		metas[index] = meta;
		return .((uint32)index, meta.generation);
	}

	public JointId CreateDistanceJoint(DistanceJointDef def)
	{
		JointId id = ReserveSlot();
		ApplyCreateJoint(id, def);
		return id;
	}

	// Fills a previously reserved slot. Bad handles (invalid bodyA, stale id)
	// release the slot again and leave the storage unchanged.
	public void ApplyCreateJoint(JointId id, DistanceJointDef def)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return;
		if (metas[index].generation != id.generation)
			return;
		if (metas[index].active || metas[index].type != .None)
			return;

		int bodyIndexA;
		if (!bodies.TryGetIndex(def.bodyA, out bodyIndexA))
		{
			freeMetas.Add(index);
			return;
		}

		int bodyIndexB = -1;
		bool hasBodyB = bodies.TryGetIndex(def.bodyB, out bodyIndexB);
		if (hasBodyB && bodyIndexB == bodyIndexA)
		{
			// A joint between a body and itself is meaningless.
			freeMetas.Add(index);
			return;
		}

		Vector2D anchorA = bodies.positions[bodyIndexA]
			+ def.localAnchorA.Rotate(bodies.rotations[bodyIndexA]);
		Vector2D anchorB;
		if (hasBodyB)
			anchorB = bodies.positions[bodyIndexB] + def.localAnchorB.Rotate(bodies.rotations[bodyIndexB]);
		else
			anchorB = def.worldAnchorB;

		float anchorDistance = (anchorB - anchorA).Length;
		float restLength = def.restLength >= 0.0f ? def.restLength : anchorDistance;
		float minLength = restLength;
		float maxLength = restLength;
		if (def.hasLengthBounds)
		{
			minLength = def.minLength >= 0.0f ? def.minLength : 0.0f;
			maxLength = def.maxLength >= 0.0f ? def.maxLength : restLength;
			if (maxLength < minLength)
				maxLength = minLength;
		}

		int poolIndex = AllocateDistanceSlot();
		DistanceJoint joint = default;
		joint.localAnchorA = def.localAnchorA;
		joint.localAnchorB = def.localAnchorB;
		joint.worldAnchorB = def.worldAnchorB;
		joint.minLength = minLength;
		joint.maxLength = maxLength;
		joint.restLength = restLength;
		joint.frequency = def.frequency > 0.0f ? def.frequency : 0.0f;
		joint.dampingRatio = def.dampingRatio;
		distanceJoints[poolIndex] = joint;

		JointFlags flags = .Enabled;
		if (def.collideConnected)
			flags = flags | .CollideConnected;
		if (def.useSpring && def.frequency > 0.0f)
			flags = flags | .UseSpring;
		if (def.breakable)
			flags = flags | .Breakable;
		if (!hasBodyB)
			flags = flags | .IsWorldAnchor;
		if (!def.enabled)
			flags = (JointFlags)((uint16)flags & ~(uint16)JointFlags.Enabled);

		JointMeta meta = default;
		meta.type = .Distance;
		meta.bodyA = def.bodyA;
		meta.bodyB = hasBodyB ? def.bodyB : BodyId.Invalid;
		meta.poolIndex = poolIndex;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = id.generation;
		meta.active = true;
		meta.flags = flags;
		meta.breakForce = def.breakable ? def.breakForce : float.MaxValue;
		meta.breakTorque = def.breakable ? def.breakTorque : float.MaxValue;
		metas[index] = meta;

		AttachToChain(index, bodyIndexA);
		if (hasBodyB)
			AttachToChain(index, bodyIndexB);
	}

	public JointId CreateRevoluteJoint(RevoluteJointDef def)
	{
		JointId id = ReserveSlot();
		ApplyCreateRevoluteJoint(id, def);
		return id;
	}

	// Fills a reserved slot with a Revolute joint. The reference angle is captured
	// from the current body rotations unless the def supplies one explicitly.
	public void ApplyCreateRevoluteJoint(JointId id, RevoluteJointDef def)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return;
		if (metas[index].generation != id.generation)
			return;
		if (metas[index].active || metas[index].type != .None)
			return;

		int bodyIndexA;
		if (!bodies.TryGetIndex(def.bodyA, out bodyIndexA))
		{
			freeMetas.Add(index);
			return;
		}

		int bodyIndexB = -1;
		bool hasBodyB = bodies.TryGetIndex(def.bodyB, out bodyIndexB);
		if (hasBodyB && bodyIndexB == bodyIndexA)
		{
			freeMetas.Add(index);
			return;
		}

		float referenceAngle;
		if (def.captureReferenceAngle)
		{
			if (hasBodyB)
				referenceAngle = bodies.rotations[bodyIndexB] - bodies.rotations[bodyIndexA];
			else
				referenceAngle = bodies.rotations[bodyIndexA];
		}
		else
			referenceAngle = def.referenceAngle;

		float lowerAngle = def.lowerAngle;
		float upperAngle = def.upperAngle;
		if (upperAngle < lowerAngle)
		{
			float swap = lowerAngle;
			lowerAngle = upperAngle;
			upperAngle = swap;
		}

		int poolIndex = AllocateRevoluteSlot();
		RevoluteJoint joint = default;
		joint.localAnchorA = def.localAnchorA;
		joint.localAnchorB = def.localAnchorB;
		joint.worldAnchorB = def.worldAnchorB;
		joint.referenceAngle = referenceAngle;
		joint.lowerAngle = lowerAngle;
		joint.upperAngle = upperAngle;
		joint.motorSpeed = def.enableMotor ? def.motorSpeed : 0.0f;
		joint.maxMotorTorque = def.maxMotorTorque > 0.0f ? def.maxMotorTorque : 0.0f;
		joint.frequency = def.frequency > 0.0f ? def.frequency : 0.0f;
		joint.dampingRatio = def.dampingRatio;
		revoluteJoints[poolIndex] = joint;

		JointFlags flags = .Enabled;
		if (def.collideConnected)
			flags = flags | .CollideConnected;
		if (def.enableLimit)
			flags = flags | .EnableLimit;
		if (def.enableMotor)
			flags = flags | .EnableMotor;
		if (def.breakable)
			flags = flags | .Breakable;
		if (!hasBodyB)
			flags = flags | .IsWorldAnchor;
		if (!def.enabled)
			flags = (JointFlags)((uint16)flags & ~(uint16)JointFlags.Enabled);

		JointMeta meta = default;
		meta.type = .Revolute;
		meta.bodyA = def.bodyA;
		meta.bodyB = hasBodyB ? def.bodyB : BodyId.Invalid;
		meta.poolIndex = poolIndex;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = id.generation;
		meta.active = true;
		meta.flags = flags;
		meta.breakForce = def.breakable ? def.breakForce : float.MaxValue;
		meta.breakTorque = def.breakable ? def.breakTorque : float.MaxValue;
		metas[index] = meta;

		AttachToChain(index, bodyIndexA);
		if (hasBodyB)
			AttachToChain(index, bodyIndexB);
	}

	public JointId CreatePrismaticJoint(PrismaticJointDef def)
	{
		JointId id = ReserveSlot();
		ApplyCreatePrismaticJoint(id, def);
		return id;
	}

	// Fills a reserved slot with a Prismatic (slider) joint. The reference angle
	// and the axis are captured from the current body transforms; limits are
	// normalized so lower <= upper, and the local axis is normalized with a
	// deterministic fallback when the def carries a zero axis.
	public void ApplyCreatePrismaticJoint(JointId id, PrismaticJointDef def)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return;
		if (metas[index].generation != id.generation)
			return;
		if (metas[index].active || metas[index].type != .None)
			return;

		int bodyIndexA;
		if (!bodies.TryGetIndex(def.bodyA, out bodyIndexA))
		{
			freeMetas.Add(index);
			return;
		}

		int bodyIndexB = -1;
		bool hasBodyB = bodies.TryGetIndex(def.bodyB, out bodyIndexB);
		if (hasBodyB && bodyIndexB == bodyIndexA)
		{
			freeMetas.Add(index);
			return;
		}

		float referenceAngle;
		if (def.captureReferenceAngle)
		{
			if (hasBodyB)
				referenceAngle = bodies.rotations[bodyIndexB] - bodies.rotations[bodyIndexA];
			else
				referenceAngle = bodies.rotations[bodyIndexA];
		}
		else
			referenceAngle = def.referenceAngle;

		float lowerTranslation = def.lowerTranslation;
		float upperTranslation = def.upperTranslation;
		if (upperTranslation < lowerTranslation)
		{
			float swap = lowerTranslation;
			lowerTranslation = upperTranslation;
			upperTranslation = swap;
		}

		Vector2D axis = def.localAxisA.Normalized;
		if (axis.LengthSquared <= 0.0f)
			axis = .(1.0f, 0.0f);

		int poolIndex = AllocatePrismaticSlot();
		PrismaticJoint joint = default;
		joint.localAnchorA = def.localAnchorA;
		joint.localAnchorB = def.localAnchorB;
		joint.worldAnchorB = def.worldAnchorB;
		joint.localAxisA = axis;
		joint.referenceAngle = referenceAngle;
		joint.lowerTranslation = lowerTranslation;
		joint.upperTranslation = upperTranslation;
		joint.motorSpeed = def.enableMotor ? def.motorSpeed : 0.0f;
		joint.maxMotorForce = def.maxMotorForce > 0.0f ? def.maxMotorForce : 0.0f;
		prismaticJoints[poolIndex] = joint;

		JointFlags flags = .Enabled;
		if (def.collideConnected)
			flags = flags | .CollideConnected;
		if (def.enableLimit)
			flags = flags | .EnableLimit;
		if (def.enableMotor)
			flags = flags | .EnableMotor;
		if (def.breakable)
			flags = flags | .Breakable;
		if (!hasBodyB)
			flags = flags | .IsWorldAnchor;
		if (!def.enabled)
			flags = (JointFlags)((uint16)flags & ~(uint16)JointFlags.Enabled);

		JointMeta meta = default;
		meta.type = .Prismatic;
		meta.bodyA = def.bodyA;
		meta.bodyB = hasBodyB ? def.bodyB : BodyId.Invalid;
		meta.poolIndex = poolIndex;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = id.generation;
		meta.active = true;
		meta.flags = flags;
		meta.breakForce = def.breakable ? def.breakForce : float.MaxValue;
		meta.breakTorque = def.breakable ? def.breakTorque : float.MaxValue;
		metas[index] = meta;

		AttachToChain(index, bodyIndexA);
		if (hasBodyB)
			AttachToChain(index, bodyIndexB);
	}

	public JointId CreateWheelJoint(WheelJointDef def)
	{
		JointId id = ReserveSlot();
		ApplyCreateWheelJoint(id, def);
		return id;
	}

	// Fills a reserved slot with a Wheel joint. The suspension axis is captured
	// from body A's current transform and the spring flags follow frequency.
	public void ApplyCreateWheelJoint(JointId id, WheelJointDef def)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return;
		if (metas[index].generation != id.generation)
			return;
		if (metas[index].active || metas[index].type != .None)
			return;

		int bodyIndexA;
		if (!bodies.TryGetIndex(def.bodyA, out bodyIndexA))
		{
			freeMetas.Add(index);
			return;
		}

		int bodyIndexB = -1;
		bool hasBodyB = bodies.TryGetIndex(def.bodyB, out bodyIndexB);
		if (hasBodyB && bodyIndexB == bodyIndexA)
		{
			freeMetas.Add(index);
			return;
		}

		Vector2D axis = def.localAxisA.Normalized;
		if (axis.LengthSquared <= 0.0f)
			axis = .(0.0f, 1.0f);

		int poolIndex = AllocateWheelSlot();
		WheelJoint joint = default;
		joint.localAnchorA = def.localAnchorA;
		joint.localAnchorB = def.localAnchorB;
		joint.worldAnchorB = def.worldAnchorB;
		joint.localAxisA = axis;
		joint.frequency = def.frequency > 0.0f ? def.frequency : 0.0f;
		joint.dampingRatio = def.dampingRatio;
		joint.motorSpeed = def.enableMotor ? def.motorSpeed : 0.0f;
		joint.maxMotorTorque = def.maxMotorTorque > 0.0f ? def.maxMotorTorque : 0.0f;
		wheelJoints[poolIndex] = joint;

		JointFlags flags = .Enabled;
		if (def.collideConnected)
			flags = flags | .CollideConnected;
		if (joint.frequency > 0.0f)
			flags = flags | .UseSpring;
		if (def.enableMotor && joint.maxMotorTorque > 0.0f)
			flags = flags | .EnableMotor;
		if (def.breakable)
			flags = flags | .Breakable;
		if (!hasBodyB)
			flags = flags | .IsWorldAnchor;
		if (!def.enabled)
			flags = (JointFlags)((uint16)flags & ~(uint16)JointFlags.Enabled);

		JointMeta meta = default;
		meta.type = .Wheel;
		meta.bodyA = def.bodyA;
		meta.bodyB = hasBodyB ? def.bodyB : BodyId.Invalid;
		meta.poolIndex = poolIndex;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = id.generation;
		meta.active = true;
		meta.flags = flags;
		meta.breakForce = def.breakable ? def.breakForce : float.MaxValue;
		meta.breakTorque = def.breakable ? def.breakTorque : float.MaxValue;
		metas[index] = meta;

		AttachToChain(index, bodyIndexA);
		if (hasBodyB)
			AttachToChain(index, bodyIndexB);
	}

	public JointId CreateMouseJoint(MouseJointDef def)
	{
		JointId id = ReserveSlot();
		ApplyCreateMouseJoint(id, def);
		return id;
	}

	// Fills a reserved slot with a Mouse joint. The body is bodyA; bodyB is the
	// fixed world target, so the joint has no second body to wake.
	public void ApplyCreateMouseJoint(JointId id, MouseJointDef def)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return;
		if (metas[index].generation != id.generation)
			return;
		if (metas[index].active || metas[index].type != .None)
			return;

		int bodyIndexA;
		if (!bodies.TryGetIndex(def.body, out bodyIndexA))
		{
			freeMetas.Add(index);
			return;
		}

		int poolIndex = AllocateMouseSlot();
		MouseJoint joint = default;
		joint.localAnchorA = def.localAnchor;
		joint.target = def.target;
		joint.maxForce = def.maxForce > 0.0f ? def.maxForce : 0.0f;
		joint.frequency = def.frequency > 0.0f ? def.frequency : 5.0f;
		joint.dampingRatio = def.dampingRatio;
		mouseJoints[poolIndex] = joint;

		JointFlags flags = .Enabled | .UseSpring | .IsWorldAnchor;
		if (def.collideConnected)
			flags = flags | .CollideConnected;
		if (def.breakable)
			flags = flags | .Breakable;
		if (!def.enabled)
			flags = (JointFlags)((uint16)flags & ~(uint16)JointFlags.Enabled);

		JointMeta meta = default;
		meta.type = .Mouse;
		meta.bodyA = def.body;
		meta.bodyB = BodyId.Invalid;
		meta.poolIndex = poolIndex;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = id.generation;
		meta.active = true;
		meta.flags = flags;
		meta.breakForce = def.breakable ? def.breakForce : float.MaxValue;
		meta.breakTorque = def.breakable ? def.breakTorque : float.MaxValue;
		metas[index] = meta;

		AttachToChain(index, bodyIndexA);
	}

	public JointId CreateAuxJoint(AuxJointDef def)
	{
		JointId id = ReserveSlot();
		ApplyCreateAuxJoint(id, def);
		return id;
	}

	// Fills a reserved slot with a DampedRotarySpring, RotaryLimit or SimpleMotor.
	// All three share one typed pool; the relative angle is captured from the
	// current body rotations unless the def supplies one explicitly. The pool
	// fields that do not belong to the joint's type stay zero, which keeps the
	// state hash deterministic because creation always starts from default.
	public void ApplyCreateAuxJoint(JointId id, AuxJointDef def)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return;
		if (metas[index].generation != id.generation)
			return;
		if (metas[index].active || metas[index].type != .None)
			return;

		if (def.type != .DampedRotarySpring && def.type != .RotaryLimit && def.type != .SimpleMotor)
		{
			freeMetas.Add(index);
			return;
		}

		int bodyIndexA;
		if (!bodies.TryGetIndex(def.bodyA, out bodyIndexA))
		{
			freeMetas.Add(index);
			return;
		}

		int bodyIndexB = -1;
		bool hasBodyB = bodies.TryGetIndex(def.bodyB, out bodyIndexB);
		if (hasBodyB && bodyIndexB == bodyIndexA)
		{
			freeMetas.Add(index);
			return;
		}

		float referenceAngle;
		if (def.captureReferenceAngle)
		{
			if (hasBodyB)
				referenceAngle = bodies.rotations[bodyIndexB] - bodies.rotations[bodyIndexA];
			else
				referenceAngle = bodies.rotations[bodyIndexA];
		}
		else
			referenceAngle = def.referenceAngle;

		float lowerAngle = def.lowerAngle;
		float upperAngle = def.upperAngle;
		if (upperAngle < lowerAngle)
		{
			float swap = lowerAngle;
			lowerAngle = upperAngle;
			upperAngle = swap;
		}

		int poolIndex = AllocateAuxSlot();
		AuxJoint joint = default;
		joint.referenceAngle = referenceAngle;
		joint.restAngle = def.type == .DampedRotarySpring ? def.restAngle : 0.0f;
		joint.lowerAngle = def.type == .RotaryLimit ? lowerAngle : 0.0f;
		joint.upperAngle = def.type == .RotaryLimit ? upperAngle : 0.0f;
		joint.motorSpeed = def.type == .SimpleMotor ? def.motorSpeed : 0.0f;
		joint.maxMotorTorque = def.type == .SimpleMotor && def.maxMotorTorque > 0.0f ? def.maxMotorTorque : 0.0f;
		joint.frequency = def.type == .DampedRotarySpring && def.frequency > 0.0f ? def.frequency : 0.0f;
		joint.dampingRatio = def.type == .DampedRotarySpring ? def.dampingRatio : 0.0f;
		auxJoints[poolIndex] = joint;

		JointFlags flags = .Enabled;
		if (def.collideConnected)
			flags = flags | .CollideConnected;
		if (def.type == .DampedRotarySpring && joint.frequency > 0.0f)
			flags = flags | .UseSpring;
		if (def.type == .RotaryLimit)
			flags = flags | .EnableLimit;
		if (def.type == .SimpleMotor && joint.maxMotorTorque > 0.0f)
			flags = flags | .EnableMotor;
		if (def.breakable)
			flags = flags | .Breakable;
		if (!hasBodyB)
			flags = flags | .IsWorldAnchor;
		if (!def.enabled)
			flags = (JointFlags)((uint16)flags & ~(uint16)JointFlags.Enabled);

		JointMeta meta = default;
		meta.type = def.type;
		meta.bodyA = def.bodyA;
		meta.bodyB = hasBodyB ? def.bodyB : BodyId.Invalid;
		meta.poolIndex = poolIndex;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = id.generation;
		meta.active = true;
		meta.flags = flags;
		meta.breakForce = def.breakable ? def.breakForce : float.MaxValue;
		meta.breakTorque = def.breakable ? def.breakTorque : float.MaxValue;
		metas[index] = meta;

		AttachToChain(index, bodyIndexA);
		if (hasBodyB)
			AttachToChain(index, bodyIndexB);
	}

	public JointId CreateWeldJoint(WeldJointDef def)
	{
		JointId id = ReserveSlot();
		ApplyCreateWeldJoint(id, def);
		return id;
	}

	// Fills a reserved slot with a Weld joint. The reference angle is captured
	// from the body rotations unless the def supplies one explicitly; a positive
	// stiffness activates the soft rows and the UseSpring flag that keeps the
	// island awake.
	public void ApplyCreateWeldJoint(JointId id, WeldJointDef def)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return;
		if (metas[index].generation != id.generation)
			return;
		if (metas[index].active || metas[index].type != .None)
			return;

		int bodyIndexA;
		if (!bodies.TryGetIndex(def.bodyA, out bodyIndexA))
		{
			freeMetas.Add(index);
			return;
		}

		int bodyIndexB = -1;
		bool hasBodyB = bodies.TryGetIndex(def.bodyB, out bodyIndexB);
		if (hasBodyB && bodyIndexB == bodyIndexA)
		{
			freeMetas.Add(index);
			return;
		}

		float referenceAngle;
		if (def.captureReferenceAngle)
		{
			if (hasBodyB)
				referenceAngle = bodies.rotations[bodyIndexB] - bodies.rotations[bodyIndexA];
			else
				referenceAngle = bodies.rotations[bodyIndexA];
		}
		else
			referenceAngle = def.referenceAngle;

		float stiffness = def.stiffness > 0.0f ? def.stiffness : 0.0f;
		float damping = stiffness > 0.0f && def.damping > 0.0f ? def.damping : 0.0f;

		int poolIndex = AllocateWeldSlot();
		WeldJoint joint = default;
		joint.localAnchorA = def.localAnchorA;
		joint.localAnchorB = def.localAnchorB;
		joint.worldAnchorB = def.worldAnchorB;
		joint.referenceAngle = referenceAngle;
		joint.stiffness = stiffness;
		joint.damping = damping;
		weldJoints[poolIndex] = joint;

		JointFlags flags = .Enabled;
		if (def.collideConnected)
			flags = flags | .CollideConnected;
		if (stiffness > 0.0f)
			flags = flags | .UseSpring;
		if (def.breakable)
			flags = flags | .Breakable;
		if (!hasBodyB)
			flags = flags | .IsWorldAnchor;
		if (!def.enabled)
			flags = (JointFlags)((uint16)flags & ~(uint16)JointFlags.Enabled);

		JointMeta meta = default;
		meta.type = .Weld;
		meta.bodyA = def.bodyA;
		meta.bodyB = hasBodyB ? def.bodyB : BodyId.Invalid;
		meta.poolIndex = poolIndex;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = id.generation;
		meta.active = true;
		meta.flags = flags;
		meta.breakForce = def.breakable ? def.breakForce : float.MaxValue;
		meta.breakTorque = def.breakable ? def.breakTorque : float.MaxValue;
		metas[index] = meta;

		AttachToChain(index, bodyIndexA);
		if (hasBodyB)
			AttachToChain(index, bodyIndexB);
	}

	public JointId CreateFrictionJoint(FrictionJointDef def)
	{
		JointId id = ReserveSlot();
		ApplyCreateFrictionJoint(id, def);
		return id;
	}

	// Fills a reserved slot with a Friction joint. Negative caps are treated as
	// zero, which makes the matching row inactive without extra per-tick work.
	public void ApplyCreateFrictionJoint(JointId id, FrictionJointDef def)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return;
		if (metas[index].generation != id.generation)
			return;
		if (metas[index].active || metas[index].type != .None)
			return;

		int bodyIndexA;
		if (!bodies.TryGetIndex(def.bodyA, out bodyIndexA))
		{
			freeMetas.Add(index);
			return;
		}

		int bodyIndexB = -1;
		bool hasBodyB = bodies.TryGetIndex(def.bodyB, out bodyIndexB);
		if (hasBodyB && bodyIndexB == bodyIndexA)
		{
			freeMetas.Add(index);
			return;
		}

		int poolIndex = AllocateFrictionSlot();
		FrictionJoint joint = default;
		joint.localAnchorA = def.localAnchorA;
		joint.localAnchorB = def.localAnchorB;
		joint.worldAnchorB = def.worldAnchorB;
		joint.maxForce = def.maxForce > 0.0f ? def.maxForce : 0.0f;
		joint.maxTorque = def.maxTorque > 0.0f ? def.maxTorque : 0.0f;
		frictionJoints[poolIndex] = joint;

		JointFlags flags = .Enabled;
		if (def.collideConnected)
			flags = flags | .CollideConnected;
		if (def.breakable)
			flags = flags | .Breakable;
		if (!hasBodyB)
			flags = flags | .IsWorldAnchor;
		if (!def.enabled)
			flags = (JointFlags)((uint16)flags & ~(uint16)JointFlags.Enabled);

		JointMeta meta = default;
		meta.type = .Friction;
		meta.bodyA = def.bodyA;
		meta.bodyB = hasBodyB ? def.bodyB : BodyId.Invalid;
		meta.poolIndex = poolIndex;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = id.generation;
		meta.active = true;
		meta.flags = flags;
		meta.breakForce = def.breakable ? def.breakForce : float.MaxValue;
		meta.breakTorque = def.breakable ? def.breakTorque : float.MaxValue;
		metas[index] = meta;

		AttachToChain(index, bodyIndexA);
		if (hasBodyB)
			AttachToChain(index, bodyIndexB);
	}

	public JointId CreateMotorJoint(MotorJointDef def)
	{
		JointId id = ReserveSlot();
		ApplyCreateMotorJoint(id, def);
		return id;
	}

	// Fills a reserved slot with a Box2D-style Motor joint. It needs two live
	// bodies (the target pose is relative to body A), so an invalid body B
	// releases the slot. correctionFactor is clamped to [0, 1]; negative force
	// and torque caps are treated as zero.
	public void ApplyCreateMotorJoint(JointId id, MotorJointDef def)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return;
		if (metas[index].generation != id.generation)
			return;
		if (metas[index].active || metas[index].type != .None)
			return;

		int bodyIndexA;
		if (!bodies.TryGetIndex(def.bodyA, out bodyIndexA))
		{
			freeMetas.Add(index);
			return;
		}

		int bodyIndexB;
		if (!bodies.TryGetIndex(def.bodyB, out bodyIndexB) || bodyIndexB == bodyIndexA)
		{
			freeMetas.Add(index);
			return;
		}

		int poolIndex = AllocateMotorSlot();
		MotorJoint joint = default;
		joint.linearOffset = def.linearOffset;
		joint.angularOffset = def.angularOffset;
		joint.correctionFactor = Math.Clamp(def.correctionFactor, 0.0f, 1.0f);
		joint.maxForce = def.maxForce > 0.0f ? def.maxForce : 0.0f;
		joint.maxTorque = def.maxTorque > 0.0f ? def.maxTorque : 0.0f;
		motorJoints[poolIndex] = joint;

		JointFlags flags = .Enabled;
		if (def.collideConnected)
			flags = flags | .CollideConnected;
		if (joint.maxForce > 0.0f || joint.maxTorque > 0.0f)
			flags = flags | .EnableMotor;
		if (def.breakable)
			flags = flags | .Breakable;
		if (!def.enabled)
			flags = (JointFlags)((uint16)flags & ~(uint16)JointFlags.Enabled);

		JointMeta meta = default;
		meta.type = .Motor;
		meta.bodyA = def.bodyA;
		meta.bodyB = def.bodyB;
		meta.poolIndex = poolIndex;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = id.generation;
		meta.active = true;
		meta.flags = flags;
		meta.breakForce = def.breakable ? def.breakForce : float.MaxValue;
		meta.breakTorque = def.breakable ? def.breakTorque : float.MaxValue;
		metas[index] = meta;

		AttachToChain(index, bodyIndexA);
		AttachToChain(index, bodyIndexB);
	}

	public JointId CreatePulleyJoint(PulleyJointDef def)
	{
		JointId id = ReserveSlot();
		ApplyCreatePulleyJoint(id, def);
		return id;
	}

	// Fills a reserved slot with a Pulley joint. Two live, distinct bodies are
	// required: each body anchor is pulled towards its own fixed ground anchor.
	// Missing rope lengths are derived from the current anchor distances and a
	// missing constant is captured as lengthA + ratio * lengthB, so the joint
	// starts satisfied. A non-positive ratio is degenerate and releases the slot.
	public void ApplyCreatePulleyJoint(JointId id, PulleyJointDef def)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return;
		if (metas[index].generation != id.generation)
			return;
		if (metas[index].active || metas[index].type != .None)
			return;

		int bodyIndexA;
		if (!bodies.TryGetIndex(def.bodyA, out bodyIndexA))
		{
			freeMetas.Add(index);
			return;
		}

		int bodyIndexB;
		if (!bodies.TryGetIndex(def.bodyB, out bodyIndexB) || bodyIndexB == bodyIndexA)
		{
			freeMetas.Add(index);
			return;
		}

		float ratio = def.ratio;
		if (!(ratio > 0.0f))
		{
			freeMetas.Add(index);
			return;
		}

		Vector2D worldA = bodies.positions[bodyIndexA] + def.localAnchorA.Rotate(bodies.rotations[bodyIndexA]);
		Vector2D worldB = bodies.positions[bodyIndexB] + def.localAnchorB.Rotate(bodies.rotations[bodyIndexB]);
		float lengthA = def.lengthA > 0.0f ? def.lengthA : (worldA - def.groundAnchorA).Length;
		float lengthB = def.lengthB > 0.0f ? def.lengthB : (worldB - def.groundAnchorB).Length;
		float constant = def.constant >= 0.0f ? def.constant : lengthA + ratio * lengthB;

		int poolIndex = AllocatePulleySlot();
		PulleyJoint joint = default;
		joint.groundAnchorA = def.groundAnchorA;
		joint.groundAnchorB = def.groundAnchorB;
		joint.localAnchorA = def.localAnchorA;
		joint.localAnchorB = def.localAnchorB;
		joint.lengthA = lengthA;
		joint.lengthB = lengthB;
		joint.ratio = ratio;
		joint.constant = constant;
		pulleyJoints[poolIndex] = joint;

		JointFlags flags = .Enabled;
		if (def.collideConnected)
			flags = flags | .CollideConnected;
		if (def.breakable)
			flags = flags | .Breakable;
		if (!def.enabled)
			flags = (JointFlags)((uint16)flags & ~(uint16)JointFlags.Enabled);

		JointMeta meta = default;
		meta.type = .Pulley;
		meta.bodyA = def.bodyA;
		meta.bodyB = def.bodyB;
		meta.poolIndex = poolIndex;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = id.generation;
		meta.active = true;
		meta.flags = flags;
		meta.breakForce = def.breakable ? def.breakForce : float.MaxValue;
		meta.breakTorque = def.breakable ? def.breakTorque : float.MaxValue;
		metas[index] = meta;

		AttachToChain(index, bodyIndexA);
		AttachToChain(index, bodyIndexB);
	}

	public JointId CreateGearJoint(GearJointDef def)
	{
		JointId id = ReserveSlot();
		ApplyCreateGearJoint(id, def);
		return id;
	}

	// Fills a reserved slot with a Gear joint. The two references must be live
	// Revolute or Prismatic joints on two different moving bodies. The constant is
	// captured from the current coordinates, so the gear starts exactly satisfied.
	// The gear's meta bodies are the two geared (moving) bodies, which keeps wake
	// propagation, sleep islands and collideConnected working unchanged.
	public void ApplyCreateGearJoint(JointId id, GearJointDef def)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return;
		if (metas[index].generation != id.generation)
			return;
		if (metas[index].active || metas[index].type != .None)
			return;

		if (def.jointA == def.jointB)
		{
			freeMetas.Add(index);
			return;
		}

		if (!IsGearReference(def.jointA) || !IsGearReference(def.jointB))
		{
			freeMetas.Add(index);
			return;
		}

		int movingIndexA;
		if (!TryGetGearedBody(def.jointA, out movingIndexA))
		{
			freeMetas.Add(index);
			return;
		}

		int movingIndexB;
		if (!TryGetGearedBody(def.jointB, out movingIndexB) || movingIndexA == movingIndexB)
		{
			freeMetas.Add(index);
			return;
		}

		float coordinateA;
		if (!TryGetGearCoordinate(def.jointA, out coordinateA))
		{
			freeMetas.Add(index);
			return;
		}

		float coordinateB;
		if (!TryGetGearCoordinate(def.jointB, out coordinateB))
		{
			freeMetas.Add(index);
			return;
		}

		if (!(def.ratio == def.ratio))
		{
			// NaN ratio: reject the authoring data instead of poisoning the solve.
			freeMetas.Add(index);
			return;
		}

		int poolIndex = AllocateGearSlot();
		GearJoint joint = default;
		joint.jointA = def.jointA;
		joint.jointB = def.jointB;
		joint.ratio = def.ratio;
		joint.constant = coordinateA + joint.ratio * coordinateB;
		gearJoints[poolIndex] = joint;

		JointFlags flags = .Enabled;
		if (def.collideConnected)
			flags = flags | .CollideConnected;
		if (def.breakable)
			flags = flags | .Breakable;
		if (!def.enabled)
			flags = (JointFlags)((uint16)flags & ~(uint16)JointFlags.Enabled);

		JointMeta meta = default;
		meta.type = .Gear;
		meta.bodyA = bodies.GetId(movingIndexA);
		meta.bodyB = bodies.GetId(movingIndexB);
		meta.poolIndex = poolIndex;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = id.generation;
		meta.active = true;
		meta.flags = flags;
		meta.breakForce = def.breakable ? def.breakForce : float.MaxValue;
		meta.breakTorque = def.breakable ? def.breakTorque : float.MaxValue;
		metas[index] = meta;

		AttachToChain(index, movingIndexA);
		AttachToChain(index, movingIndexB);
	}

	public JointId CreateGrooveJoint(GrooveJointDef def)
	{
		JointId id = ReserveSlot();
		ApplyCreateGrooveJoint(id, def);
		return id;
	}

	// Fills a reserved slot with a Groove joint. Body A must be live, body B (when
	// present) must be a different live body, and the groove segment must have a
	// non-zero length so the axis is well defined. An invalid body B stores the
	// moving anchor as worldAnchorB.
	public void ApplyCreateGrooveJoint(JointId id, GrooveJointDef def)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return;
		if (metas[index].generation != id.generation)
			return;
		if (metas[index].active || metas[index].type != .None)
			return;

		int bodyIndexA;
		if (!bodies.TryGetIndex(def.bodyA, out bodyIndexA))
		{
			freeMetas.Add(index);
			return;
		}

		int bodyIndexB = -1;
		bool hasBodyB = bodies.TryGetIndex(def.bodyB, out bodyIndexB);
		if (hasBodyB && bodyIndexB == bodyIndexA)
		{
			freeMetas.Add(index);
			return;
		}

		Vector2D groove = def.localGrooveB - def.localAnchorA;
		if (groove.LengthSquared <= MinGrooveLengthSquared)
		{
			freeMetas.Add(index);
			return;
		}

		int poolIndex = AllocateGrooveSlot();
		GrooveJoint joint = default;
		joint.localAnchorA = def.localAnchorA;
		joint.localGrooveB = def.localGrooveB;
		joint.localAnchorB = def.localAnchorB;
		joint.worldAnchorB = hasBodyB ? .Zero : def.worldAnchorB;
		grooveJoints[poolIndex] = joint;

		JointFlags flags = .Enabled;
		if (def.collideConnected)
			flags = flags | .CollideConnected;
		if (def.breakable)
			flags = flags | .Breakable;
		if (!hasBodyB)
			flags = flags | .IsWorldAnchor;
		if (!def.enabled)
			flags = (JointFlags)((uint16)flags & ~(uint16)JointFlags.Enabled);

		JointMeta meta = default;
		meta.type = .Groove;
		meta.bodyA = def.bodyA;
		meta.bodyB = hasBodyB ? def.bodyB : BodyId.Invalid;
		meta.poolIndex = poolIndex;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = id.generation;
		meta.active = true;
		meta.flags = flags;
		meta.breakForce = def.breakable ? def.breakForce : float.MaxValue;
		meta.breakTorque = def.breakable ? def.breakTorque : float.MaxValue;
		metas[index] = meta;

		AttachToChain(index, bodyIndexA);
		if (hasBodyB)
			AttachToChain(index, bodyIndexB);
	}

	public JointId CreateRatchetJoint(RatchetJointDef def)
	{
		JointId id = ReserveSlot();
		ApplyCreateRatchetJoint(id, def);
		return id;
	}

	// Fills a reserved slot with a Ratchet joint. The reference angle is captured
	// from the body rotations unless supplied explicitly, and the initial tooth
	// is the greatest tooth at or below the current relative angle. A non-positive
	// pitch is degenerate (no teeth) and releases the slot.
	public void ApplyCreateRatchetJoint(JointId id, RatchetJointDef def)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return;
		if (metas[index].generation != id.generation)
			return;
		if (metas[index].active || metas[index].type != .None)
			return;

		int bodyIndexA;
		if (!bodies.TryGetIndex(def.bodyA, out bodyIndexA))
		{
			freeMetas.Add(index);
			return;
		}

		int bodyIndexB = -1;
		bool hasBodyB = bodies.TryGetIndex(def.bodyB, out bodyIndexB);
		if (hasBodyB && bodyIndexB == bodyIndexA)
		{
			freeMetas.Add(index);
			return;
		}

		float pitch = def.pitch;
		if (!(pitch > 0.0f))
		{
			freeMetas.Add(index);
			return;
		}

		float referenceAngle;
		if (def.captureReferenceAngle)
		{
			if (hasBodyB)
				referenceAngle = bodies.rotations[bodyIndexB] - bodies.rotations[bodyIndexA];
			else
				referenceAngle = bodies.rotations[bodyIndexA];
		}
		else
			referenceAngle = def.referenceAngle;

		float phase = def.phase;
		float theta = hasBodyB
			? bodies.rotations[bodyIndexB] - bodies.rotations[bodyIndexA] - referenceAngle
			: bodies.rotations[bodyIndexA] - referenceAngle;
		float toothAngle = phase + pitch * PhysicsMath.Floor((theta - phase) / pitch);

		int poolIndex = AllocateRatchetSlot();
		RatchetJoint joint = default;
		joint.referenceAngle = referenceAngle;
		joint.pitch = pitch;
		joint.phase = phase;
		joint.toothAngle = toothAngle;
		ratchetJoints[poolIndex] = joint;

		JointFlags flags = .Enabled;
		if (def.collideConnected)
			flags = flags | .CollideConnected;
		if (def.breakable)
			flags = flags | .Breakable;
		if (!hasBodyB)
			flags = flags | .IsWorldAnchor;
		if (!def.enabled)
			flags = (JointFlags)((uint16)flags & ~(uint16)JointFlags.Enabled);

		JointMeta meta = default;
		meta.type = .Ratchet;
		meta.bodyA = def.bodyA;
		meta.bodyB = hasBodyB ? def.bodyB : BodyId.Invalid;
		meta.poolIndex = poolIndex;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = id.generation;
		meta.active = true;
		meta.flags = flags;
		meta.breakForce = def.breakable ? def.breakForce : float.MaxValue;
		meta.breakTorque = def.breakable ? def.breakTorque : float.MaxValue;
		metas[index] = meta;

		AttachToChain(index, bodyIndexA);
		if (hasBodyB)
			AttachToChain(index, bodyIndexB);
	}

	public JointId CreateGenericJoint(GenericJointDef def)
	{
		JointId id = ReserveSlot();
		ApplyCreateGenericJoint(id, def);
		return id;
	}

	// Fills a reserved slot with a Generic joint. Body A must be live and body B
	// (when present) a different live body. Each axis mode must be a known
	// JointDofMode; a limited axis with lower > upper has its bounds swapped so
	// authoring order never silently disables the limit.
	public void ApplyCreateGenericJoint(JointId id, GenericJointDef def)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return;
		if (metas[index].generation != id.generation)
			return;
		if (metas[index].active || metas[index].type != .None)
			return;

		int bodyIndexA;
		if (!bodies.TryGetIndex(def.bodyA, out bodyIndexA))
		{
			freeMetas.Add(index);
			return;
		}

		int bodyIndexB = -1;
		bool hasBodyB = bodies.TryGetIndex(def.bodyB, out bodyIndexB);
		if (hasBodyB && bodyIndexB == bodyIndexA)
		{
			freeMetas.Add(index);
			return;
		}

		if (!IsValidGenericAxis(def.linearX) || !IsValidGenericAxis(def.linearY) || !IsValidGenericAxis(def.angular))
		{
			freeMetas.Add(index);
			return;
		}

		float referenceAngle;
		if (def.captureReferenceAngle)
		{
			if (hasBodyB)
				referenceAngle = bodies.rotations[bodyIndexB] - bodies.rotations[bodyIndexA];
			else
				referenceAngle = bodies.rotations[bodyIndexA];
		}
		else
			referenceAngle = def.referenceAngle;

		int poolIndex = AllocateGenericSlot();
		GenericJoint joint = default;
		joint.localAnchorA = def.localAnchorA;
		joint.localAnchorB = def.localAnchorB;
		joint.worldAnchorB = hasBodyB ? .Zero : def.worldAnchorB;
		joint.referenceAngle = referenceAngle;
		joint.linearX = NormalizeGenericAxis(def.linearX);
		joint.linearY = NormalizeGenericAxis(def.linearY);
		joint.angular = NormalizeGenericAxis(def.angular);
		genericJoints[poolIndex] = joint;

		JointFlags flags = .Enabled;
		if (def.collideConnected)
			flags = flags | .CollideConnected;
		if (joint.linearX.mode == .Spring || joint.linearY.mode == .Spring || joint.angular.mode == .Spring)
			flags = flags | .UseSpring;
		if (def.breakable)
			flags = flags | .Breakable;
		if (!hasBodyB)
			flags = flags | .IsWorldAnchor;
		if (!def.enabled)
			flags = (JointFlags)((uint16)flags & ~(uint16)JointFlags.Enabled);

		JointMeta meta = default;
		meta.type = .Generic;
		meta.bodyA = def.bodyA;
		meta.bodyB = hasBodyB ? def.bodyB : BodyId.Invalid;
		meta.poolIndex = poolIndex;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = id.generation;
		meta.active = true;
		meta.flags = flags;
		meta.breakForce = def.breakable ? def.breakForce : float.MaxValue;
		meta.breakTorque = def.breakable ? def.breakTorque : float.MaxValue;
		metas[index] = meta;

		AttachToChain(index, bodyIndexA);
		if (hasBodyB)
			AttachToChain(index, bodyIndexB);
	}

	private static bool IsValidGenericAxis(GenericAxis axis)
	{
		return (uint8)axis.mode <= (uint8)JointDofMode.Motor;
	}

	// Clamps spring tuning to non-negative values and orders limited bounds.
	private static GenericAxis NormalizeGenericAxis(GenericAxis axis)
	{
		GenericAxis result = axis;
		if (result.mode == .Spring)
		{
			result.stiffness = result.stiffness > 0.0f ? result.stiffness : 0.0f;
			result.damping = result.damping > 0.0f ? result.damping : 0.0f;
		}
		else if (result.mode == .Limited && result.lower > result.upper)
		{
			float swap = result.lower;
			result.lower = result.upper;
			result.upper = swap;
		}
		else if (result.mode == .Motor)
			result.maxMotorForce = result.maxMotorForce > 0.0f ? result.maxMotorForce : 0.0f;
		return result;
	}

	// A gear may only reference a revolute or prismatic joint; a gear-of-gear
	// reference would make dependent destruction recursive and is rejected.
	private bool IsGearReference(JointId id)
	{
		int jointIndex;
		if (!TryGetMeta(id, out jointIndex))
			return false;
		JointType type = metas[jointIndex].type;
		return type == .Revolute || type == .Prismatic;
	}

	// The geared body of a referenced joint: body B when it exists, otherwise
	// body A (the world-anchored side).
	private bool TryGetGearedBody(JointId id, out int bodyIndex)
	{
		bodyIndex = -1;
		int jointIndex;
		if (!TryGetMeta(id, out jointIndex))
			return false;

		JointMeta meta = metas[jointIndex];
		if (meta.bodyB.IsValid && bodies.TryGetIndex(meta.bodyB, out bodyIndex))
			return true;
		return bodies.TryGetIndex(meta.bodyA, out bodyIndex);
	}

	// Current coordinate of a referenced joint, measured exactly like the solver
	// measures it: the relative angle for a revolute joint and the translation
	// along the slider axis for a prismatic joint.
	private bool TryGetGearCoordinate(JointId id, out float coordinate)
	{
		coordinate = 0.0f;
		int jointIndex;
		if (!TryGetMeta(id, out jointIndex))
			return false;

		JointMeta meta = metas[jointIndex];
		int indexA;
		if (!bodies.TryGetIndex(meta.bodyA, out indexA))
			return false;

		if (meta.type == .Revolute)
		{
			if (meta.poolIndex < 0 || meta.poolIndex >= revoluteJoints.Count)
				return false;

			RevoluteJoint joint = revoluteJoints[meta.poolIndex];
			int indexB;
			if (meta.bodyB.IsValid && bodies.TryGetIndex(meta.bodyB, out indexB))
				coordinate = bodies.rotations[indexB] - bodies.rotations[indexA] - joint.referenceAngle;
			else
				coordinate = bodies.rotations[indexA] - joint.referenceAngle;
			return true;
		}

		if (meta.type == .Prismatic)
		{
			if (meta.poolIndex < 0 || meta.poolIndex >= prismaticJoints.Count)
				return false;

			PrismaticJoint joint = prismaticJoints[meta.poolIndex];
			Vector2D positionA = bodies.positions[indexA];
			float rotationA = bodies.rotations[indexA];
			Vector2D worldA = positionA + joint.localAnchorA.Rotate(rotationA);

			Vector2D worldB;
			int indexB;
			if (meta.bodyB.IsValid && bodies.TryGetIndex(meta.bodyB, out indexB))
				worldB = bodies.positions[indexB] + joint.localAnchorB.Rotate(bodies.rotations[indexB]);
			else
				worldB = joint.worldAnchorB;

			Vector2D axis = joint.localAxisA.Rotate(rotationA);
			coordinate = Vector2D.Dot(axis, worldB - worldA);
			return true;
		}

		return false;
	}

	public bool Destroy(JointId id)
	{
		if (!DestroyInternal(id))
			return false;

		// A gear that named this joint can never be satisfied again, so it is
		// destroyed with it. The scan runs in ascending slot order, which makes the
		// dependent destruction order deterministic for lockstep peers and replay.
		dependentGears.Clear();
		for (int i = 0; i < metas.Count; i++)
		{
			if (!metas[i].active || metas[i].type != .Gear)
				continue;
			if (metas[i].poolIndex < 0 || metas[i].poolIndex >= gearJoints.Count)
				continue;

			ref GearJoint gear = ref gearJoints[metas[i].poolIndex];
			if (gear.jointA == id || gear.jointB == id)
				dependentGears.Add(.((uint32)i, metas[i].generation));
		}

		for (int i = 0; i < dependentGears.Count; i++)
			DestroyInternal(dependentGears[i]);

		return true;
	}

	private bool DestroyInternal(JointId id)
	{
		int index;
		if (!TryGetMeta(id, out index))
			return false;

		JointMeta meta = metas[index];
		int bodyIndexA = (int)meta.bodyA.index;
		DetachFromChain(index, bodyIndexA);
		if (meta.bodyB.IsValid)
			DetachFromChain(index, (int)meta.bodyB.index);

		if (meta.poolIndex >= 0)
		{
			switch (meta.type)
			{
			case .Distance:
				freeDistanceJoints.Add(meta.poolIndex);
			case .Revolute:
				freeRevoluteJoints.Add(meta.poolIndex);
			case .Prismatic:
				freePrismaticJoints.Add(meta.poolIndex);
			case .Wheel:
				freeWheelJoints.Add(meta.poolIndex);
			case .Mouse:
				freeMouseJoints.Add(meta.poolIndex);
			case .DampedRotarySpring:
				freeAuxJoints.Add(meta.poolIndex);
			case .RotaryLimit:
				freeAuxJoints.Add(meta.poolIndex);
			case .SimpleMotor:
				freeAuxJoints.Add(meta.poolIndex);
			case .Weld:
				freeWeldJoints.Add(meta.poolIndex);
			case .Friction:
				freeFrictionJoints.Add(meta.poolIndex);
			case .Motor:
				freeMotorJoints.Add(meta.poolIndex);
			case .Pulley:
				freePulleyJoints.Add(meta.poolIndex);
			case .Gear:
				freeGearJoints.Add(meta.poolIndex);
			case .Groove:
				freeGrooveJoints.Add(meta.poolIndex);
			case .Ratchet:
				freeRatchetJoints.Add(meta.poolIndex);
			case .Generic:
				freeGenericJoints.Add(meta.poolIndex);
			default:
				break;
			}
			meta.poolIndex = -1;
		}

		meta.type = .None;
		meta.active = false;
		meta.bodyA = BodyId.Invalid;
		meta.bodyB = BodyId.Invalid;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.flags = .None;
		meta.reactionForce = 0.0f;
		meta.reactionTorque = 0.0f;
		metas[index] = meta;
		freeMetas.Add(index);
		return true;
	}

	// Removes every joint attached to the body. Called by the world before the
	// body slot is freed so a reused slot never inherits stale joint edges.
	public void DestroyJointsOfBody(BodyId body)
	{
		destroyScratch.Clear();
		for (int i = 0; i < metas.Count; i++)
		{
			if (!metas[i].active)
				continue;
			if (metas[i].bodyA == body || (metas[i].bodyB.IsValid && metas[i].bodyB == body))
				destroyScratch.Add(i);
		}

		for (int i = 0; i < destroyScratch.Count; i++)
		{
			int index = destroyScratch[i];
			Destroy(.((uint32)index, metas[index].generation));
		}
	}

	// Reserved by ReserveSlot but not yet filled by its create command.
	public bool IsPending(JointId id)
	{
		int index = (int)id.index;
		return id.IsValid && index >= 0 && index < metas.Count && metas[index].generation == id.generation
			&& !metas[index].active && !freeMetas.Contains(index);
	}

	// Replaces limit and motor of a hinge or slider. The caller has validated both.
	public void Configure(JointId id, JointControls controls)
	{
		int index;
		if (!TryGetMeta(id, out index))
			return;

		JointMeta meta = metas[index];
		meta.flags &= ~(.EnableLimit | .EnableMotor);
		meta.flags |= .ForceBased;
		if (controls.limitEnabled)
			meta.flags |= .EnableLimit;
		if (controls.motorEnabled)
			meta.flags |= .EnableMotor;

		if (meta.type == .Revolute)
		{
			var joint = ref revoluteJoints[meta.poolIndex];
			joint.lowerAngle = controls.minimum;
			joint.upperAngle = controls.maximum;
			joint.motorTarget = controls.targetPosition;
			joint.motorSpeed = controls.targetVelocity;
			joint.motorStiffness = controls.stiffness;
			joint.motorDamping = controls.damping;
			joint.maxMotorTorque = controls.maxForce;
			joint.pointImpulse = .Zero;
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
			joint.motorImpulse = 0.0f;
		}
		else if (meta.type == .Prismatic)
		{
			var joint = ref prismaticJoints[meta.poolIndex];
			joint.lowerTranslation = controls.minimum;
			joint.upperTranslation = controls.maximum;
			joint.motorTarget = controls.targetPosition;
			joint.motorSpeed = controls.targetVelocity;
			joint.motorStiffness = controls.stiffness;
			joint.motorDamping = controls.damping;
			joint.maxMotorForce = controls.maxForce;
			joint.perpImpulse = 0.0f;
			joint.angularImpulse = 0.0f;
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
			joint.motorImpulse = 0.0f;
		}
		else
			return;

		metas[index] = meta;
	}

	// Drops the cached warm-start impulses of a joint slot, whatever its type.
	public void ClearImpulses(int index)
	{
		JointMeta meta = metas[index];
		int pool = meta.poolIndex;
		switch (meta.type)
		{
		case .Distance:
			distanceJoints[pool].impulse = 0.0f;
		case .Revolute:
			var joint = ref revoluteJoints[pool];
			joint.pointImpulse = .Zero;
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
			joint.motorImpulse = 0.0f;
		case .Prismatic:
			var joint = ref prismaticJoints[pool];
			joint.perpImpulse = 0.0f;
			joint.angularImpulse = 0.0f;
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
			joint.motorImpulse = 0.0f;
		case .Wheel:
			var joint = ref wheelJoints[pool];
			joint.perpImpulse = 0.0f;
			joint.springImpulse = 0.0f;
			joint.motorImpulse = 0.0f;
		case .Mouse:
			mouseJoints[pool].pointImpulse = .Zero;
		case .DampedRotarySpring, .RotaryLimit, .SimpleMotor:
			var joint = ref auxJoints[pool];
			joint.springImpulse = 0.0f;
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
			joint.motorImpulse = 0.0f;
		case .Weld:
			var joint = ref weldJoints[pool];
			joint.pointImpulse = .Zero;
			joint.angularImpulse = 0.0f;
		case .Friction:
			var joint = ref frictionJoints[pool];
			joint.linearImpulse = .Zero;
			joint.angularImpulse = 0.0f;
		case .Motor:
			var joint = ref motorJoints[pool];
			joint.linearImpulse = .Zero;
			joint.angularImpulse = 0.0f;
		case .Pulley:
			pulleyJoints[pool].impulse = 0.0f;
		case .Gear:
			gearJoints[pool].impulse = 0.0f;
		case .Groove:
			var joint = ref grooveJoints[pool];
			joint.perpImpulse = 0.0f;
			joint.axialImpulse = 0.0f;
		case .Ratchet:
			ratchetJoints[pool].impulse = 0.0f;
		case .Generic:
			var joint = ref genericJoints[pool];
			joint.linearImpulse = .Zero;
			joint.angularImpulse = 0.0f;
		case .None:
		}
	}

	// Retires joints of this body that require a dynamic endpoint and have none.
	public void RetireWithoutDynamic(BodyId body)
	{
		for (int i = 0; i < metas.Count; i++)
		{
			JointMeta meta = metas[i];
			if (!meta.active || !meta.flags.HasFlag(.RequiresDynamic) || (meta.bodyA != body && meta.bodyB != body))
				continue;
			if (!IsDynamic(meta.bodyA) && !IsDynamic(meta.bodyB))
				Destroy(.((uint32)i, meta.generation));
		}
	}

	public bool IsDynamic(BodyId body)
	{
		int index;
		return bodies.TryGetIndex(body, out index) && bodies.motions[index] == .Dynamic;
	}

	public bool SetEnabled(JointId id, bool enabled)
	{
		int index;
		if (!TryGetMeta(id, out index))
			return false;

		if (enabled)
			metas[index].flags = metas[index].flags | .Enabled;
		else
		{
			// Warm-start policy: disabling forgets impulses and reaction, so a
			// re-enabled joint always starts cold. Repeating a state changes nothing.
			if (metas[index].flags.HasFlag(.Enabled))
			{
				ClearImpulses(index);
				metas[index].reactionForce = 0.0f;
				metas[index].reactionTorque = 0.0f;
			}
			metas[index].flags = (JointFlags)((uint16)metas[index].flags & ~(uint16)JointFlags.Enabled);
		}
		return true;
	}

	public bool SetBreakThresholds(JointId id, float force, float torque)
	{
		int index;
		if (!TryGetMeta(id, out index))
			return false;

		metas[index].breakForce = force;
		metas[index].breakTorque = torque;
		if (force < float.MaxValue || torque < float.MaxValue)
			metas[index].flags = metas[index].flags | .Breakable;
		return true;
	}

	// Queued motor setter: updates the flag and, for revolute and simple-motor
	// joints, the target speed and torque cap. Disabling also clears the
	// accumulated motor impulse so re-enabling never warm-starts from stale
	// torque.
	public bool SetMotor(JointId id, bool enabled, float speed, float maxMagnitude)
	{
		int index;
		if (!TryGetMeta(id, out index))
			return false;

		JointMeta meta = metas[index];
		// Only motor-capable types consume the flag; a Distance joint must not
		// become pinned awake by an unrelated command.
		if (meta.poolIndex < 0)
			return false;

		if (meta.type == .Revolute || meta.type == .Prismatic)
			meta.flags &= ~.ForceBased; // This setter is the rigid velocity motor.

		if (meta.type == .Revolute && meta.poolIndex < revoluteJoints.Count)
		{
			if (enabled)
				meta.flags = meta.flags | .EnableMotor;
			else
				meta.flags = (JointFlags)((uint16)meta.flags & ~(uint16)JointFlags.EnableMotor);

			var joint = ref revoluteJoints[meta.poolIndex];
			joint.motorSpeed = speed;
			joint.maxMotorTorque = maxMagnitude > 0.0f ? maxMagnitude : 0.0f;
			if (!enabled)
				joint.motorImpulse = 0.0f;

			metas[index] = meta;
			return true;
		}

		if (meta.type == .SimpleMotor && meta.poolIndex < auxJoints.Count)
		{
			if (enabled)
				meta.flags = meta.flags | .EnableMotor;
			else
				meta.flags = (JointFlags)((uint16)meta.flags & ~(uint16)JointFlags.EnableMotor);

			var joint = ref auxJoints[meta.poolIndex];
			joint.motorSpeed = speed;
			joint.maxMotorTorque = maxMagnitude > 0.0f ? maxMagnitude : 0.0f;
			if (!enabled)
				joint.motorImpulse = 0.0f;

			metas[index] = meta;
			return true;
		}

		if (meta.type == .Prismatic && meta.poolIndex < prismaticJoints.Count)
		{
			if (enabled)
				meta.flags = meta.flags | .EnableMotor;
			else
				meta.flags = (JointFlags)((uint16)meta.flags & ~(uint16)JointFlags.EnableMotor);

			var joint = ref prismaticJoints[meta.poolIndex];
			joint.motorSpeed = speed;
			joint.maxMotorForce = maxMagnitude > 0.0f ? maxMagnitude : 0.0f;
			if (!enabled)
				joint.motorImpulse = 0.0f;

			metas[index] = meta;
			return true;
		}

		if (meta.type == .Wheel && meta.poolIndex < wheelJoints.Count)
		{
			if (enabled)
				meta.flags = meta.flags | .EnableMotor;
			else
				meta.flags = (JointFlags)((uint16)meta.flags & ~(uint16)JointFlags.EnableMotor);

			var joint = ref wheelJoints[meta.poolIndex];
			joint.motorSpeed = speed;
			joint.maxMotorTorque = maxMagnitude > 0.0f ? maxMagnitude : 0.0f;
			if (!enabled)
				joint.motorImpulse = 0.0f;

			metas[index] = meta;
			return true;
		}

		return false;
	}

	// Queued limit setter. Revolute and rotary-limit joints treat the bounds as
	// angles; a prismatic joint treats them as translations along its axis. The
	// bodies are still woken by the command application.
	public bool SetLimits(JointId id, bool enabled, float lower, float upper)
	{
		int index;
		if (!TryGetMeta(id, out index))
			return false;

		JointMeta meta = metas[index];
		if (meta.poolIndex < 0)
			return false;

		float newLower = lower;
		float newUpper = upper;
		if (newUpper < newLower)
		{
			float swap = newLower;
			newLower = newUpper;
			newUpper = swap;
		}

		if (meta.type == .Revolute && meta.poolIndex < revoluteJoints.Count)
		{
			if (enabled)
				meta.flags = meta.flags | .EnableLimit;
			else
				meta.flags = (JointFlags)((uint16)meta.flags & ~(uint16)JointFlags.EnableLimit);

			var joint = ref revoluteJoints[meta.poolIndex];
			joint.lowerAngle = newLower;
			joint.upperAngle = newUpper;
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;

			metas[index] = meta;
			return true;
		}

		if (meta.type == .RotaryLimit && meta.poolIndex < auxJoints.Count)
		{
			if (enabled)
				meta.flags = meta.flags | .EnableLimit;
			else
				meta.flags = (JointFlags)((uint16)meta.flags & ~(uint16)JointFlags.EnableLimit);

			var joint = ref auxJoints[meta.poolIndex];
			joint.lowerAngle = newLower;
			joint.upperAngle = newUpper;
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;

			metas[index] = meta;
			return true;
		}

		if (meta.type == .Prismatic && meta.poolIndex < prismaticJoints.Count)
		{
			if (enabled)
				meta.flags = meta.flags | .EnableLimit;
			else
				meta.flags = (JointFlags)((uint16)meta.flags & ~(uint16)JointFlags.EnableLimit);

			var joint = ref prismaticJoints[meta.poolIndex];
			joint.lowerTranslation = newLower;
			joint.upperTranslation = newUpper;
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;

			metas[index] = meta;
			return true;
		}

		return false;
	}

	// Queued suspension setter for wheel joints. A frequency of zero makes the
	// suspension rigid (the axial row becomes an equality), so the cached spring
	// impulse is reset whenever the tune changes.
	public bool SetSuspension(JointId id, float frequency, float dampingRatio)
	{
		int index;
		if (!TryGetMeta(id, out index))
			return false;

		JointMeta meta = metas[index];
		if (meta.type != .Wheel || meta.poolIndex < 0 || meta.poolIndex >= wheelJoints.Count)
			return false;

		var joint = ref wheelJoints[meta.poolIndex];
		joint.frequency = frequency > 0.0f ? frequency : 0.0f;
		joint.dampingRatio = dampingRatio;
		joint.springImpulse = 0.0f;

		if (joint.frequency > 0.0f)
			meta.flags = meta.flags | .UseSpring;
		else
			meta.flags = (JointFlags)((uint16)meta.flags & ~(uint16)JointFlags.UseSpring);

		metas[index] = meta;
		return true;
	}

	// Queued soft-weld tune. stiffness 0 makes the weld rigid again; the cached
	// impulses are reset so a tune change never warm-starts from stale values.
	public bool SetWeldSoftness(JointId id, float stiffness, float damping)
	{
		int index;
		if (!TryGetMeta(id, out index))
			return false;

		JointMeta meta = metas[index];
		if (meta.type != .Weld || meta.poolIndex < 0 || meta.poolIndex >= weldJoints.Count)
			return false;

		var joint = ref weldJoints[meta.poolIndex];
		joint.stiffness = stiffness > 0.0f ? stiffness : 0.0f;
		joint.damping = joint.stiffness > 0.0f && damping > 0.0f ? damping : 0.0f;
		joint.pointImpulse = .Zero;
		joint.angularImpulse = 0.0f;

		if (joint.stiffness > 0.0f)
			meta.flags = meta.flags | .UseSpring;
		else
			meta.flags = (JointFlags)((uint16)meta.flags & ~(uint16)JointFlags.UseSpring);

		metas[index] = meta;
		return true;
	}

	// Queued friction caps. The cached impulses are clamped to the new bounds on
	// the next assembly anyway; resetting them keeps the change immediate.
	public bool SetFrictionLimits(JointId id, float maxForce, float maxTorque)
	{
		int index;
		if (!TryGetMeta(id, out index))
			return false;

		JointMeta meta = metas[index];
		if (meta.type != .Friction || meta.poolIndex < 0 || meta.poolIndex >= frictionJoints.Count)
			return false;

		var joint = ref frictionJoints[meta.poolIndex];
		joint.maxForce = maxForce > 0.0f ? maxForce : 0.0f;
		joint.maxTorque = maxTorque > 0.0f ? maxTorque : 0.0f;
		joint.linearImpulse = .Zero;
		joint.angularImpulse = 0.0f;
		return true;
	}

	// Queued motor pose target. linearOffset is in body A's local frame and
	// correctionFactor is clamped to [0, 1]; the cached impulses are reset so the
	// motor follows the new pose without a stale kick.
	public bool SetMotorJointTarget(JointId id, Vector2D linearOffset, float angularOffset, float correctionFactor)
	{
		int index;
		if (!TryGetMeta(id, out index))
			return false;

		JointMeta meta = metas[index];
		if (meta.type != .Motor || meta.poolIndex < 0 || meta.poolIndex >= motorJoints.Count)
			return false;

		var joint = ref motorJoints[meta.poolIndex];
		joint.linearOffset = linearOffset;
		joint.angularOffset = angularOffset;
		joint.correctionFactor = Math.Clamp(correctionFactor, 0.0f, 1.0f);
		joint.linearImpulse = .Zero;
		joint.angularImpulse = 0.0f;
		return true;
	}

	// Queued motor force/torque caps. A motor with both caps at zero keeps its
	// rows inactive and no longer pins its island awake.
	public bool SetMotorJointLimits(JointId id, float maxForce, float maxTorque)
	{
		int index;
		if (!TryGetMeta(id, out index))
			return false;

		JointMeta meta = metas[index];
		if (meta.type != .Motor || meta.poolIndex < 0 || meta.poolIndex >= motorJoints.Count)
			return false;

		var joint = ref motorJoints[meta.poolIndex];
		joint.maxForce = maxForce > 0.0f ? maxForce : 0.0f;
		joint.maxTorque = maxTorque > 0.0f ? maxTorque : 0.0f;
		joint.linearImpulse = .Zero;
		joint.angularImpulse = 0.0f;

		if (joint.maxForce > 0.0f || joint.maxTorque > 0.0f)
			meta.flags = meta.flags | .EnableMotor;
		else
			meta.flags = (JointFlags)((uint16)meta.flags & ~(uint16)JointFlags.EnableMotor);

		metas[index] = meta;
		return true;
	}

	// Queued mouse-target setter. Moving the target also resets the accumulated
	// soft impulse so the drag follows the new point without a stale kick.
	public bool SetTarget(JointId id, Vector2D target)
	{
		int index;
		if (!TryGetMeta(id, out index))
			return false;

		JointMeta meta = metas[index];
		if (meta.type != .Mouse || meta.poolIndex < 0 || meta.poolIndex >= mouseJoints.Count)
			return false;

		var joint = ref mouseJoints[meta.poolIndex];
		joint.target = target;
		joint.pointImpulse = .Zero;
		return true;
	}

	public bool TryGetRevoluteJoint(JointId id, out RevoluteJoint joint)
	{
		int index;
		if (!TryGetMeta(id, out index) || metas[index].type != .Revolute || metas[index].poolIndex < 0)
		{
			joint = default;
			return false;
		}

		joint = revoluteJoints[metas[index].poolIndex];
		return true;
	}

	public bool TryGetPrismaticJoint(JointId id, out PrismaticJoint joint)
	{
		int index;
		if (!TryGetMeta(id, out index) || metas[index].type != .Prismatic
			|| metas[index].poolIndex < 0 || metas[index].poolIndex >= prismaticJoints.Count)
		{
			joint = default;
			return false;
		}

		joint = prismaticJoints[metas[index].poolIndex];
		return true;
	}

	public bool TryGetWheelJoint(JointId id, out WheelJoint joint)
	{
		int index;
		if (!TryGetMeta(id, out index) || metas[index].type != .Wheel
			|| metas[index].poolIndex < 0 || metas[index].poolIndex >= wheelJoints.Count)
		{
			joint = default;
			return false;
		}

		joint = wheelJoints[metas[index].poolIndex];
		return true;
	}

	public bool TryGetMouseJoint(JointId id, out MouseJoint joint)
	{
		int index;
		if (!TryGetMeta(id, out index) || metas[index].type != .Mouse || metas[index].poolIndex < 0)
		{
			joint = default;
			return false;
		}

		joint = mouseJoints[metas[index].poolIndex];
		return true;
	}

	public bool TryGetAuxJoint(JointId id, out AuxJoint joint)
	{
		int index;
		if (!TryGetMeta(id, out index))
		{
			joint = default;
			return false;
		}

		JointMeta meta = metas[index];
		if ((meta.type != .DampedRotarySpring && meta.type != .RotaryLimit && meta.type != .SimpleMotor)
			|| meta.poolIndex < 0 || meta.poolIndex >= auxJoints.Count)
		{
			joint = default;
			return false;
		}

		joint = auxJoints[meta.poolIndex];
		return true;
	}

	public bool TryGetWeldJoint(JointId id, out WeldJoint joint)
	{
		int index;
		if (!TryGetMeta(id, out index) || metas[index].type != .Weld
			|| metas[index].poolIndex < 0 || metas[index].poolIndex >= weldJoints.Count)
		{
			joint = default;
			return false;
		}

		joint = weldJoints[metas[index].poolIndex];
		return true;
	}

	public bool TryGetFrictionJoint(JointId id, out FrictionJoint joint)
	{
		int index;
		if (!TryGetMeta(id, out index) || metas[index].type != .Friction
			|| metas[index].poolIndex < 0 || metas[index].poolIndex >= frictionJoints.Count)
		{
			joint = default;
			return false;
		}

		joint = frictionJoints[metas[index].poolIndex];
		return true;
	}

	public bool TryGetMotorJoint(JointId id, out MotorJoint joint)
	{
		int index;
		if (!TryGetMeta(id, out index) || metas[index].type != .Motor
			|| metas[index].poolIndex < 0 || metas[index].poolIndex >= motorJoints.Count)
		{
			joint = default;
			return false;
		}

		joint = motorJoints[metas[index].poolIndex];
		return true;
	}

	public bool TryGetDistanceJoint(JointId id, out DistanceJoint joint)
	{
		int index;
		if (!TryGetMeta(id, out index) || metas[index].type != .Distance || metas[index].poolIndex < 0)
		{
			joint = default;
			return false;
		}

		joint = distanceJoints[metas[index].poolIndex];
		return true;
	}

	public bool TryGetPulleyJoint(JointId id, out PulleyJoint joint)
	{
		int index;
		if (!TryGetMeta(id, out index) || metas[index].type != .Pulley
			|| metas[index].poolIndex < 0 || metas[index].poolIndex >= pulleyJoints.Count)
		{
			joint = default;
			return false;
		}

		joint = pulleyJoints[metas[index].poolIndex];
		return true;
	}

	public bool TryGetGearJoint(JointId id, out GearJoint joint)
	{
		int index;
		if (!TryGetMeta(id, out index) || metas[index].type != .Gear
			|| metas[index].poolIndex < 0 || metas[index].poolIndex >= gearJoints.Count)
		{
			joint = default;
			return false;
		}

		joint = gearJoints[metas[index].poolIndex];
		return true;
	}

	public bool TryGetGrooveJoint(JointId id, out GrooveJoint joint)
	{
		int index;
		if (!TryGetMeta(id, out index) || metas[index].type != .Groove
			|| metas[index].poolIndex < 0 || metas[index].poolIndex >= grooveJoints.Count)
		{
			joint = default;
			return false;
		}

		joint = grooveJoints[metas[index].poolIndex];
		return true;
	}

	public bool TryGetRatchetJoint(JointId id, out RatchetJoint joint)
	{
		int index;
		if (!TryGetMeta(id, out index) || metas[index].type != .Ratchet
			|| metas[index].poolIndex < 0 || metas[index].poolIndex >= ratchetJoints.Count)
		{
			joint = default;
			return false;
		}

		joint = ratchetJoints[metas[index].poolIndex];
		return true;
	}

	public bool TryGetGenericJoint(JointId id, out GenericJoint joint)
	{
		int index;
		if (!TryGetMeta(id, out index) || metas[index].type != .Generic
			|| metas[index].poolIndex < 0 || metas[index].poolIndex >= genericJoints.Count)
		{
			joint = default;
			return false;
		}

		joint = genericJoints[metas[index].poolIndex];
		return true;
	}

	// collideConnected broadphase rejection. Walks one body's intrusive list in
	// ascending JointId order and drops the pair as soon as an enabled joint
	// without CollideConnected connects the two bodies.
	public bool SuppressesContact(int indexA, int indexB)
	{
		if (indexA < 0 || indexA >= bodies.firstJointIndices.Count)
			return false;

		int jointIndex = bodies.firstJointIndices[indexA];
		while (jointIndex >= 0 && jointIndex < metas.Count)
		{
			JointMeta meta = metas[jointIndex];
			int next = NextLink(jointIndex, indexA);
			if (meta.active && meta.flags.HasFlag(.Enabled) && !meta.flags.HasFlag(.CollideConnected))
			{
				int other = -1;
				if ((int)meta.bodyA.index == indexA)
				{
					if (meta.bodyB.IsValid)
						other = (int)meta.bodyB.index;
				}
				else if (meta.bodyB.IsValid && (int)meta.bodyB.index == indexA)
					other = (int)meta.bodyA.index;

				if (other == indexB)
					return true;
			}

			jointIndex = next;
		}
		return false;
	}

	// Body-list traversal for PhysicsWorld (wake propagation / sleep islands).
	public int FirstJoint(int bodyIndex)
	{
		if (bodyIndex < 0 || bodyIndex >= bodies.firstJointIndices.Count)
			return -1;
		return bodies.firstJointIndices[bodyIndex];
	}

	public int NextJoint(int jointIndex, int bodyIndex)
	{
		if (jointIndex < 0 || jointIndex >= metas.Count)
			return -1;
		return NextLink(jointIndex, bodyIndex);
	}

	public int GetBufferCapacity()
	{
		return metas.Capacity + distanceJoints.Capacity + revoluteJoints.Capacity
			+ prismaticJoints.Capacity + wheelJoints.Capacity
			+ mouseJoints.Capacity + auxJoints.Capacity
			+ weldJoints.Capacity + frictionJoints.Capacity + motorJoints.Capacity
			+ pulleyJoints.Capacity + gearJoints.Capacity
			+ grooveJoints.Capacity + ratchetJoints.Capacity + genericJoints.Capacity
			+ freeMetas.Capacity
			+ freeDistanceJoints.Capacity + freeRevoluteJoints.Capacity
			+ freePrismaticJoints.Capacity + freeWheelJoints.Capacity
			+ freeMouseJoints.Capacity + freeAuxJoints.Capacity
			+ freeWeldJoints.Capacity + freeFrictionJoints.Capacity + freeMotorJoints.Capacity
			+ freePulleyJoints.Capacity + freeGearJoints.Capacity
			+ freeGrooveJoints.Capacity + freeRatchetJoints.Capacity + freeGenericJoints.Capacity
			+ destroyScratch.Capacity + dependentGears.Capacity;
	}

	private int AllocateDistanceSlot()
	{
		int poolIndex;
		if (freeDistanceJoints.Count > 0)
			poolIndex = freeDistanceJoints.PopBack();
		else
		{
			poolIndex = distanceJoints.Count;
			DistanceJoint fresh = default;
			distanceJoints.Add(fresh);
		}

		DistanceJoint joint = default;
		distanceJoints[poolIndex] = joint;
		return poolIndex;
	}

	private int AllocateRevoluteSlot()
	{
		int poolIndex;
		if (freeRevoluteJoints.Count > 0)
			poolIndex = freeRevoluteJoints.PopBack();
		else
		{
			poolIndex = revoluteJoints.Count;
			RevoluteJoint fresh = default;
			revoluteJoints.Add(fresh);
		}

		RevoluteJoint joint = default;
		revoluteJoints[poolIndex] = joint;
		return poolIndex;
	}

	private int AllocatePrismaticSlot()
	{
		int poolIndex;
		if (freePrismaticJoints.Count > 0)
			poolIndex = freePrismaticJoints.PopBack();
		else
		{
			poolIndex = prismaticJoints.Count;
			PrismaticJoint fresh = default;
			prismaticJoints.Add(fresh);
		}

		PrismaticJoint joint = default;
		prismaticJoints[poolIndex] = joint;
		return poolIndex;
	}

	private int AllocateWheelSlot()
	{
		int poolIndex;
		if (freeWheelJoints.Count > 0)
			poolIndex = freeWheelJoints.PopBack();
		else
		{
			poolIndex = wheelJoints.Count;
			WheelJoint fresh = default;
			wheelJoints.Add(fresh);
		}

		WheelJoint joint = default;
		wheelJoints[poolIndex] = joint;
		return poolIndex;
	}

	private int AllocateMouseSlot()
	{
		int poolIndex;
		if (freeMouseJoints.Count > 0)
			poolIndex = freeMouseJoints.PopBack();
		else
		{
			poolIndex = mouseJoints.Count;
			MouseJoint fresh = default;
			mouseJoints.Add(fresh);
		}

		MouseJoint joint = default;
		mouseJoints[poolIndex] = joint;
		return poolIndex;
	}

	private int AllocateAuxSlot()
	{
		int poolIndex;
		if (freeAuxJoints.Count > 0)
			poolIndex = freeAuxJoints.PopBack();
		else
		{
			poolIndex = auxJoints.Count;
			AuxJoint fresh = default;
			auxJoints.Add(fresh);
		}

		AuxJoint joint = default;
		auxJoints[poolIndex] = joint;
		return poolIndex;
	}

	private int AllocateWeldSlot()
	{
		int poolIndex;
		if (freeWeldJoints.Count > 0)
			poolIndex = freeWeldJoints.PopBack();
		else
		{
			poolIndex = weldJoints.Count;
			WeldJoint fresh = default;
			weldJoints.Add(fresh);
		}

		WeldJoint joint = default;
		weldJoints[poolIndex] = joint;
		return poolIndex;
	}

	private int AllocateFrictionSlot()
	{
		int poolIndex;
		if (freeFrictionJoints.Count > 0)
			poolIndex = freeFrictionJoints.PopBack();
		else
		{
			poolIndex = frictionJoints.Count;
			FrictionJoint fresh = default;
			frictionJoints.Add(fresh);
		}

		FrictionJoint joint = default;
		frictionJoints[poolIndex] = joint;
		return poolIndex;
	}

	private int AllocateMotorSlot()
	{
		int poolIndex;
		if (freeMotorJoints.Count > 0)
			poolIndex = freeMotorJoints.PopBack();
		else
		{
			poolIndex = motorJoints.Count;
			MotorJoint fresh = default;
			motorJoints.Add(fresh);
		}

		MotorJoint joint = default;
		motorJoints[poolIndex] = joint;
		return poolIndex;
	}

	private int AllocatePulleySlot()
	{
		int poolIndex;
		if (freePulleyJoints.Count > 0)
			poolIndex = freePulleyJoints.PopBack();
		else
		{
			poolIndex = pulleyJoints.Count;
			PulleyJoint fresh = default;
			pulleyJoints.Add(fresh);
		}

		PulleyJoint joint = default;
		pulleyJoints[poolIndex] = joint;
		return poolIndex;
	}

	private int AllocateGearSlot()
	{
		int poolIndex;
		if (freeGearJoints.Count > 0)
			poolIndex = freeGearJoints.PopBack();
		else
		{
			poolIndex = gearJoints.Count;
			GearJoint fresh = default;
			gearJoints.Add(fresh);
		}

		GearJoint joint = default;
		gearJoints[poolIndex] = joint;
		return poolIndex;
	}

	private int AllocateGrooveSlot()
	{
		int poolIndex;
		if (freeGrooveJoints.Count > 0)
			poolIndex = freeGrooveJoints.PopBack();
		else
		{
			poolIndex = grooveJoints.Count;
			GrooveJoint fresh = default;
			grooveJoints.Add(fresh);
		}

		GrooveJoint joint = default;
		grooveJoints[poolIndex] = joint;
		return poolIndex;
	}

	private int AllocateRatchetSlot()
	{
		int poolIndex;
		if (freeRatchetJoints.Count > 0)
			poolIndex = freeRatchetJoints.PopBack();
		else
		{
			poolIndex = ratchetJoints.Count;
			RatchetJoint fresh = default;
			ratchetJoints.Add(fresh);
		}

		RatchetJoint joint = default;
		ratchetJoints[poolIndex] = joint;
		return poolIndex;
	}

	private int AllocateGenericSlot()
	{
		int poolIndex;
		if (freeGenericJoints.Count > 0)
			poolIndex = freeGenericJoints.PopBack();
		else
		{
			poolIndex = genericJoints.Count;
			GenericJoint fresh = default;
			genericJoints.Add(fresh);
		}

		GenericJoint joint = default;
		genericJoints[poolIndex] = joint;
		return poolIndex;
	}

	private int NextLink(int jointIndex, int bodyIndex)
	{
		JointMeta meta = metas[jointIndex];
		if ((int)meta.bodyA.index == bodyIndex)
			return meta.nextJointIndexA;
		return meta.nextJointIndexB;
	}

	private void SetNextLink(int jointIndex, int bodyIndex, int next)
	{
		if ((int)metas[jointIndex].bodyA.index == bodyIndex)
			metas[jointIndex].nextJointIndexA = next;
		else
			metas[jointIndex].nextJointIndexB = next;
	}

	// Sorted (ascending joint index) insertion keeps every body list in
	// deterministic JointId order regardless of free-list reuse.
	private void AttachToChain(int jointIndex, int bodyIndex)
	{
		if (bodyIndex < 0 || bodyIndex >= bodies.firstJointIndices.Count)
			return;

		int head = bodies.firstJointIndices[bodyIndex];
		if (head < 0 || head > jointIndex)
		{
			SetNextLink(jointIndex, bodyIndex, head);
			bodies.firstJointIndices[bodyIndex] = jointIndex;
			return;
		}

		int previous = head;
		while (true)
		{
			int next = NextLink(previous, bodyIndex);
			if (next < 0 || next > jointIndex)
			{
				SetNextLink(previous, bodyIndex, jointIndex);
				SetNextLink(jointIndex, bodyIndex, next);
				return;
			}
			previous = next;
		}
	}

	private void DetachFromChain(int jointIndex, int bodyIndex)
	{
		if (bodyIndex < 0 || bodyIndex >= bodies.firstJointIndices.Count)
			return;

		int head = bodies.firstJointIndices[bodyIndex];
		if (head < 0)
			return;

		if (head == jointIndex)
		{
			bodies.firstJointIndices[bodyIndex] = NextLink(jointIndex, bodyIndex);
			return;
		}

		int previous = head;
		while (previous >= 0)
		{
			int next = NextLink(previous, bodyIndex);
			if (next == jointIndex)
			{
				SetNextLink(previous, bodyIndex, NextLink(jointIndex, bodyIndex));
				return;
			}
			previous = next;
		}
	}
}


// ---------------------------------------------------------------------------
// src/Joints/JointType.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Every joint kind the engine exposes. Distance (P6a), Revolute and Mouse (P6b),
// DampedRotarySpring/RotaryLimit/SimpleMotor (P6c), Prismatic and Wheel (P7a),
// Weld/Friction/Motor (P7b), Pulley/Gear (P7c) and Groove/Ratchet/Generic
// (P7d) are implemented. The numeric order is the deterministic sort key used
// to order joint constraint blocks by (type, jointIndex) during assembly, so
// adding a type later never reorders existing ones.
public enum JointType : uint8
{
	None = 0,
	Distance = 1,
	Revolute = 2,
	Prismatic = 3,
	Wheel = 4,
	Weld = 5,
	Friction = 6,
	Mouse = 7,
	Pulley = 8,
	Gear = 9,
	Motor = 10,
	Groove = 11,
	RotaryLimit = 12,
	Ratchet = 13,
	DampedRotarySpring = 14,
	SimpleMotor = 15,
	Generic = 16
}

// Per-joint configuration flags. Enabled and CollideConnected describe the
// pair-level behavior; EnableLimit/EnableMotor/UseSpring keep the connected
// bodies awake and drive the extra limit/motor/soft rows during assembly.
public enum JointFlags : uint16
{
	None = 0,
	Enabled = 1,
	CollideConnected = 2,
	EnableLimit = 4,
	EnableMotor = 8,
	UseSpring = 16,
	Breakable = 32,
	IsWorldAnchor = 64,
	ForceBased = 128,      // Spring / motor row uses stiffness and damping coefficients
	RequiresDynamic = 256  // Retired when neither endpoint is dynamic
}


// ---------------------------------------------------------------------------
// src/Joints/LiveJoints.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

// Edits and teleports of live joints. Edits are queued, never move a body by
// themselves and start the joint cold; the position solver closes any new error
// without turning it into velocity.
extension PhysicsWorld
{
	private List<int> carriedBodies = new .() ~ delete _;

	// Body-local anchors of a two-body fixed, hinge, slider, rope or spring joint.
	public JointConfigError SetJointAnchors(JointId id, Vector2D anchorA, Vector2D anchorB)
	{
		return QueueJointEdit(JointEdit(.SetJointAnchors, id, anchorA, anchorB));
	}

	// Slider only. As at creation, relative rotation is locked where axisB is
	// parallel to axisA.
	public JointConfigError SetJointAxis(JointId id, Vector2D axisA, Vector2D axisB)
	{
		return QueueJointEdit(JointEdit(.SetJointAxis, id, axisA, axisB));
	}

	// Fixed joint only: both local anchor poses.
	public JointConfigError SetJointFrames(JointId id, BodyTransform frameA, BodyTransform frameB)
	{
		PhysicsCommand command = JointEdit(.SetJointFrames, id, frameA.position, frameB.position);
		command.scalar = frameA.rotation;
		command.scalar2 = frameB.rotation;
		return QueueJointEdit(command);
	}

	// 1 live, 0 absent, -1 unavailable. Magnitudes of the last solve (N, Nm).
	public int JointReaction(JointId id, out float force, out float torque)
	{
		force = 0.0f;
		torque = 0.0f;
		using (syncMonitor.Enter())
		{
			int index;
			if (!joints.TryGetMeta(id, out index))
				return joints.IsPending(id) ? -1 : 0;
			force = joints.metas[index].reactionForce;
			torque = joints.metas[index].reactionTorque;
			return 1;
		}
	}

	// Breaks reported by the last Step, in JointId order. Writes the first
	// events.Length and returns the total; reading does not consume.
	public int JointBreakEvents(Span<JointBreakEvent> events)
	{
		using (syncMonitor.Enter())
		{
			int total = jointEvents.breakEvents.Count;
			for (int i = 0; i < Math.Min(total, events.Length); i++)
				events[i] = jointEvents.breakEvents[i];
			return total;
		}
	}

	private static PhysicsCommand JointEdit(PhysicsCommandType type, JointId id, Vector2D a, Vector2D b)
	{
		PhysicsCommand command = .();
		command.type = type;
		command.joint = id;
		command.vector = a;
		command.point = b;
		return command;
	}

	private JointConfigError QueueJointEdit(PhysicsCommand command)
	{
		using (syncMonitor.Enter())
		{
			JointConfigError error = ValidateJointEdit(command);
			if (error == .None)
				QueueLocal(command);
			return error;
		}
	}

	private JointConfigError ValidateJointEdit(PhysicsCommand command)
	{
		int index;
		if (!joints.TryGetMeta(command.joint, out index))
			return .InvalidJoint;

		JointMeta meta = joints.metas[index];
		bool supported;
		switch (command.type)
		{
		case .SetJointAnchors:
			supported = meta.type == .Weld || meta.type == .Revolute || meta.type == .Prismatic || meta.type == .Distance;
		case .SetJointAxis:
			supported = meta.type == .Prismatic;
		default:
			supported = meta.type == .Weld;
		}
		// World-anchored joints store a world point instead of anchor B.
		if (!supported || !meta.bodyB.IsValid)
			return .UnsupportedKind;

		if (!Finite(command.vector.x) || !Finite(command.vector.y) || !Finite(command.point.x) || !Finite(command.point.y)
			|| !Finite(command.scalar) || !Finite(command.scalar2))
			return .InvalidSettings;
		if (command.type == .SetJointAxis)
		{
			Vector2D axisA = command.vector;
			Vector2D axisB = command.point;
			if (!TryUnitAxis(ref axisA) || !TryUnitAxis(ref axisB))
				return .InvalidSettings;
		}
		return .None;
	}

	// Revalidated here: queued (networked) commands skip the public setters.
	private void ApplyJointEdit(PhysicsCommand command)
	{
		if (ValidateJointEdit(command) != .None)
			return;

		int index = (int)command.joint.index;
		JointMeta meta = joints.metas[index];
		if (command.type == .SetJointAnchors)
		{
			if (meta.type == .Weld)
			{
				var joint = ref joints.weldJoints[meta.poolIndex];
				joint.localAnchorA = command.vector;
				joint.localAnchorB = command.point;
			}
			else if (meta.type == .Revolute)
			{
				var joint = ref joints.revoluteJoints[meta.poolIndex];
				joint.localAnchorA = command.vector;
				joint.localAnchorB = command.point;
			}
			else if (meta.type == .Prismatic)
			{
				var joint = ref joints.prismaticJoints[meta.poolIndex];
				joint.localAnchorA = command.vector;
				joint.localAnchorB = command.point;
			}
			else
			{
				var joint = ref joints.distanceJoints[meta.poolIndex];
				joint.localAnchorA = command.vector;
				joint.localAnchorB = command.point;
			}
		}
		else if (command.type == .SetJointAxis)
		{
			Vector2D axisA = command.vector;
			Vector2D axisB = command.point;
			TryUnitAxis(ref axisA);
			TryUnitAxis(ref axisB);
			var joint = ref joints.prismaticJoints[meta.poolIndex];
			joint.localAxisA = axisA;
			joint.referenceAngle = NearestAngle(PhysicsMath.Atan2(axisA.y, axisA.x) - PhysicsMath.Atan2(axisB.y, axisB.x), meta.bodyA, meta.bodyB);
		}
		else
		{
			var joint = ref joints.weldJoints[meta.poolIndex];
			joint.localAnchorA = command.vector;
			joint.localAnchorB = command.point;
			joint.referenceAngle = NearestAngle(command.scalar - command.scalar2, meta.bodyA, meta.bodyB);
		}

		joints.ClearImpulses(index);
		WakeJointBodies(command.joint);
	}

	// SetPose with carry: every body reachable from this one through enabled
	// joints and dynamic bodies gets the same rigid motion, velocities included.
	// World anchors stay put.
	private void TeleportCarrying(BodyId id, Vector2D position, float rotation)
	{
		int root;
		if (!storage.TryGetIndex(id, out root))
			return;

		// shortcut: Contains makes this O(n^2); use a mark array for huge assemblies.
		carriedBodies.Clear();
		carriedBodies.Add(root);
		for (int i = 0; i < carriedBodies.Count; i++)
		{
			int index = carriedBodies[i];
			for (int jointIndex = joints.FirstJoint(index); jointIndex >= 0; jointIndex = joints.NextJoint(jointIndex, index))
			{
				JointMeta meta = joints.metas[jointIndex];
				if (!meta.flags.HasFlag(.Enabled) || !meta.bodyB.IsValid)
					continue;
				BodyId other = (int)meta.bodyA.index == index ? meta.bodyB : meta.bodyA;
				if (joints.IsDynamic(other) && !carriedBodies.Contains((int)other.index))
					carriedBodies.Add((int)other.index);
			}
		}

		Vector2D pivot = storage.positions[root];
		float turn = rotation - storage.rotations[root];
		for (int index in carriedBodies)
		{
			BodyId body = storage.GetId(index);
			Vector2D target = position + (storage.positions[index] - pivot).Rotate(turn);
			float angle = storage.rotations[index] + turn;
			storage.velocities[index] = storage.velocities[index].Rotate(turn);
			TeleportBody(body, target, angle);
		}
	}

	// A teleport starts the body's joints cold and keeps each joint angle on the
	// turn nearest its old value, so a large rotation never unwinds a limit.
	private void ReanchorJoints(int index, float turn)
	{
		for (int jointIndex = joints.FirstJoint(index); jointIndex >= 0; jointIndex = joints.NextJoint(jointIndex, index))
		{
			JointMeta meta = joints.metas[jointIndex];
			// The joint angle is B - A, or A alone for a world anchor.
			float change = (meta.bodyB.IsValid && (int)meta.bodyA.index == index) ? -turn : turn;
			float shift = PhysicsMath.TwoPi * (float)Math.Round(change / PhysicsMath.TwoPi);
			if (meta.type == .Revolute)
				joints.revoluteJoints[meta.poolIndex].referenceAngle += shift;
			else if (meta.type == .Prismatic)
				joints.prismaticJoints[meta.poolIndex].referenceAngle += shift;
			else if (meta.type == .Weld)
				joints.weldJoints[meta.poolIndex].referenceAngle += shift;
			joints.ClearImpulses(jointIndex);
			WakeJointBodies(.((uint32)jointIndex, meta.generation));
		}
	}

	// Pending break destroys are not part of a snapshot, but the reactions that
	// caused them are: drop the stale ones and derive them again.
	private void RequeueJointBreaks()
	{
		commands.RemoveJointBreaks();
		for (int i = 0; i < joints.metas.Count; i++)
		{
			JointMeta meta = joints.metas[i];
			if (meta.active && meta.flags.HasFlag(.Breakable)
				&& (meta.reactionForce > meta.breakForce || meta.reactionTorque > meta.breakTorque))
				QueueJointBreak(.((uint32)i, meta.generation), tickCount); // already advanced
		}
	}

	private void QueueJointBreak(JointId id, uint64 targetTick)
	{
		PhysicsCommand command = PhysicsCommand.DestroyJoint(id, targetTick, commands.NextSequenceId());
		command.boolValue = true; // marks a break, see RemoveJointBreaks
		commands.Enqueue(command);
	}
}


// ---------------------------------------------------------------------------
// src/Joints/MouseJoint.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Tuned data of one Mouse (drag) joint. Two soft rows pull a body-local anchor
// towards a world-space target, each row limited by maxForce. The anchor is
// converted at creation; the target is refreshed by SetTarget and may move
// every tick. Accumulated impulses live here for warm starting and rollback.
[System.Reflect(.NonStaticFields)]
public struct MouseJoint
{
	public Vector2D localAnchorA;      // Body-local grabbed point
	public Vector2D target;            // World-space target

	public float maxForce;             // Force clamp (N)
	public float frequency;            // Spring frequency in Hz
	public float dampingRatio;         // Spring damping ratio

	public Vector2D pointImpulse;      // Accumulated soft-row impulse (rows 0-1)
	public float reactionImpulse;      // Impulse magnitude copied at publish
}


// ---------------------------------------------------------------------------
// src/Joints/PrismaticJoint.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Tuned data of one Prismatic (slider) joint. The perpendicular row keeps the
// body-local anchors on the axis, the angular row holds the relative angle at
// referenceAngle, and the optional limit/motor rows constrain the translation
// along the axis. localAxisA is stored normalized in body A's local space so a
// rotating body A drags its slider axis with it. The accumulators live here for
// warm starting, snapshots and the state hash.
[System.Reflect(.NonStaticFields)]
public struct PrismaticJoint
{
	public Vector2D localAnchorA;
	public Vector2D localAnchorB;
	public Vector2D worldAnchorB;      // Fixed world point when bodyB is Invalid
	public Vector2D localAxisA;        // Unit slider axis in body A local space

	public float referenceAngle;       // Captured relative angle at creation
	public float lowerTranslation;     // Lower translation limit (m)
	public float upperTranslation;     // Upper translation limit (m)

	// Force-based motor (JointFlags.ForceBased): stiffness toward motorTarget plus
	// damping toward motorSpeed, capped by the motor force/torque.
	public float motorStiffness;
	public float motorDamping;
	public float motorTarget;
	public float motorSpeed;           // Target relative axial speed (m/s)
	public float maxMotorForce;        // Motor force cap (N)

	public float perpImpulse;          // Accumulated perpendicular-row impulse
	public float angularImpulse;       // Accumulated angular-equality impulse
	public float lowerImpulse;         // Accumulated lower-limit impulse (>= 0)
	public float upperImpulse;         // Accumulated upper-limit impulse (<= 0)
	public float motorImpulse;         // Accumulated motor impulse

	public float reactionImpulse;      // Combined linear impulse magnitude
	public float reactionTorqueImpulse; // Angular impulse magnitude
}


// ---------------------------------------------------------------------------
// src/Joints/ProviderJoints.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints
{
	// Live hinge (radians, rad/s, Nm) or slider (metres, m/s, N) controls. The motor
	// is force based: stiffness toward targetPosition plus damping toward
	// targetVelocity, capped by maxForce; both coefficients zero means no force.
	public struct JointControls
	{
		public bool limitEnabled;
		public bool motorEnabled;
		public float minimum;
		public float maximum;
		public float targetPosition;
		public float targetVelocity;
		public float stiffness;
		public float damping;
		public float maxForce;
	}

	public enum JointConfigError
	{
		None,
		InvalidJoint,
		UnsupportedKind,
		InvalidSettings
	}

	public enum JointStatusBits : uint8
	{
		None = 0,
		Enabled = 1,
		LimitActive = 2, // A hinge/slider limit pushed in the last solve, or the rope is taut
		MotorActive = 4  // The motor is on and able to apply force
	}
}

namespace Stampede2D
{
	// The provider-shaped joint surface: five kinds between two distinct bodies,
	// anchors and axes in body-local space. Every constructor is immediate, never
	// moves a body and returns JointId.Invalid on bad input or when neither body is
	// dynamic. Such a joint is retired if a later motion change leaves no dynamic end.
	extension PhysicsWorld
	{
		// World(bodyA)*frameA and world(bodyB)*frameB are driven to coincide, so the
		// relative rotation held is frameA.rotation - frameB.rotation.
		public JointId CreateFixedJoint(BodyId bodyA, BodyId bodyB, BodyTransform frameA, BodyTransform frameB, bool collideConnected = false)
		{
			using (syncMonitor.Enter())
			{
				if (!CanJoin(bodyA, bodyB, frameA.position, frameB.position) || !Finite(frameA.rotation) || !Finite(frameB.rotation))
					return .Invalid;
				WeldJointDef def = .Default();
				def.bodyA = bodyA;
				def.bodyB = bodyB;
				def.localAnchorA = frameA.position;
				def.localAnchorB = frameB.position;
				def.captureReferenceAngle = false;
				def.referenceAngle = NearestAngle(frameA.rotation - frameB.rotation, bodyA, bodyB);
				def.collideConnected = collideConnected;
				return FinishProviderJoint(joints.CreateWeldJoint(def), bodyA, bodyB);
			}
		}

		// The joint angle is rotationB - rotationA.
		public JointId CreateHingeJoint(BodyId bodyA, BodyId bodyB, Vector2D anchorA, Vector2D anchorB, bool collideConnected = false)
		{
			using (syncMonitor.Enter())
			{
				if (!CanJoin(bodyA, bodyB, anchorA, anchorB))
					return .Invalid;
				RevoluteJointDef def = .Default();
				def.bodyA = bodyA;
				def.bodyB = bodyB;
				def.localAnchorA = anchorA;
				def.localAnchorB = anchorB;
				def.captureReferenceAngle = false;
				def.referenceAngle = NearestAngle(0.0f, bodyA, bodyB);
				def.collideConnected = collideConnected;
				return FinishProviderJoint(joints.CreateRevoluteJoint(def), bodyA, bodyB);
			}
		}

		// Travel is the anchor separation along A's axis. Relative rotation is locked
		// where axisB is parallel to axisA. Axes may have any nonzero length.
		public JointId CreateSliderJoint(BodyId bodyA, BodyId bodyB, Vector2D anchorA, Vector2D anchorB,
			Vector2D axisA, Vector2D axisB, bool collideConnected = false)
		{
			using (syncMonitor.Enter())
			{
				Vector2D unitA = axisA;
				Vector2D unitB = axisB;
				if (!CanJoin(bodyA, bodyB, anchorA, anchorB) || !TryUnitAxis(ref unitA) || !TryUnitAxis(ref unitB))
					return .Invalid;
				PrismaticJointDef def = .Default();
				def.bodyA = bodyA;
				def.bodyB = bodyB;
				def.localAnchorA = anchorA;
				def.localAnchorB = anchorB;
				def.localAxisA = unitA;
				def.captureReferenceAngle = false;
				def.referenceAngle = NearestAngle(PhysicsMath.Atan2(unitA.y, unitA.x) - PhysicsMath.Atan2(unitB.y, unitB.x), bodyA, bodyB);
				def.collideConnected = collideConnected;
				return FinishProviderJoint(joints.CreatePrismaticJoint(def), bodyA, bodyB);
			}
		}

		public JointId CreateRopeJoint(BodyId bodyA, BodyId bodyB, Vector2D anchorA, Vector2D anchorB, float maxLength, bool collideConnected = false)
		{
			using (syncMonitor.Enter())
			{
				if (!CanJoin(bodyA, bodyB, anchorA, anchorB) || !NonNegative(maxLength))
					return .Invalid;
				DistanceJointDef def = .Rope(bodyA, bodyB, anchorA, anchorB, maxLength);
				def.collideConnected = collideConnected;
				return FinishProviderJoint(joints.CreateDistanceJoint(def), bodyA, bodyB);
			}
		}

		// Force-based spring-damper: stiffness in N/m, damping in N s/m.
		public JointId CreateSpringJoint(BodyId bodyA, BodyId bodyB, Vector2D anchorA, Vector2D anchorB,
			float length, float stiffness, float damping, bool collideConnected = false)
		{
			using (syncMonitor.Enter())
			{
				if (!CanJoin(bodyA, bodyB, anchorA, anchorB) || !NonNegative(length) || !NonNegative(stiffness) || !NonNegative(damping))
					return .Invalid;
				DistanceJointDef def = .Hard(bodyA, bodyB, anchorA, anchorB, length);
				def.collideConnected = collideConnected;
				JointId id = FinishProviderJoint(joints.CreateDistanceJoint(def), bodyA, bodyB);
				ref JointMeta meta = ref joints.metas[(int)id.index];
				meta.flags |= .UseSpring | .ForceBased;
				var joint = ref joints.distanceJoints[meta.poolIndex];
				joint.stiffness = stiffness;
				joint.damping = damping;
				return id;
			}
		}

		// Hinge and slider only. All values are validated, enabled or not, before
		// anything changes; success clears cached impulses and wakes both bodies.
		public JointConfigError ConfigureJoint(JointId id, JointControls controls)
		{
			using (syncMonitor.Enter())
			{
				JointConfigError error = ValidateJointControls(id, controls);
				if (error == .None)
					QueueLocal(PhysicsCommand.ConfigureJoint(id, controls));
				return error;
			}
		}

		// 1 live, 0 absent, -1 unavailable (slot reserved, create command not applied yet).
		public int JointStatus(JointId id, out JointStatusBits bits)
		{
			bits = .None;
			using (syncMonitor.Enter())
			{
				int index;
				if (!joints.TryGetMeta(id, out index))
					return joints.IsPending(id) ? -1 : 0;

				JointMeta meta = joints.metas[index];
				if (!meta.flags.HasFlag(.Enabled))
					return 1;
				bits = .Enabled;

				bool limit = false;
				bool motor = false;
				bool forceBased = meta.flags.HasFlag(.ForceBased);
				if (meta.type == .Revolute)
				{
					var joint = ref joints.revoluteJoints[meta.poolIndex];
					limit = joint.lowerImpulse != 0.0f || joint.upperImpulse != 0.0f;
					motor = joint.maxMotorTorque > 0.0f && (!forceBased || joint.motorStiffness > 0.0f || joint.motorDamping > 0.0f);
				}
				else if (meta.type == .Prismatic)
				{
					var joint = ref joints.prismaticJoints[meta.poolIndex];
					limit = joint.lowerImpulse != 0.0f || joint.upperImpulse != 0.0f;
					motor = joint.maxMotorForce > 0.0f && (!forceBased || joint.motorStiffness > 0.0f || joint.motorDamping > 0.0f);
				}
				else if (meta.type == .Distance && !meta.flags.HasFlag(.UseSpring))
				{
					var joint = ref joints.distanceJoints[meta.poolIndex];
					// Geometric: a rope at rest sleeps and drops its impulse.
					Vector2D endA = storage.positions[(int)meta.bodyA.index] + joint.localAnchorA.Rotate(storage.rotations[(int)meta.bodyA.index]);
					Vector2D endB = storage.positions[(int)meta.bodyB.index] + joint.localAnchorB.Rotate(storage.rotations[(int)meta.bodyB.index]);
					limit = joint.maxLength > joint.minLength && (endB - endA).Length >= joint.maxLength - PhysicsSettings.JointLinearSlop;
				}
				else if (meta.type == .SimpleMotor || meta.type == .Wheel)
					motor = true;

				if (limit)
					bits |= .LimitActive;
				if (motor && meta.flags.HasFlag(.EnableMotor))
					bits |= .MotorActive;
				return 1;
			}
		}

		private JointConfigError ValidateJointControls(JointId id, JointControls c)
		{
			int index;
			if (!joints.TryGetMeta(id, out index))
				return .InvalidJoint;
			if (joints.metas[index].type != .Revolute && joints.metas[index].type != .Prismatic)
				return .UnsupportedKind;
			if (!Finite(c.minimum) || !Finite(c.maximum) || !(c.minimum <= c.maximum)
				|| !Finite(c.targetPosition) || !Finite(c.targetVelocity)
				|| !NonNegative(c.stiffness) || !NonNegative(c.damping) || !NonNegative(c.maxForce))
				return .InvalidSettings;
			return .None;
		}

		private static bool Finite(float value) => Math.Abs(value) <= float.MaxValue;

		private static bool NonNegative(float value) => value >= 0.0f && value <= float.MaxValue;

		private static bool TryUnitAxis(ref Vector2D axis)
		{
			if (!Finite(axis.x) || !Finite(axis.y))
				return false;
			// Scale by the largest component first so tiny and huge axes survive.
			float scale = Math.Max(Math.Abs(axis.x), Math.Abs(axis.y));
			if (scale == 0.0f)
				return false;
			axis = Vector2D(axis.x / scale, axis.y / scale).Normalized;
			return true;
		}

		private bool CanJoin(BodyId bodyA, BodyId bodyB, Vector2D anchorA, Vector2D anchorB)
		{
			return bodyA != bodyB && storage.IsValid(bodyA) && storage.IsValid(bodyB)
				&& (joints.IsDynamic(bodyA) || joints.IsDynamic(bodyB))
				&& Finite(anchorA.x) && Finite(anchorA.y) && Finite(anchorB.x) && Finite(anchorB.y);
		}

		// The equivalent of 'angle' (mod 2 pi) closest to the current relative rotation,
		// so a body that has accumulated whole turns is not unwound.
		private float NearestAngle(float angle, BodyId bodyA, BodyId bodyB)
		{
			float current = storage.rotations[(int)bodyB.index] - storage.rotations[(int)bodyA.index];
			return angle + PhysicsMath.TwoPi * (float)Math.Round((current - angle) / PhysicsMath.TwoPi);
		}

		private JointId FinishProviderJoint(JointId id, BodyId bodyA, BodyId bodyB)
		{
			joints.metas[(int)id.index].flags |= .RequiresDynamic;
			storage.WakeBody(bodyA);
			storage.WakeBody(bodyB);
			return id;
		}
	}
}


// ---------------------------------------------------------------------------
// src/Joints/PulleyJoint.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Tuned data of one Pulley joint. Each body owns an anchor that is pulled toward
// its own fixed ground anchor; the two rope lengths are coupled by
// lengthA + ratio * lengthB = constant, so hauling one side in by d feeds the
// other side out by ratio * d. ratio > 1 is the block-and-tackle mechanical
// advantage: body B feels ratio times the rope tension applied to body A.
// groundAnchorA/B are world points (they never move); localAnchorA/B are body
// local. lengthA/lengthB are the current rope lengths, refreshed every assembly
// so queries, snapshots and the state hash see the solved state.
[System.Reflect(.NonStaticFields)]
public struct PulleyJoint
{
	public Vector2D groundAnchorA;
	public Vector2D groundAnchorB;
	public Vector2D localAnchorA;
	public Vector2D localAnchorB;

	public float lengthA;              // Current rope length from ground A
	public float lengthB;              // Current rope length from ground B
	public float ratio;                // lengthA + ratio * lengthB = constant
	public float constant;             // Captured at creation

	public float impulse;              // Accumulated solver impulse (warm start)
	public float reactionImpulse;      // Accumulated impulse copied out at publish
}


// ---------------------------------------------------------------------------
// src/Joints/RatchetJoint.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Tuned data of one Ratchet joint. It is an angular-only one-way constraint: the
// relative angle may increase freely (the pawl climbs over teeth spaced `pitch`
// radians apart and offset by `phase`), but a unilateral row with a
// non-negative impulse blocks the relative angle from falling below the latched
// tooth. `toothAngle` is solver state: it is advanced forward as the ratchet
// climbs and serialized so snapshots and the state hash agree bit for bit.
[System.Reflect(.NonStaticFields)]
public struct RatchetJoint
{
	public float referenceAngle;       // Captured relative angle at creation
	public float pitch;                // Angular distance between teeth (rad)
	public float phase;                // Tooth offset in the relative-angle frame

	public float toothAngle;           // Latched engaged tooth (relative angle)
	public float impulse;              // Accumulated one-way angular impulse (>= 0)

	public float reactionTorqueImpulse; // |impulse| copied at publish
}


// ---------------------------------------------------------------------------
// src/Joints/RevoluteJoint.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Tuned data of one Revolute (hinge/pin) joint. The two point rows keep the
// body-local anchors coincident, the optional limit row clamps the relative
// angle, and the optional motor row drives the relative angular velocity. The
// accumulators are stored here (not in the solver) so snapshots, the state hash
// and warm starting all carry them naturally.
[System.Reflect(.NonStaticFields)]
public struct RevoluteJoint
{
	public Vector2D localAnchorA;
	public Vector2D localAnchorB;
	public Vector2D worldAnchorB;      // Fixed world point when bodyB is Invalid

	public float referenceAngle;       // Captured relative angle at creation
	public float lowerAngle;           // Lower angle limit (radians)
	public float upperAngle;           // Upper angle limit (radians)

	// Force-based motor (JointFlags.ForceBased): stiffness toward motorTarget plus
	// damping toward motorSpeed, capped by the motor force/torque.
	public float motorStiffness;
	public float motorDamping;
	public float motorTarget;
	public float motorSpeed;           // Target relative angular velocity
	public float maxMotorTorque;       // Motor torque cap

	public float frequency;            // Soft-limit frequency in Hz (0 = hard limit)
	public float dampingRatio;         // Soft-limit damping ratio

	public Vector2D pointImpulse;      // Accumulated point impulse (rows 0-1)
	public float lowerImpulse;         // Accumulated lower-limit impulse (>= 0)
	public float upperImpulse;         // Accumulated upper-limit impulse (<= 0)
	public float motorImpulse;         // Accumulated motor impulse

	public float reactionImpulse;      // Point impulse magnitude copied at publish
	public float reactionTorqueImpulse; // Limit/motor impulse magnitude at publish
}


// ---------------------------------------------------------------------------
// src/Joints/WeldJoint.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Tuned data of one Weld (fixed) joint. Two point rows make the body-local
// anchors coincident and one angular row holds the relative angle at
// referenceAngle, so the two bodies behave as one rigid body. stiffness 0 keeps
// the weld fully rigid; a positive stiffness (N/m for the point rows, N m/rad
// for the angular row) with damping (N s/m, N m s/rad) turns every row into the
// Box2D soft row form (gamma/bias), which lets the weld deflect under load and
// recover. The accumulated impulses live here for warm starting, snapshots and
// the state hash.
[System.Reflect(.NonStaticFields)]
public struct WeldJoint
{
	public Vector2D localAnchorA;
	public Vector2D localAnchorB;
	public Vector2D worldAnchorB;      // Fixed world point when bodyB is Invalid

	public float referenceAngle;       // Captured relative angle at creation

	public float stiffness;            // Soft-weld stiffness (0 = rigid)
	public float damping;              // Soft-weld damping

	public Vector2D pointImpulse;      // Accumulated point-row impulses (X/Y)
	public float angularImpulse;       // Accumulated angular-row impulse

	public float reactionImpulse;      // Point-impulse magnitude
	public float reactionTorqueImpulse; // Angular-impulse magnitude
}


// ---------------------------------------------------------------------------
// src/Joints/WheelJoint.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Joints;

// Tuned data of one Wheel joint. The perpendicular row locks the wheel to its
// axle while the soft spring row along the axis provides the suspension, and the
// motor row drives the relative angular velocity. localAxisA is stored
// normalized in body A's local space; the suspension measures the relative
// displacement of the anchor points projected onto that axis (rest = 0), exactly
// like Box2D's b2WheelJoint. The accumulators live here for warm starting,
// snapshots and the state hash.
[System.Reflect(.NonStaticFields)]
public struct WheelJoint
{
	public Vector2D localAnchorA;      // Chassis-local anchor
	public Vector2D localAnchorB;      // Wheel-local anchor
	public Vector2D worldAnchorB;      // Fixed world point when bodyB is Invalid
	public Vector2D localAxisA;        // Unit suspension axis in body A local space

	public float frequency;            // Suspension frequency in Hz (0 = rigid)
	public float dampingRatio;         // Suspension damping ratio

	public float motorSpeed;           // Target relative angular velocity (rad/s)
	public float maxMotorTorque;       // Motor torque cap (N m)

	public float perpImpulse;          // Accumulated perpendicular-row impulse
	public float springImpulse;        // Accumulated suspension spring impulse
	public float motorImpulse;         // Accumulated motor impulse

	public float reactionImpulse;      // Combined linear impulse magnitude
	public float reactionTorqueImpulse; // Motor impulse magnitude
}


// ---------------------------------------------------------------------------
// src/PhysicsWorld.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

public enum WorldBoundsMode : uint8
{
	Clamp,
	Unbounded
}

// Thread-safety contract: the thread that owns a world (normally the main thread)
// makes every call on it - mutators, queries and state calls. Step() may instead
// run on another thread or inside a host job, as long as nothing else touches the
// world until it returns and the host synchronizes that hand-off. Separate worlds
// are independent. Results never depend on the worker count or the executor.
public class PhysicsWorld
{
#if !STAMPEDE_NO_THREADS
	private volatile bool running = false;
	private Thread simThread ~ delete _;
#endif
	private Monitor syncMonitor = new .() ~ delete _;

	private ShapeStorage shapes = new .() ~ delete _;
	private BodyStorage storage ~ delete _;

	// Joint framework: deterministic meta/pool storage, the shared constraint-row
	// solver and the per-tick break-event buffer.
	private JointStorage joints ~ delete _;
	private JointSolver jointSolver = new .() ~ delete _;
	private JointEventBuffer jointEvents = new .() ~ delete _;

	// Combined contact + joint coloring input, rebuilt every tick in assembly
	// order (all contacts by pair key, then all active joints by type/index).
	private List<ConstraintItem> coloringItems = new .() ~ delete _;

	private CommandQueue commands = new .() ~ delete _;
	private List<uint8> snapshotBuffer = new .() ~ delete _;
	private BroadphaseSAP broadphase = new .() ~ delete _;
	private BroadphaseTree treeBroadphase = new .() ~ delete _;

	// Selects the pair generator. Both emit identical ascending pairKey lists, so
	// the choice never changes simulation results; SAP stays the default.
	public BroadphaseKind broadphaseKind = .SAP;

	// Tree used for AABB/ray/shape candidate queries; maintained while
	// broadphaseKind == .Tree.
	public BroadphaseTree BroadphaseQueries => treeBroadphase;

	private List<uint64> ActivePairs => broadphaseKind == .Tree ? treeBroadphase.pairs : broadphase.pairs;

	private void UpdateBroadphase()
	{
		if (broadphaseKind == .Tree)
			treeBroadphase.Update(storage, joints);
		else
			broadphase.Update(storage, joints);
	}

	// Persistent worker pool. It is created in the constructor (or recreated by
	// SetWorkerCount()) and every parallel stage of Step() dispatches into it.
	// workerCount == 0 selects the deterministic inline parity mode.
	private JobSystem jobs ~ delete _;

	// One reusable manifold list per narrowphase slice. A slice is a contiguous
	// range of broadphase candidate pairs; slices are merged in slice order, so
	// the manifold order never depends on which worker ran which slice. Slicing
	// also keeps every pair output in its own consecutive, disjoint region.
	private List<List<ContactManifold>> workerManifolds = new .() ~ delete _;
	private List<int> sliceStarts = new .() ~ delete _;

	// Every solid manifold of the current tick, in broadphase pair order. The
	// solver resolves them after narrowphase so all velocity iterations see the
	// same constraint set.
	private List<ContactManifold> stepManifolds = new .() ~ delete _;

	// Deterministic greedy coloring of stepManifolds for the per-color parallel
	// velocity and NGS solvers.
	private ConstraintGraph constraintGraph = new .() ~ delete _;

	// Solver block index range per color. Blocks are stored color-major, so one
	// DispatchRange call covers exactly one color batch.
	private List<int> colorBlockStarts = new .() ~ delete _;

	private ImpulseSolver solver = new .() ~ delete _;

	// Reusable per-tick contact/sensor event buffers, cleared at the start of each
	// Step() and filled during the serial manifold merge.
	private PhysicsEventBuffer eventBuffer = new .() ~ delete _;

	// Warm-start manifolds from the previous tick, keyed by
	// ContactManifold.ComputeCacheKey(pairKey, subKey). The solver only ever does
	// point lookups here; iteration order never affects physics. Snapshot restore
	// rebuilds it from warmStartImpulses.
	public Dictionary<uint64, ContactManifold> manifoldCache = new .() ~ delete _;

	// Flat, deterministic mirror of manifoldCache used by PhysicsSnapshot (and
	// the state hash format's rollback story): one entry per contact point.
	public List<WarmStartImpulse> warmStartImpulses = new .() ~ delete _;

	// Reusable union-find scratch for island sleep. Contact-connected bodies
	// share an island, and an island only sleeps when every member has been at
	// rest for TimeToSleep, so wake-on-touch can never keep re-waking the part of
	// a settled pile that happened to fall asleep a tick earlier.
	private List<int> sleepParents = new .() ~ delete _;
	private List<float> sleepRootTimers = new .() ~ delete _;

	// Islands containing a motor/limit/spring joint are pinned awake even after
	// every member has rested.
	private List<bool> sleepPinnedRoots = new .() ~ delete _;

	// Which dynamic bodies were already awake when the tick's contacts are merged.
	// A body woken by wake-on-touch earlier in the same merge was not integrated
	// this tick and must not be allowed to wake further neighbours (that is what
	// walked a whole settled pile awake, one contact ring at a time).
	private List<bool> awakeAtMerge = new .() ~ delete _;

	private uint64 tickCount = 0;

	// Diagnostic cumulative break count (not serialized, not hashed).
	private int totalJointBreakCount = 0;

	private Stopwatch stopwatch = new .() ~ delete _;
	private double lastStepTime = 0.0;

	// Clamp pulls every dynamic body inside worldBounds (SetWorldBounds selects it).
	// Unbounded (the default) never clamps; a body whose position leaves
	// +/-maxCoordinate on either axis (or goes non-finite) gets BodyFlags.OutOfWorld,
	// zero velocity, and is dropped from the broadphase and integration.
	// Precision: float has 24 mantissa bits, so spacing is ~0.004 m at 50 000 m and
	// ~0.008 m at 100 000 m (vs 1e-6 m near the origin). That is above LinearSlop
	// (0.005 m), so contact stacking gets noisy past ~30 000 m; keep gameplay near
	// the origin (re-center the level) and treat maxCoordinate as a safety net.
	public WorldBoundsMode worldBoundsMode = .Unbounded;
	public float maxCoordinate = 100000.0f;
	public AABB worldBounds = .(.(0.0f, 0.0f), .(16.0f, 12.0f));
	public bool useWorldBounds = true;

	// Per-world simulation settings. PhysicsSettings supplies the defaults for a
	// new world, but gravity and the fixed timestep can be retuned per world so
	// two games (or a 2D/3D pair) never share a global value. Step(float) still
	// accepts an explicit timestep for variable-step callers.
	private Vector2D worldGravity = .(0.0f, PhysicsSettings.GravityConstant);
	private float stepDeltaTime = PhysicsSettings.DeltaTime;

	// World gravity in m/s^2, applied as an acceleration to every dynamic body.
	// Rigidbody.gravityScale / gravityMultiplier scales it per body.
	public Vector2D gravity
	{
		get
		{
			using (syncMonitor.Enter())
				return worldGravity;
		}
		set
		{
			using (syncMonitor.Enter())
				worldGravity = value;
		}
	}

	// Fixed timestep used by Step() (the no-argument overload) and Simulate().
	public float fixedDeltaTime
	{
		get
		{
			using (syncMonitor.Enter())
				return stepDeltaTime;
		}
		set
		{
			using (syncMonitor.Enter())
				stepDeltaTime = value > 0.0f ? value : PhysicsSettings.DeltaTime;
		}
	}

	// Convenience view of fixedDeltaTime as steps per second.
	public float tickRate
	{
		get
		{
			using (syncMonitor.Enter())
				return 1.0f / stepDeltaTime;
		}
		set
		{
			using (syncMonitor.Enter())
				stepDeltaTime = value > 0.0f ? 1.0f / value : PhysicsSettings.DeltaTime;
		}
	}

	// Each worker receives this many narrowphase slices so the pool's chunked
	// range claiming still spreads candidate pairs across threads.
	private const int SlicesPerWorker = 8;

	// Upper bound on reusable slice lists, which keeps the per-slice buffers
	// bounded on machines with very many cores.
	private const int MaxManifoldSlices = 512;

	// Initial capacity of each slice list, so the zero-allocation steady state is
	// reached immediately instead of growing every slice on its first contact.
	private const int SliceListReserve = 8;

	// workerCount is the thread budget besides the caller of Step(): -1 selects the
	// automatic "logical CPUs - 1" pool; 0 selects the deterministic inline mode.
	public this(int32 workerCount = -1)
	{
		storage = new .(shapes);
		joints = new .(storage);
		solver.jointSolver = jointSolver;
		jobs = new .(ResolveWorkerCount(workerCount));
		ResetSlices();
	}

	public int32 WorkerCount => jobs.WorkerCount;

	// Replaces the worker pool, which is only safe between steps. Existing bodies
	// and contacts are untouched; only how the parallel stages are spread changes.
	public void SetWorkerCount(int32 workerCount)
	{
		using (syncMonitor.Enter())
		{
			int32 resolved = ResolveWorkerCount(workerCount);
			if (!jobs.IsExternal && jobs.WorkerCount == resolved)
				return;

			// Deleting the pool joins its workers. The monitor guarantees no Step()
			// is in flight while it happens.
			delete jobs;
			jobs = new .(resolved);
			ResetSlices();
		}
	}

	// Runs the parallel stages on the host's scheduler instead of the built-in pool;
	// null returns to inline mode. The caller keeps ownership and must keep the
	// executor alive while installed. If Step() itself runs inside one of that
	// executor's jobs, the executor must support nested dispatch.
	public void SetJobExecutor(IJobExecutor executor)
	{
		using (syncMonitor.Enter())
		{
			delete jobs;
			jobs = (executor != null) ? new JobSystem(executor) : new JobSystem((int32)0);
			ResetSlices();
		}
	}

	private static int32 ResolveWorkerCount(int32 workerCount)
	{
		if (workerCount < 0)
			return JobSystem.ComputeAutomaticWorkerCount();
		return Math.Clamp(workerCount, 0, JobSystem.MaxWorkers);
	}

	private int ComputeMaxSlices()
	{
		if (jobs.WorkerCount == 0)
			return 1;
		return Math.Clamp(jobs.TotalThreadCount * SlicesPerWorker, 1, MaxManifoldSlices);
	}

	// Grows or shrinks the per-slice narrowphase buffers to the current pool size.
	// Only called outside Step() (construction and SetWorkerCount).
	private void ResetSlices()
	{
		int sliceCount = ComputeMaxSlices();
		while (workerManifolds.Count < sliceCount)
		{
			List<ContactManifold> slice = new .();
			slice.Reserve(SliceListReserve);
			workerManifolds.Add(slice);
		}
		while (workerManifolds.Count > sliceCount)
		{
			delete workerManifolds.Back;
			workerManifolds.PopBack();
		}
		sliceStarts.Reserve(sliceCount + 1);
	}

	public float Alpha
	{
		get
		{
			double stepTime;
			float stepDelta;
			using (syncMonitor.Enter())
			{
				stepTime = lastStepTime;
				stepDelta = stepDeltaTime;
			}

			double elapsed = stopwatch.Elapsed.TotalSeconds - stepTime;
			return Math.Clamp((float)(elapsed / stepDelta), 0.0f, 1.0f);
		}
	}

	// Number of completed Step() calls. Commands are applied before the physics of
	// the step whose number equals their targetTick, so a command queued for
	// TickCount takes effect at the start of the next Step().
	public uint64 TickCount
	{
		get
		{
			using (syncMonitor.Enter())
				return tickCount;
		}
	}

	public void SetWorldBounds(float widthMeters, float heightMeters)
	{
		using (syncMonitor.Enter())
		{
			worldBounds = .(.(0.0f, 0.0f), .(widthMeters, heightMeters));
			useWorldBounds = true;
			worldBoundsMode = .Clamp;
		}
	}

	public bool IsBodyOutOfWorld(BodyId id)
	{
		using (syncMonitor.Enter())
		{
			int index;
			return storage.TryGetIndex(id, out index) && storage.flags[index].HasFlag(.OutOfWorld);
		}
	}

	public BodyId CreateBody(Vector2D startPos, float mass = 1.0f, bool isStatic = false, float gravityScale = 1.0f, bool freezeRotation = false, bool computeMassFromDensity = false)
	{
		using (syncMonitor.Enter())
			return storage.Create(startPos, mass, isStatic, gravityScale, freezeRotation, computeMassFromDensity);
	}

	// A body with no colliders; attach them with AddCollider. Mass stays the
	// explicit value until colliders define a distribution.
	public BodyId CreateEmptyBody(Vector2D startPos, float mass = 1.0f, bool isStatic = false, float gravityScale = 1.0f, bool freezeRotation = false, bool computeMassFromDensity = false)
	{
		return CreateBody(startPos, mass, isStatic, gravityScale, freezeRotation, computeMassFromDensity);
	}

	public ShapeId AddCollider(BodyId id, ColliderDesc desc, Vector2D centre, ColliderSettings settings, float localAngle = 0.0f)
	{
		using (syncMonitor.Enter())
			return storage.AddCollider(id, desc, centre, settings, localAngle);
	}

	// Collider by stable per-body index (0 = first collider ever added). Invalid
	// when the index is vacant or out of range.
	public ShapeId GetColliderShape(BodyId id, int colliderIndex)
	{
		using (syncMonitor.Enter())
			return storage.GetColliderShape(id, colliderIndex);
	}

	// Preferred API: creates a body and returns a Rigidbody handle that exposes
	// engine-style properties while the actual state stays in the SoA storage.
	public Rigidbody AddBody(Vector2D startPos, float mass = 1.0f, bool isStatic = false, float gravityScale = 1.0f, bool freezeRotation = false, bool computeMassFromDensity = false)
	{
		using (syncMonitor.Enter())
			return .(this, storage.Create(startPos, mass, isStatic, gravityScale, freezeRotation, computeMassFromDensity));
	}

	public void DestroyBody(BodyId id)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.DestroyBody(id));
	}

	public void DestroyBody(Rigidbody body)
	{
		if (body.world == this)
			DestroyBody(body.id);
	}

	// Provider-facing identity. Tokens are nonzero, never reused, unique across
	// worlds in this process, and persist through slot reuse and snapshot restore.
	// shortcut: token -> id lookup is a linear slot scan; add a map if it gets hot.
	public uint32 GetBodyToken(BodyId id)
	{
		using (syncMonitor.Enter())
			return storage.IsValid(id) ? storage.tokens[(int)id.index] : 0;
	}

	public bool TryGetBodyId(uint32 token, out BodyId id)
	{
		id = .Invalid;
		if (token == 0)
			return false;
		using (syncMonitor.Enter())
		{
			for (int i = 0; i < storage.tokens.Count; i++)
			{
				if (storage.active[i] && storage.tokens[i] == token)
				{
					id = .((uint32)i, storage.generations[i]);
					return true;
				}
			}
		}
		return false;
	}

	public uint32 GetColliderToken(ShapeId id)
	{
		using (syncMonitor.Enter())
		{
			int index = (int)id.index;
			if (!id.IsValid || index >= shapes.metas.Count || !shapes.metas[index].active || shapes.metas[index].generation != id.generation)
				return 0;
			return shapes.tokens[index];
		}
	}

	public bool TryGetColliderId(uint32 token, out ShapeId id)
	{
		id = .Invalid;
		if (token == 0)
			return false;
		using (syncMonitor.Enter())
		{
			for (int i = 0; i < shapes.tokens.Count; i++)
			{
				if (shapes.metas[i].active && shapes.tokens[i] == token)
				{
					id = .((uint32)i, shapes.metas[i].generation);
					return true;
				}
			}
		}
		return false;
	}

	public uint32 GetJointToken(JointId id)
	{
		using (syncMonitor.Enter())
			return joints.IsValid(id) ? joints.tokens[(int)id.index] : 0;
	}

	public bool TryGetJointId(uint32 token, out JointId id)
	{
		id = .Invalid;
		if (token == 0)
			return false;
		using (syncMonitor.Enter())
		{
			for (int i = 0; i < joints.tokens.Count; i++)
			{
				if (joints.metas[i].active && joints.tokens[i] == token)
				{
					id = .((uint32)i, joints.metas[i].generation);
					return true;
				}
			}
		}
		return false;
	}

	// Queues the destroy (applied next step) and reports whether the handle was live.
	public bool TryDestroyBody(BodyId id)
	{
		using (syncMonitor.Enter())
		{
			if (!storage.IsValid(id))
				return false;
			QueueLocal(PhysicsCommand.DestroyBody(id));
			return true;
		}
	}

	public bool TryDestroyJoint(JointId id)
	{
		using (syncMonitor.Enter())
		{
			if (!joints.IsValid(id))
				return false;
			QueueLocal(PhysicsCommand.DestroyJoint(id));
			return true;
		}
	}

	public bool TryGetBodyStatus(BodyId id, out BodyStatus2D status)
	{
		status = 0;
		using (syncMonitor.Enter())
		{
			if (!storage.IsValid(id))
				return false;
			int i = (int)id.index;
			BodyFlags f = storage.flags[i];
			if (f.HasFlag(.IsSleeping))
				status |= .Sleeping;
			if (f.HasFlag(.Continuous))
				status |= .Continuous;
			if (f.HasFlag(.OutOfWorld))
				status |= .OutOfWorld;
			switch (storage.motions[i])
			{
			case .Dynamic: status |= .Dynamic;
			case .Kinematic: status |= .Kinematic;
			default: status |= .Static;
			}
			return true;
		}
	}

	public bool IsBodyValid(BodyId id)
	{
		using (syncMonitor.Enter())
			return storage.IsValid(id);
	}

	public void SetCircleShape(BodyId id, float radius, float restitution = 0.6f, float friction = 0.4f, Vector2D offset = .Zero, float density = 1.0f)
	{
		using (syncMonitor.Enter())
			storage.SetCircleShape(id, CircleShape(radius, restitution, friction, offset), density);
	}

	public void SetBoxShape(BodyId id, float width, float height, float restitution = 0.5f, float friction = 0.4f, Vector2D offset = .Zero, float density = 1.0f)
	{
		using (syncMonitor.Enter())
			storage.SetBoxShape(id, BoxShape(width, height, restitution, friction, offset), density);
	}

	// Compound API: appends a shape to the body's intrusive shape list and
	// recalculates the body's mass, centroid and inertia.
	public ShapeId AddCircleShape(BodyId id, float radius, float restitution = 0.6f, float friction = 0.4f, Vector2D offset = .Zero, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		using (syncMonitor.Enter())
			return storage.AddCircleShape(id, CircleShape(radius, restitution, friction, offset), filter, density);
	}

	public ShapeId AddBoxShape(BodyId id, float width, float height, float restitution = 0.5f, float friction = 0.4f, Vector2D offset = .Zero, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		using (syncMonitor.Enter())
			return storage.AddBoxShape(id, BoxShape(width, height, restitution, friction, offset), filter, density);
	}

	// Capsules are authored as a half-length along the body-local X axis plus a
	// radius and an offset; the storage shape keeps the two local endpoints.
	public ShapeId AddCapsuleShape(BodyId id, float halfLength, float radius, float restitution = 0.6f, float friction = 0.4f, Vector2D offset = .Zero, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		using (syncMonitor.Enter())
			return storage.AddCapsuleShape(id, CapsuleShape.FromCenterHalfLength(offset, halfLength, radius, restitution, friction), filter, density);
	}

	public ShapeId AddPolygonShape(BodyId id, PolygonShape shape, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		using (syncMonitor.Enter())
			return storage.AddPolygonShape(id, shape, filter, density);
	}

	public ShapeId AddPolygonShape(BodyId id, Span<Vector2D> vertices, float restitution = 0.5f, float friction = 0.4f, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f)
	{
		using (syncMonitor.Enter())
			return storage.AddPolygonShape(id, vertices, restitution, friction, filter, density);
	}

	public ShapeId AddSegmentShape(BodyId id, Vector2D p1, Vector2D p2, float restitution = 0.5f, float friction = 0.4f, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f, bool isTwoSided = false)
	{
		using (syncMonitor.Enter())
			return storage.AddSegmentShape(id, SegmentShape(p1, p2, restitution, friction, !isTwoSided), filter, density);
	}

	public ShapeId AddChainShape(BodyId id, Span<Vector2D> vertices, bool loop = false, float restitution = 0.5f, float friction = 0.4f, CollisionFilter filter = CollisionFilter.Default, float density = 1.0f, bool isTwoSided = false)
	{
		using (syncMonitor.Enter())
			return storage.AddChainShape(id, vertices, loop, restitution, friction, filter, density, isTwoSided);
	}

	public bool RemoveShape(ShapeId shapeId)
	{
		using (syncMonitor.Enter())
		{
			if (!storage.IsShapeValid(shapeId))
				return false;

			QueueLocal(PhysicsCommand.RemoveShape(shapeId));
			return true;
		}
	}

	public bool IsShapeValid(ShapeId shapeId)
	{
		using (syncMonitor.Enter())
			return storage.IsShapeValid(shapeId);
	}

	// Marks a shape as a sensor: it still participates in broadphase/narrowphase
	// and reports SensorEvents, but the solver ignores its manifolds, so sensor
	// zones never deflect anything.
	public bool SetShapeSensor(ShapeId shapeId, bool isSensor)
	{
		using (syncMonitor.Enter())
			return storage.SetShapeSensor(shapeId, isSensor);
	}

	public bool SetShapeFriction(ShapeId shapeId, float value)
	{
		using (syncMonitor.Enter())
			return storage.SetShapeFriction(shapeId, value);
	}

	public bool SetBodyFriction(BodyId id, float value)
	{
		using (syncMonitor.Enter())
			return storage.SetBodyFriction(id, value);
	}

	public bool SetShapeRestitution(ShapeId shapeId, float value)
	{
		using (syncMonitor.Enter())
			return storage.SetShapeRestitution(shapeId, value);
	}

	public bool SetBodyRestitution(BodyId id, float value)
	{
		using (syncMonitor.Enter())
			return storage.SetBodyRestitution(id, value);
	}

	public bool SetShapeCollisionFilter(ShapeId shapeId, CollisionFilter filter)
	{
		using (syncMonitor.Enter())
			return storage.SetShapeCollisionFilter(shapeId, filter);
	}

	public bool SetBodyCollisionFilter(BodyId id, CollisionFilter filter)
	{
		using (syncMonitor.Enter())
			return storage.SetBodyCollisionFilter(id, filter);
	}

	public bool SetShapeFrictionCombine(ShapeId shapeId, CombineRule rule)
	{
		using (syncMonitor.Enter())
			return storage.SetShapeFrictionCombine(shapeId, rule);
	}

	public bool SetBodyFrictionCombine(BodyId id, CombineRule rule)
	{
		using (syncMonitor.Enter())
			return storage.SetBodyFrictionCombine(id, rule);
	}

	public bool SetShapeRestitutionCombine(ShapeId shapeId, CombineRule rule)
	{
		using (syncMonitor.Enter())
			return storage.SetShapeRestitutionCombine(shapeId, rule);
	}

	public bool SetBodyRestitutionCombine(BodyId id, CombineRule rule)
	{
		using (syncMonitor.Enter())
			return storage.SetBodyRestitutionCombine(id, rule);
	}

	public bool SetBodySensor(BodyId id, bool isSensor)
	{
		using (syncMonitor.Enter())
			return storage.SetBodySensor(id, isSensor);
	}

	public bool IsShapeSensor(ShapeId shapeId)
	{
		using (syncMonitor.Enter())
			return storage.IsShapeSensor(shapeId);
	}

	// Per-shape mass density. Queued like the other mass mutations so lockstep
	// peers apply it on the same tick; the owning body's mass, center of mass and
	// inertia are recalculated when the command is applied.
	public bool SetShapeDensity(ShapeId shapeId, float density)
	{
		using (syncMonitor.Enter())
		{
			if (!storage.IsShapeValid(shapeId))
				return false;

			QueueLocal(PhysicsCommand.SetShapeDensity(shapeId, density));
			return true;
		}
	}

	public bool TryGetShapeDensity(ShapeId shapeId, out float density)
	{
		using (syncMonitor.Enter())
			return storage.TryGetShapeDensity(shapeId, out density);
	}

	public float GetShapeDensity(ShapeId shapeId)
	{
		float density;
		if (TryGetShapeDensity(shapeId, out density))
			return density;
		return 1.0f;
	}

	// Per-tick contact/sensor events, valid until the next Step(). The buffers are
	// reused, so callers must copy anything they keep.
	public int GetContactEventCount()
	{
		using (syncMonitor.Enter())
			return eventBuffer.contactEvents.Count;
	}

	public bool TryGetContactEvent(int index, out ContactEvent contactEvent)
	{
		using (syncMonitor.Enter())
		{
			if (index < 0 || index >= eventBuffer.contactEvents.Count)
			{
				contactEvent = .();
				return false;
			}

			contactEvent = eventBuffer.contactEvents[index];
			return true;
		}
	}

	public int GetSensorEventCount()
	{
		using (syncMonitor.Enter())
			return eventBuffer.sensorEvents.Count;
	}

	public bool TryGetSensorEvent(int index, out SensorEvent sensorEvent)
	{
		using (syncMonitor.Enter())
		{
			if (index < 0 || index >= eventBuffer.sensorEvents.Count)
			{
				sensorEvent = .();
				return false;
			}

			sensorEvent = eventBuffer.sensorEvents[index];
			return true;
		}
	}

	// -------------------------------------------------------------------------
	// Joints
	// -------------------------------------------------------------------------

	// Immediate creation (like shape topology) so the caller gets the JointId.
	// Deterministic/networked callers can instead reserve an id and enqueue a
	// CreateJoint command with it.
	public JointId AddDistanceJoint(DistanceJointDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreateDistanceJoint(def);
	}

	// Distance joint between two world-space anchors. A negative length derives
	// the rest length from the anchors.
	public JointId AddDistanceJoint(BodyId bodyA, BodyId bodyB, Vector2D worldAnchorA, Vector2D worldAnchorB, float length = -1.0f, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			DistanceJointDef def = DistanceJointDef.FromWorldAnchors(storage, bodyA, bodyB, worldAnchorA, worldAnchorB);
			if (length >= 0.0f)
				def.restLength = length;
			def.collideConnected = collideConnected;
			return joints.CreateDistanceJoint(def);
		}
	}

	// Body-center to fixed world anchor. The body is free to rotate around the
	// anchor; the length is held.
	public JointId AddDistanceJoint(BodyId bodyA, Vector2D worldAnchor, float length = -1.0f, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			DistanceJointDef def = DistanceJointDef.Default();
			def.bodyA = bodyA;
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = worldAnchor;
			def.collideConnected = collideConnected;
			int indexA;
			if (length >= 0.0f)
				def.restLength = length;
			else if (storage.TryGetIndex(bodyA, out indexA))
				def.restLength = (worldAnchor - storage.positions[indexA]).Length;
			else
				def.restLength = 0.0f;
			return joints.CreateDistanceJoint(def);
		}
	}

	// Soft spring from the body center to a fixed world anchor.
	public JointId AddSpringJoint(BodyId bodyA, Vector2D worldAnchor, float restLength, float frequency, float dampingRatio, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			DistanceJointDef def = DistanceJointDef.Default();
			def.bodyA = bodyA;
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = worldAnchor;
			def.restLength = restLength;
			def.useSpring = true;
			def.frequency = frequency;
			def.dampingRatio = dampingRatio;
			def.collideConnected = collideConnected;
			return joints.CreateDistanceJoint(def);
		}
	}

	// Soft spring between two world-space anchors.
	public JointId AddSpringJoint(BodyId bodyA, BodyId bodyB, Vector2D worldAnchorA, Vector2D worldAnchorB, float restLength, float frequency, float dampingRatio, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			DistanceJointDef def = DistanceJointDef.FromWorldAnchors(storage, bodyA, bodyB, worldAnchorA, worldAnchorB);
			def.restLength = restLength;
			def.useSpring = true;
			def.frequency = frequency;
			def.dampingRatio = dampingRatio;
			def.collideConnected = collideConnected;
			return joints.CreateDistanceJoint(def);
		}
	}

	// Revolute (hinge/pin) joint from a fully authored definition.
	public JointId AddRevoluteJoint(RevoluteJointDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreateRevoluteJoint(def);
	}

	// Revolute joint whose two body-local anchors share one world anchor.
	public JointId AddRevoluteJoint(BodyId bodyA, BodyId bodyB, Vector2D worldAnchor, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			RevoluteJointDef def = RevoluteJointDef.FromWorldAnchor(storage, bodyA, bodyB, worldAnchor);
			def.collideConnected = collideConnected;
			return joints.CreateRevoluteJoint(def);
		}
	}

	// Revolute hinge pinned to a fixed world point.
	public JointId AddRevoluteJoint(BodyId bodyA, Vector2D worldAnchor, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			RevoluteJointDef def = RevoluteJointDef.FromWorldAnchor(storage, bodyA, BodyId.Invalid, worldAnchor);
			def.collideConnected = collideConnected;
			return joints.CreateRevoluteJoint(def);
		}
	}

	// Prismatic (slider) joint from a fully authored definition.
	public JointId AddPrismaticJoint(PrismaticJointDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreatePrismaticJoint(def);
	}

	// Slider whose two body-local anchors share one world anchor and whose axis
	// is given in world space; the axis is converted into body A's local frame.
	public JointId AddPrismaticJoint(BodyId bodyA, BodyId bodyB, Vector2D worldAnchor, Vector2D worldAxis, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			PrismaticJointDef def = PrismaticJointDef.FromWorldAnchor(storage, bodyA, bodyB, worldAnchor, worldAxis);
			def.collideConnected = collideConnected;
			return joints.CreatePrismaticJoint(def);
		}
	}

	// Slider pinned to a fixed world anchor.
	public JointId AddPrismaticJoint(BodyId bodyA, Vector2D worldAnchor, Vector2D worldAxis)
	{
		using (syncMonitor.Enter())
		{
			PrismaticJointDef def = PrismaticJointDef.FromWorldAnchor(storage, bodyA, BodyId.Invalid, worldAnchor, worldAxis);
			return joints.CreatePrismaticJoint(def);
		}
	}

	// Wheel joint from a fully authored definition.
	public JointId AddWheelJoint(WheelJointDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreateWheelJoint(def);
	}

	// Wheel joint whose anchors share one world anchor and whose suspension axis
	// is given in world space.
	public JointId AddWheelJoint(BodyId bodyA, BodyId bodyB, Vector2D worldAnchor, Vector2D worldAxis, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			WheelJointDef def = WheelJointDef.FromWorldAnchor(storage, bodyA, bodyB, worldAnchor, worldAxis);
			def.collideConnected = collideConnected;
			return joints.CreateWheelJoint(def);
		}
	}

	// Wheel joint between body A and a fixed world anchor.
	public JointId AddWheelJoint(BodyId bodyA, Vector2D worldAnchor, Vector2D worldAxis)
	{
		using (syncMonitor.Enter())
		{
			WheelJointDef def = WheelJointDef.FromWorldAnchor(storage, bodyA, BodyId.Invalid, worldAnchor, worldAxis);
			return joints.CreateWheelJoint(def);
		}
	}

	// Weld (fixed) joint from a fully authored definition.
	public JointId AddWeldJoint(WeldJointDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreateWeldJoint(def);
	}

	// Weld whose two body-local anchors share one world anchor.
	public JointId AddWeldJoint(BodyId bodyA, BodyId bodyB, Vector2D worldAnchor, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			WeldJointDef def = WeldJointDef.FromWorldAnchor(storage, bodyA, bodyB, worldAnchor);
			def.collideConnected = collideConnected;
			return joints.CreateWeldJoint(def);
		}
	}

	// Weld pinning the body rigidly to a fixed world point.
	public JointId AddWeldJoint(BodyId bodyA, Vector2D worldAnchor)
	{
		using (syncMonitor.Enter())
		{
			WeldJointDef def = WeldJointDef.FromWorldAnchor(storage, bodyA, BodyId.Invalid, worldAnchor);
			return joints.CreateWeldJoint(def);
		}
	}

	// Friction (relative velocity damper) joint from a fully authored definition.
	public JointId AddFrictionJoint(FrictionJointDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreateFrictionJoint(def);
	}

	// Friction joint whose body-local anchors share one world anchor. maxForce and
	// maxTorque are the per-axis impulse caps in Newtons and Newton-metres.
	public JointId AddFrictionJoint(BodyId bodyA, BodyId bodyB, Vector2D worldAnchor, float maxForce, float maxTorque, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			FrictionJointDef def = FrictionJointDef.FromWorldAnchor(storage, bodyA, bodyB, worldAnchor);
			def.maxForce = maxForce;
			def.maxTorque = maxTorque;
			def.collideConnected = collideConnected;
			return joints.CreateFrictionJoint(def);
		}
	}

	// Friction joint between body A and a fixed world point.
	public JointId AddFrictionJoint(BodyId bodyA, Vector2D worldAnchor, float maxForce, float maxTorque)
	{
		using (syncMonitor.Enter())
		{
			FrictionJointDef def = FrictionJointDef.FromWorldAnchor(storage, bodyA, BodyId.Invalid, worldAnchor);
			def.maxForce = maxForce;
			def.maxTorque = maxTorque;
			return joints.CreateFrictionJoint(def);
		}
	}

	// Box2D-style Motor joint from a fully authored definition.
	public JointId AddMotorJoint(MotorJointDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreateMotorJoint(def);
	}

	// Motor joint driving body B toward body A's origin plus linearOffset (body A
	// local frame) and the relative angle toward angularOffset.
	public JointId AddMotorJoint(BodyId bodyA, BodyId bodyB, Vector2D linearOffset, float angularOffset, float maxForce = 1.0f, float maxTorque = 1.0f, float correctionFactor = 0.3f)
	{
		using (syncMonitor.Enter())
		{
			MotorJointDef def = MotorJointDef.Default();
			def.bodyA = bodyA;
			def.bodyB = bodyB;
			def.linearOffset = linearOffset;
			def.angularOffset = angularOffset;
			def.maxForce = maxForce;
			def.maxTorque = maxTorque;
			def.correctionFactor = correctionFactor;
			return joints.CreateMotorJoint(def);
		}
	}

	// Mouse (drag) joint from a fully authored definition.
	public JointId AddMouseJoint(MouseJointDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreateMouseJoint(def);
	}

	// Pulley joint from a fully authored definition.
	public JointId AddPulleyJoint(PulleyJointDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreatePulleyJoint(def);
	}

	// Pulley joint between two world-space body anchors, each pulled toward its
	// own fixed ground anchor. ratio > 1 gives body B the mechanical advantage.
	public JointId AddPulleyJoint(BodyId bodyA, BodyId bodyB, Vector2D groundAnchorA, Vector2D groundAnchorB,
		Vector2D worldAnchorA, Vector2D worldAnchorB, float ratio = 1.0f, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			PulleyJointDef def = PulleyJointDef.FromWorldAnchors(storage, bodyA, bodyB,
				groundAnchorA, groundAnchorB, worldAnchorA, worldAnchorB, ratio);
			def.collideConnected = collideConnected;
			return joints.CreatePulleyJoint(def);
		}
	}

	// Gear joint from a fully authored definition. The referenced joints must
	// already exist and be Revolute or Prismatic joints.
	public JointId AddGearJoint(GearJointDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreateGearJoint(def);
	}

	// Gear joint coupling two existing revolute/prismatic joints by ratio.
	public JointId AddGearJoint(JointId jointA, JointId jointB, float ratio = 1.0f, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			GearJointDef def = GearJointDef.Default();
			def.jointA = jointA;
			def.jointB = jointB;
			def.ratio = ratio;
			def.collideConnected = collideConnected;
			return joints.CreateGearJoint(def);
		}
	}

	// Groove joint from a fully authored definition.
	public JointId AddGrooveJoint(GrooveJointDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreateGrooveJoint(def);
	}

	// Groove joint whose segment and body anchor are given in world space. Body B's
	// anchor is free to slide along the segment but cannot leave it.
	public JointId AddGrooveJoint(BodyId bodyA, BodyId bodyB, Vector2D worldGrooveA, Vector2D worldGrooveB,
		Vector2D worldAnchorB, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			GrooveJointDef def = GrooveJointDef.FromWorldAnchors(storage, bodyA, bodyB, worldGrooveA, worldGrooveB, worldAnchorB);
			def.collideConnected = collideConnected;
			return joints.CreateGrooveJoint(def);
		}
	}

	// Ratchet joint from a fully authored definition.
	public JointId AddRatchetJoint(RatchetJointDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreateRatchetJoint(def);
	}

	// One-way angular ratchet between two bodies. The reference angle is captured
	// at creation, so the current relative angle starts at the origin of the tooth
	// pattern offset by phase.
	public JointId AddRatchetJoint(BodyId bodyA, BodyId bodyB, float pitch, float phase = 0.0f, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			RatchetJointDef def = RatchetJointDef.Default();
			def.bodyA = bodyA;
			def.bodyB = bodyB;
			def.pitch = pitch;
			def.phase = phase;
			def.collideConnected = collideConnected;
			return joints.CreateRatchetJoint(def);
		}
	}

	// One-way ratchet between body A and the fixed world orientation.
	public JointId AddRatchetJoint(BodyId bodyA, float pitch, float phase = 0.0f)
	{
		using (syncMonitor.Enter())
		{
			RatchetJointDef def = RatchetJointDef.Default();
			def.bodyA = bodyA;
			def.pitch = pitch;
			def.phase = phase;
			return joints.CreateRatchetJoint(def);
		}
	}

	// Generic configurable joint from a fully authored definition.
	public JointId AddGenericJoint(GenericJointDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreateGenericJoint(def);
	}

	// Generic joint whose local anchors are derived from a shared world anchor and
	// whose three degrees of freedom are configured by the caller.
	public JointId AddGenericJoint(BodyId bodyA, BodyId bodyB, Vector2D worldAnchor,
		GenericAxis linearX, GenericAxis linearY, GenericAxis angular, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			GenericJointDef def = GenericJointDef.FromWorldAnchor(storage, bodyA, bodyB, worldAnchor);
			def.linearX = linearX;
			def.linearY = linearY;
			def.angular = angular;
			def.collideConnected = collideConnected;
			return joints.CreateGenericJoint(def);
		}
	}

	// Drag joint pulling the body center towards a world target.
	public JointId AddMouseJoint(BodyId body, Vector2D target, float maxForce = 1000.0f, float frequency = 5.0f, float dampingRatio = 0.7f)
	{
		using (syncMonitor.Enter())
		{
			MouseJointDef def = MouseJointDef.Default();
			def.body = body;
			def.target = target;
			def.maxForce = maxForce;
			def.frequency = frequency;
			def.dampingRatio = dampingRatio;
			return joints.CreateMouseJoint(def);
		}
	}

	// DampedRotarySpring from a fully authored definition.
	public JointId AddDampedRotarySpring(DampedRotarySpringDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreateAuxJoint(AuxJointDef.FromDampedRotarySpring(def));
	}

	// Angular spring between two bodies, measured from their current relative
	// angle. restAngle is the target relative displacement.
	public JointId AddDampedRotarySpring(BodyId bodyA, BodyId bodyB, float restAngle, float frequency, float dampingRatio, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			DampedRotarySpringDef def = DampedRotarySpringDef.Default();
			def.bodyA = bodyA;
			def.bodyB = bodyB;
			def.restAngle = restAngle;
			def.frequency = frequency;
			def.dampingRatio = dampingRatio;
			def.collideConnected = collideConnected;
			return joints.CreateAuxJoint(AuxJointDef.FromDampedRotarySpring(def));
		}
	}

	// Angular spring between body A and the fixed world orientation.
	public JointId AddDampedRotarySpring(BodyId bodyA, float restAngle, float frequency, float dampingRatio)
	{
		using (syncMonitor.Enter())
		{
			DampedRotarySpringDef def = DampedRotarySpringDef.Default();
			def.bodyA = bodyA;
			def.bodyB = BodyId.Invalid;
			def.restAngle = restAngle;
			def.frequency = frequency;
			def.dampingRatio = dampingRatio;
			return joints.CreateAuxJoint(AuxJointDef.FromDampedRotarySpring(def));
		}
	}

	// RotaryLimit from a fully authored definition.
	public JointId AddRotaryLimit(RotaryLimitDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreateAuxJoint(AuxJointDef.FromRotaryLimit(def));
	}

	// Angle-range limit between two bodies (no positional anchoring).
	public JointId AddRotaryLimit(BodyId bodyA, BodyId bodyB, float lowerAngle, float upperAngle, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			RotaryLimitDef def = RotaryLimitDef.Default();
			def.bodyA = bodyA;
			def.bodyB = bodyB;
			def.lowerAngle = lowerAngle;
			def.upperAngle = upperAngle;
			def.collideConnected = collideConnected;
			return joints.CreateAuxJoint(AuxJointDef.FromRotaryLimit(def));
		}
	}

	// Angle-range limit between body A and the fixed world orientation.
	public JointId AddRotaryLimit(BodyId bodyA, float lowerAngle, float upperAngle)
	{
		using (syncMonitor.Enter())
		{
			RotaryLimitDef def = RotaryLimitDef.Default();
			def.bodyA = bodyA;
			def.bodyB = BodyId.Invalid;
			def.lowerAngle = lowerAngle;
			def.upperAngle = upperAngle;
			return joints.CreateAuxJoint(AuxJointDef.FromRotaryLimit(def));
		}
	}

	// SimpleMotor from a fully authored definition.
	public JointId AddSimpleMotor(SimpleMotorDef def)
	{
		using (syncMonitor.Enter())
			return joints.CreateAuxJoint(AuxJointDef.FromSimpleMotor(def));
	}

	// Constant relative angular velocity between two bodies.
	public JointId AddSimpleMotor(BodyId bodyA, BodyId bodyB, float motorSpeed, float maxMotorTorque, bool collideConnected = false)
	{
		using (syncMonitor.Enter())
		{
			SimpleMotorDef def = SimpleMotorDef.Default();
			def.bodyA = bodyA;
			def.bodyB = bodyB;
			def.motorSpeed = motorSpeed;
			def.maxMotorTorque = maxMotorTorque;
			def.collideConnected = collideConnected;
			return joints.CreateAuxJoint(AuxJointDef.FromSimpleMotor(def));
		}
	}

	// Constant angular velocity of body A relative to the fixed world.
	public JointId AddSimpleMotor(BodyId bodyA, float motorSpeed, float maxMotorTorque)
	{
		using (syncMonitor.Enter())
		{
			SimpleMotorDef def = SimpleMotorDef.Default();
			def.bodyA = bodyA;
			def.bodyB = BodyId.Invalid;
			def.motorSpeed = motorSpeed;
			def.maxMotorTorque = maxMotorTorque;
			return joints.CreateAuxJoint(AuxJointDef.FromSimpleMotor(def));
		}
	}

	// Queued mouse-target update; wakes the dragged body.
	public void SetJointTarget(JointId id, Vector2D target)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetJointTarget(id, target));
	}

	// Pre-assigns a joint slot for a queued CreateJoint command. The handle is
	// deterministic and remains invalid until the command is applied.
	public JointId ReserveJointSlot()
	{
		using (syncMonitor.Enter())
			return joints.ReserveSlot();
	}

	public void DestroyJoint(JointId id)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.DestroyJoint(id));
	}

	public void SetJointEnabled(JointId id, bool enabled)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetJointEnabled(id, enabled));
	}

	public void SetJointBreakThresholds(JointId id, float force, float torque)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetJointBreakThresholds(id, force, torque));
	}

	public void SetJointMotor(JointId id, bool enabled, float speed, float maxMagnitude)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetJointMotor(id, enabled, speed, maxMagnitude));
	}

	public void SetJointLimits(JointId id, bool enabled, float lower, float upper)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetJointLimits(id, enabled, lower, upper));
	}

	// Queued wheel-suspension tune; frequency 0 makes the suspension rigid.
	public void SetJointSuspension(JointId id, float frequency, float dampingRatio)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetJointSuspension(id, frequency, dampingRatio));
	}

	// Queued soft-weld tune; stiffness 0 restores a rigid weld.
	public void SetJointWeldSoftness(JointId id, float stiffness, float damping)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetJointWeldSoftness(id, stiffness, damping));
	}

	// Queued friction impulse caps.
	public void SetJointFrictionLimits(JointId id, float maxForce, float maxTorque)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetJointFrictionLimits(id, maxForce, maxTorque));
	}

	// Queued motor pose target (linearOffset in body A's local frame).
	public void SetMotorJointTarget(JointId id, Vector2D linearOffset, float angularOffset, float correctionFactor = 0.3f)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetJointMotorTarget(id, linearOffset, angularOffset, correctionFactor));
	}

	// Queued motor force/torque caps.
	public void SetMotorJointLimits(JointId id, float maxForce, float maxTorque)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetJointMotorLimits(id, maxForce, maxTorque));
	}

	public void WakeJoint(JointId id)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.WakeJoint(id));
	}

	public bool IsJointValid(JointId id)
	{
		using (syncMonitor.Enter())
			return joints.IsValid(id);
	}

	public int GetJointCount()
	{
		using (syncMonitor.Enter())
			return joints.GetActiveJointCount();
	}

	public int GetJointSlotCount()
	{
		using (syncMonitor.Enter())
			return joints.SlotCount;
	}

	public JointId GetJointIdAtSlot(int slot)
	{
		using (syncMonitor.Enter())
		{
			if (slot < 0 || slot >= joints.metas.Count || !joints.metas[slot].active)
				return JointId.Invalid;
			return .((uint32)slot, joints.metas[slot].generation);
		}
	}

	public bool TryGetJointBodies(JointId id, out BodyId bodyA, out BodyId bodyB)
	{
		using (syncMonitor.Enter())
		{
			int index;
			if (!joints.TryGetMeta(id, out index))
			{
				bodyA = BodyId.Invalid;
				bodyB = BodyId.Invalid;
				return false;
			}

			bodyA = joints.metas[index].bodyA;
			bodyB = joints.metas[index].bodyB;
			return true;
		}
	}

	// Copy of a joint's runtime metadata (type, flags, bodies, break thresholds,
	// last reaction). Used by debug rendering and diagnostics.
	public bool TryGetJointMeta(JointId id, out JointMeta meta)
	{
		using (syncMonitor.Enter())
		{
			int index;
			if (!joints.TryGetMeta(id, out index))
			{
				meta = .();
				return false;
			}

			meta = joints.metas[index];
			return true;
		}
	}

	public bool TryGetJointReaction(JointId id, out float force, out float torque)
	{
		using (syncMonitor.Enter())
		{
			int index;
			if (!joints.TryGetMeta(id, out index))
			{
				force = 0.0f;
				torque = 0.0f;
				return false;
			}

			force = joints.metas[index].reactionForce;
			torque = joints.metas[index].reactionTorque;
			return true;
		}
	}

	public bool TryGetRevoluteJoint(JointId id, out RevoluteJoint joint)
	{
		using (syncMonitor.Enter())
			return joints.TryGetRevoluteJoint(id, out joint);
	}

	public bool TryGetPrismaticJoint(JointId id, out PrismaticJoint joint)
	{
		using (syncMonitor.Enter())
			return joints.TryGetPrismaticJoint(id, out joint);
	}

	public bool TryGetWheelJoint(JointId id, out WheelJoint joint)
	{
		using (syncMonitor.Enter())
			return joints.TryGetWheelJoint(id, out joint);
	}

	public bool TryGetWeldJoint(JointId id, out WeldJoint joint)
	{
		using (syncMonitor.Enter())
			return joints.TryGetWeldJoint(id, out joint);
	}

	public bool TryGetFrictionJoint(JointId id, out FrictionJoint joint)
	{
		using (syncMonitor.Enter())
			return joints.TryGetFrictionJoint(id, out joint);
	}

	public bool TryGetMotorJoint(JointId id, out MotorJoint joint)
	{
		using (syncMonitor.Enter())
			return joints.TryGetMotorJoint(id, out joint);
	}

	public bool TryGetMouseJoint(JointId id, out MouseJoint joint)
	{
		using (syncMonitor.Enter())
			return joints.TryGetMouseJoint(id, out joint);
	}

	public bool TryGetAuxJoint(JointId id, out AuxJoint joint)
	{
		using (syncMonitor.Enter())
			return joints.TryGetAuxJoint(id, out joint);
	}

	public bool TryGetPulleyJoint(JointId id, out PulleyJoint joint)
	{
		using (syncMonitor.Enter())
			return joints.TryGetPulleyJoint(id, out joint);
	}

	public bool TryGetGearJoint(JointId id, out GearJoint joint)
	{
		using (syncMonitor.Enter())
			return joints.TryGetGearJoint(id, out joint);
	}

	public bool TryGetGrooveJoint(JointId id, out GrooveJoint joint)
	{
		using (syncMonitor.Enter())
			return joints.TryGetGrooveJoint(id, out joint);
	}

	public bool TryGetRatchetJoint(JointId id, out RatchetJoint joint)
	{
		using (syncMonitor.Enter())
			return joints.TryGetRatchetJoint(id, out joint);
	}

	public bool TryGetGenericJoint(JointId id, out GenericJoint joint)
	{
		using (syncMonitor.Enter())
			return joints.TryGetGenericJoint(id, out joint);
	}

	// Relative joint angle of a revolute joint. World-anchored hinges report the
	// body rotation relative to the captured reference angle.
	public bool GetJointAngle(JointId id, out float angle)
	{
		angle = 0.0f;
		using (syncMonitor.Enter())
		{
			int index;
			if (!joints.TryGetMeta(id, out index))
				return false;
			JointMeta meta = joints.metas[index];

			float referenceAngle;
			if (meta.type == .Revolute && meta.poolIndex >= 0 && meta.poolIndex < joints.revoluteJoints.Count)
				referenceAngle = joints.revoluteJoints[meta.poolIndex].referenceAngle;
			else if (meta.type == .Weld && meta.poolIndex >= 0 && meta.poolIndex < joints.weldJoints.Count)
				referenceAngle = joints.weldJoints[meta.poolIndex].referenceAngle;
			else if ((meta.type == .DampedRotarySpring || meta.type == .RotaryLimit || meta.type == .SimpleMotor)
				&& meta.poolIndex >= 0 && meta.poolIndex < joints.auxJoints.Count)
				referenceAngle = joints.auxJoints[meta.poolIndex].referenceAngle;
			else
				return false;

			int indexA;
			if (!storage.TryGetIndex(meta.bodyA, out indexA))
				return false;

			int indexB;
			if (meta.bodyB.IsValid && storage.TryGetIndex(meta.bodyB, out indexB))
				angle = storage.rotations[indexB] - storage.rotations[indexA] - referenceAngle;
			else
				angle = storage.rotations[indexA] - referenceAngle;
			return true;
		}
	}

	// Joint translation along the slider/suspension axis (metres). A prismatic
	// joint reports its slider position; a wheel joint reports its suspension
	// compression (rest = 0).
	public bool GetJointTranslation(JointId id, out float translation)
	{
		translation = 0.0f;
		using (syncMonitor.Enter())
		{
			int index;
			if (!joints.TryGetMeta(id, out index))
				return false;

			int indexA;
			int indexB;
			Vector2D worldA;
			Vector2D worldB;
			Vector2D axis;
			if (!TryGetJointSliderFrame(joints.metas[index], out indexA, out indexB, out worldA, out worldB, out axis))
				return false;

			translation = Vector2D.Dot(axis, worldB - worldA);
			return true;
		}
	}

	// Relative speed of a joint. Angular joints (Revolute and the angular-only
	// auxiliary types) report radians/second; Prismatic and Wheel joints report
	// the linear speed along their axis (metres/second).
	public bool GetJointSpeed(JointId id, out float speed)
	{
		speed = 0.0f;
		using (syncMonitor.Enter())
		{
			int index;
			if (!joints.TryGetMeta(id, out index))
				return false;
			JointMeta meta = joints.metas[index];

			if (meta.type == .Prismatic || meta.type == .Wheel)
			{
				int indexA;
				int indexB;
				Vector2D worldA;
				Vector2D worldB;
				Vector2D axis;
				if (!TryGetJointSliderFrame(meta, out indexA, out indexB, out worldA, out worldB, out axis))
					return false;

				Vector2D positionA = storage.positions[indexA];
				Vector2D rA = worldA - positionA;
				Vector2D d = worldB - worldA;
				float a1 = Vector2D.Cross(d + rA, axis);
				float a2 = 0.0f;
				float relative = -Vector2D.Dot(axis, storage.velocities[indexA]) - a1 * storage.angularVelocities[indexA];
				if (indexB >= 0)
				{
					Vector2D rB = worldB - storage.positions[indexB];
					a2 = Vector2D.Cross(rB, axis);
					relative += Vector2D.Dot(axis, storage.velocities[indexB]) + a2 * storage.angularVelocities[indexB];
				}
				speed = relative;
				return true;
			}

			if (meta.type != .Revolute
				&& meta.type != .DampedRotarySpring
				&& meta.type != .RotaryLimit
				&& meta.type != .SimpleMotor
				&& meta.type != .Weld
				&& meta.type != .Friction
				&& meta.type != .Motor)
				return false;

			int bodyIndexA;
			if (!storage.TryGetIndex(meta.bodyA, out bodyIndexA))
				return false;

			int bodyIndexB;
			if (meta.bodyB.IsValid && storage.TryGetIndex(meta.bodyB, out bodyIndexB))
				speed = storage.angularVelocities[bodyIndexB] - storage.angularVelocities[bodyIndexA];
			else
				speed = storage.angularVelocities[bodyIndexA];
			return true;
		}
	}

	// World-space anchors and body-A-local axis of a Prismatic or Wheel joint.
	// Used by GetJointTranslation/GetJointSpeed and the debug drawing helpers.
	private bool TryGetJointSliderFrame(JointMeta meta, out int indexA, out int indexB, out Vector2D worldA, out Vector2D worldB, out Vector2D axis)
	{
		indexA = -1;
		indexB = -1;
		worldA = .Zero;
		worldB = .Zero;
		axis = .Zero;

		Vector2D localAnchorA;
		Vector2D localAnchorB;
		Vector2D worldAnchorB;
		Vector2D localAxisA;
		if (meta.type == .Prismatic && meta.poolIndex >= 0 && meta.poolIndex < joints.prismaticJoints.Count)
		{
			PrismaticJoint joint = joints.prismaticJoints[meta.poolIndex];
			localAnchorA = joint.localAnchorA;
			localAnchorB = joint.localAnchorB;
			worldAnchorB = joint.worldAnchorB;
			localAxisA = joint.localAxisA;
		}
		else if (meta.type == .Wheel && meta.poolIndex >= 0 && meta.poolIndex < joints.wheelJoints.Count)
		{
			WheelJoint joint = joints.wheelJoints[meta.poolIndex];
			localAnchorA = joint.localAnchorA;
			localAnchorB = joint.localAnchorB;
			worldAnchorB = joint.worldAnchorB;
			localAxisA = joint.localAxisA;
		}
		else
			return false;

		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return false;

		float rotationA = storage.rotations[indexA];
		worldA = storage.positions[indexA] + localAnchorA.Rotate(rotationA);
		if (meta.bodyB.IsValid && storage.TryGetIndex(meta.bodyB, out indexB))
			worldB = storage.positions[indexB] + localAnchorB.Rotate(storage.rotations[indexB]);
		else
			worldB = worldAnchorB;

		axis = localAxisA.Rotate(rotationA);
		return true;
	}

	// Current world-space anchors of a joint (for debug drawing/tests).
	public bool TryGetJointWorldAnchors(JointId id, out Vector2D anchorA, out Vector2D anchorB)
	{
		anchorA = .Zero;
		anchorB = .Zero;

		using (syncMonitor.Enter())
		{
			int index;
			if (!joints.TryGetMeta(id, out index))
				return false;

			JointMeta meta = joints.metas[index];
			if (meta.poolIndex < 0)
				return false;

			Vector2D localAnchorA;
			Vector2D localAnchorB;
			Vector2D worldAnchorB;
			if (meta.type == .Distance && meta.poolIndex < joints.distanceJoints.Count)
			{
				DistanceJoint joint = joints.distanceJoints[meta.poolIndex];
				localAnchorA = joint.localAnchorA;
				localAnchorB = joint.localAnchorB;
				worldAnchorB = joint.worldAnchorB;
			}
			else if (meta.type == .Revolute && meta.poolIndex < joints.revoluteJoints.Count)
			{
				RevoluteJoint joint = joints.revoluteJoints[meta.poolIndex];
				localAnchorA = joint.localAnchorA;
				localAnchorB = joint.localAnchorB;
				worldAnchorB = joint.worldAnchorB;
			}
			else if (meta.type == .Prismatic && meta.poolIndex < joints.prismaticJoints.Count)
			{
				PrismaticJoint joint = joints.prismaticJoints[meta.poolIndex];
				localAnchorA = joint.localAnchorA;
				localAnchorB = joint.localAnchorB;
				worldAnchorB = joint.worldAnchorB;
			}
			else if (meta.type == .Wheel && meta.poolIndex < joints.wheelJoints.Count)
			{
				WheelJoint joint = joints.wheelJoints[meta.poolIndex];
				localAnchorA = joint.localAnchorA;
				localAnchorB = joint.localAnchorB;
				worldAnchorB = joint.worldAnchorB;
			}
			else if (meta.type == .Weld && meta.poolIndex < joints.weldJoints.Count)
			{
				WeldJoint joint = joints.weldJoints[meta.poolIndex];
				localAnchorA = joint.localAnchorA;
				localAnchorB = joint.localAnchorB;
				worldAnchorB = joint.worldAnchorB;
			}
			else if (meta.type == .Friction && meta.poolIndex < joints.frictionJoints.Count)
			{
				FrictionJoint joint = joints.frictionJoints[meta.poolIndex];
				localAnchorA = joint.localAnchorA;
				localAnchorB = joint.localAnchorB;
				worldAnchorB = joint.worldAnchorB;
			}
			else if (meta.type == .Motor && meta.poolIndex < joints.motorJoints.Count)
			{
				// The Motor joint constrains the two body origins, so its debug
				// anchors are the origin points themselves.
				localAnchorA = .Zero;
				localAnchorB = .Zero;
				worldAnchorB = .Zero;
			}
			else if (meta.type == .Mouse && meta.poolIndex < joints.mouseJoints.Count)
			{
				MouseJoint joint = joints.mouseJoints[meta.poolIndex];
				localAnchorA = joint.localAnchorA;
				localAnchorB = .Zero;
				worldAnchorB = joint.target;
			}
			else if (meta.type == .Pulley && meta.poolIndex < joints.pulleyJoints.Count)
			{
				// The pulley's two body anchors; the fixed ground anchors are
				// available through TryGetPulleyJoint().
				PulleyJoint joint = joints.pulleyJoints[meta.poolIndex];
				localAnchorA = joint.localAnchorA;
				localAnchorB = joint.localAnchorB;
				worldAnchorB = .Zero;
			}
			else if (meta.type == .Groove && meta.poolIndex < joints.grooveJoints.Count)
			{
				// The groove start is body A's anchor; the end is available through
				// TryGetGrooveJoint().
				GrooveJoint joint = joints.grooveJoints[meta.poolIndex];
				localAnchorA = joint.localAnchorA;
				localAnchorB = joint.localAnchorB;
				worldAnchorB = joint.worldAnchorB;
			}
			else if (meta.type == .Generic && meta.poolIndex < joints.genericJoints.Count)
			{
				GenericJoint joint = joints.genericJoints[meta.poolIndex];
				localAnchorA = joint.localAnchorA;
				localAnchorB = joint.localAnchorB;
				worldAnchorB = joint.worldAnchorB;
			}
			else
				return false;

			int bodyIndexA;
			int bodyIndexB = -1;
			if (!storage.TryGetIndex(meta.bodyA, out bodyIndexA))
				return false;

			anchorA = storage.positions[bodyIndexA] + localAnchorA.Rotate(storage.rotations[bodyIndexA]);
			if (meta.bodyB.IsValid && storage.TryGetIndex(meta.bodyB, out bodyIndexB))
				anchorB = storage.positions[bodyIndexB] + localAnchorB.Rotate(storage.rotations[bodyIndexB]);
			else
				anchorB = worldAnchorB;
			return true;
		}
	}

	public bool TryGetJointLength(JointId id, out float length)
	{
		Vector2D anchorA;
		Vector2D anchorB;
		if (!TryGetJointWorldAnchors(id, out anchorA, out anchorB))
		{
			length = 0.0f;
			return false;
		}

		length = (anchorB - anchorA).Length;
		return true;
	}

	public int GetJointBreakEventCount()
	{
		using (syncMonitor.Enter())
			return jointEvents.breakEvents.Count;
	}

	// Cumulative number of joints broken since the world was created. Diagnostic
	// only (never part of the state hash); drives the HUD and the break flash.
	public int GetTotalJointBreakCount()
	{
		using (syncMonitor.Enter())
			return totalJointBreakCount;
	}

	public bool TryGetJointBreakEvent(int index, out JointBreakEvent breakEvent)
	{
		using (syncMonitor.Enter())
		{
			if (index < 0 || index >= jointEvents.breakEvents.Count)
			{
				breakEvent = .();
				return false;
			}

			breakEvent = jointEvents.breakEvents[index];
			return true;
		}
	}

	// Diagnostics for the zero-allocation check: the summed capacity of every
	// reusable per-tick buffer. Once a scene reaches steady state this value must
	// not change across Step() calls.
	public int GetReusableBufferCapacity()
	{
		using (syncMonitor.Enter())
		{
			int total = 0;
			total += commands.GetBufferCapacity();
			total += broadphase.GetBufferCapacity() + treeBroadphase.GetBufferCapacity();
			total += stepManifolds.Capacity;
			total += solver.GetBufferCapacity();
			total += eventBuffer.GetBufferCapacity();
			total += pairStates.Capacity + nextPairStates.Capacity + observedPairs.Capacity + sweptSensors.Capacity;
			total += warmStartImpulses.Capacity;
			total += snapshotBuffer.Capacity + stateBuffer.Capacity;
			total += constraintGraph.GetBufferCapacity();
			total += joints.GetBufferCapacity();
			total += jointSolver.GetBufferCapacity();
			total += jointEvents.GetBufferCapacity();
			total += coloringItems.Capacity;
			total += staticNeighbors.Capacity;
			total += sliceStarts.Capacity;
			total += colorBlockStarts.Capacity;
			for (int i = 0; i < workerManifolds.Count; i++)
				total += workerManifolds[i].Capacity;
			return total;
		}
	}

	public int GetManifoldCacheCount()
	{
		using (syncMonitor.Enter())
			return manifoldCache.Count;
	}

	public int GetSolverConstraintCount()
	{
		using (syncMonitor.Enter())
			return solver.ConstraintCount;
	}

	// Total scalar constraint rows solved last tick: each contact point contributes
	// a normal and a friction row, plus every active joint row (limit, motor,
	// spring and point rows included).
	public int GetConstraintRowCount()
	{
		using (syncMonitor.Enter())
			return solver.ConstraintCount * 2 + jointSolver.RowCount;
	}

	// How many contact constraints of the last Step() found their cached impulse.
	// Equals GetSolverConstraintCount() once a scene's contacts are steady.
	public int GetWarmStartedConstraintCount()
	{
		using (syncMonitor.Enter())
			return solver.warmStartedCount;
	}

	// Number of color batches in the last Step()'s constraint graph.
	public int GetConstraintColorCount()
	{
		using (syncMonitor.Enter())
			return constraintGraph.ColorCount;
	}

	// Verifies the last Step()'s coloring invariant: every solid manifold appears
	// exactly once and no mutable body appears twice within one color batch. Used
	// by the multi-thread parity suite.
	public bool ValidateConstraintColoring()
	{
		using (syncMonitor.Enter())
			return constraintGraph.Validate(storage, coloringItems);
	}

	public int GetShapeCount(BodyId id)
	{
		using (syncMonitor.Enter())
			return storage.GetShapeCount(id);
	}

	public void SetRotation(BodyId id, float rotationRadians)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetRotation(id, rotationRadians));
	}

	public void SetPosition(BodyId id, Vector2D position)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetPosition(id, position));
	}

	// Teleport: both parts of the pose at once, nothing swept or interpolated.
	// Drops the body's cached contact and joint impulses and wakes what was around
	// it. carryConnected moves the jointed dynamic bodies along (TeleportCarrying).
	public void SetPose(BodyId id, Vector2D position, float rotation, bool carryConnected = false)
	{
		using (syncMonitor.Enter())
		{
			PhysicsCommand command = PhysicsCommand.SetPose(id, position, rotation);
			command.boolValue = carryConnected;
			QueueLocal(command);
		}
	}

	public void SetVelocity(BodyId id, Vector2D velocity)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetVelocity(id, velocity));
	}

	public void SetAngularVelocity(BodyId id, float angularVelocity)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetAngularVelocity(id, angularVelocity));
	}

	// Explicit mass assignment; also switches the body out of Density mode.
	public void SetMass(BodyId id, float mass)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetMass(id, mass));
	}

	// Explicit mass, centre of mass and inertia; stays authoritative until
	// SetMassFromDensity.
	public void SetMassProperties(BodyId id, float mass, Vector2D centreOfMass, float inertia)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetMassProperties(id, mass, centreOfMass, inertia));
	}

	public void SetCentreOfMass(BodyId id, Vector2D centreOfMass)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.Simple(.SetCentreOfMass, id, 0.0f, 0.0f, centreOfMass));
	}

	public void SetAdditionalMass(BodyId id, float additionalMass)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.Simple(.SetAdditionalMass, id, additionalMass));
	}

	// 0 disables a cap (default).
	public void SetSpeedLimits(BodyId id, float maxLinearSpeed, float maxAngularSpeed)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.Simple(.SetSpeedLimits, id, maxLinearSpeed, maxAngularSpeed));
	}

	public void SetPositionLocks(BodyId id, bool lockX, bool lockY)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.Simple(.SetPositionLocks, id, lockX ? 1.0f : 0.0f, lockY ? 1.0f : 0.0f));
	}

	public bool TryGetBodyExtras(BodyId id, out BodyExtras value)
	{
		using (syncMonitor.Enter())
			return storage.TryGetExtras(id, out value);
	}

	public bool TryGetVelocityAtPoint(BodyId id, Vector2D worldPoint, out Vector2D velocity)
	{
		using (syncMonitor.Enter())
			return storage.TryGetVelocityAtPoint(id, worldPoint, out velocity);
	}

	// Switches the body to Density mode: total mass = sum(shape area * density).
	public void SetMassFromDensity(BodyId id)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetMassFromDensity(id));
	}

	public void SetGravityScale(BodyId id, float gravityScale)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetGravityScale(id, gravityScale));
	}

	public void SetStatic(BodyId id, bool isStatic)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetStatic(id, isStatic));
	}

	public void SetMotion(BodyId id, BodyMotion motion)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetMotion(id, motion));
	}

	public bool TryGetMotion(BodyId id, out BodyMotion motion)
	{
		using (syncMonitor.Enter())
			return storage.TryGetMotion(id, out motion);
	}

	// ticks > 1 smooths a target that arrives less often than the world steps: the
	// body moves at constant velocity and lands on the last tick. A new target
	// restarts the countdown.
	public void SetKinematicTarget(BodyId id, Vector2D position, float rotation, int32 ticks = 1)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetKinematicTarget(id, position, rotation, 0, 0, ticks));
	}

	// Step motion: a dynamic body driven to a pose, velocity derived from the delta,
	// contacts still reported.
	public void SetStepTarget(BodyId id, Vector2D position, float rotation)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetStepTarget(id, position, rotation));
	}

	public void SetFreezeRotation(BodyId id, bool freezeRotation)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetFreezeRotation(id, freezeRotation));
	}

	public bool IsStatic(BodyId id)
	{
		using (syncMonitor.Enter())
			return storage.IsStatic(id);
	}

	public bool IsRotationFrozen(BodyId id)
	{
		using (syncMonitor.Enter())
			return storage.IsRotationFrozen(id);
	}

	public bool TryGetPosition(BodyId id, out Vector2D position)
	{
		using (syncMonitor.Enter())
			return storage.TryGetPosition(id, out position);
	}

	public bool TryGetRotation(BodyId id, out float rotation)
	{
		using (syncMonitor.Enter())
			return storage.TryGetRotation(id, out rotation);
	}

	public bool TryGetVelocity(BodyId id, out Vector2D velocity)
	{
		using (syncMonitor.Enter())
			return storage.TryGetVelocity(id, out velocity);
	}

	public bool TryGetAngularVelocity(BodyId id, out float angularVelocity)
	{
		using (syncMonitor.Enter())
			return storage.TryGetAngularVelocity(id, out angularVelocity);
	}

	public bool TryGetMass(BodyId id, out float mass)
	{
		using (syncMonitor.Enter())
			return storage.TryGetMass(id, out mass);
	}

	public bool TryGetMassMode(BodyId id, out MassMode mode)
	{
		using (syncMonitor.Enter())
			return storage.TryGetMassMode(id, out mode);
	}

	public bool TryGetGravityScale(BodyId id, out float gravityScale)
	{
		using (syncMonitor.Enter())
			return storage.TryGetGravityScale(id, out gravityScale);
	}

	public bool TryGetInertia(BodyId id, out float inertia)
	{
		using (syncMonitor.Enter())
			return storage.TryGetInertia(id, out inertia);
	}

	public bool TryGetCenterOfMass(BodyId id, out Vector2D centerOfMass)
	{
		using (syncMonitor.Enter())
			return storage.TryGetCenterOfMass(id, out centerOfMass);
	}

	public bool TryGetBodyAABB(BodyId id, out AABB aabb)
	{
		using (syncMonitor.Enter())
		{
			int index;
			if (!storage.TryGetIndex(id, out index))
			{
				aabb = .(.Zero, .Zero);
				return false;
			}

			aabb = storage.ComputeAABB(index);
			return true;
		}
	}

	// Tight AABB of a body slot as of the last AABB refresh (slot index, not a handle).
	public AABB GetBodyAABBBySlot(int slot)
	{
		using (syncMonitor.Enter())
			return storage.bodyAABBs[slot];
	}

	public AABB GetBodyAABB(BodyId id)
	{
		AABB aabb;
		if (TryGetBodyAABB(id, out aabb))
			return aabb;
		return .(.Zero, .Zero);
	}

	public void SetLinearDamping(BodyId id, float damping)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetLinearDamping(id, damping));
	}

	public void SetAngularDamping(BodyId id, float damping)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetAngularDamping(id, damping));
	}

	public bool TryGetLinearDamping(BodyId id, out float damping)
	{
		using (syncMonitor.Enter())
			return storage.TryGetLinearDamping(id, out damping);
	}

	public bool TryGetAngularDamping(BodyId id, out float damping)
	{
		using (syncMonitor.Enter())
			return storage.TryGetAngularDamping(id, out damping);
	}

	public void ApplyForce(BodyId id, Vector2D force)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.ApplyForce(id, force));
	}

	public void ApplyTorque(BodyId id, float torque)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.ApplyTorque(id, torque));
	}

	public void ApplyForceAtPoint(BodyId id, Vector2D force, Vector2D worldPoint)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.ApplyForceAtPoint(id, force, worldPoint));
	}

	public void ApplyImpulse(BodyId id, Vector2D impulse)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.ApplyImpulse(id, impulse));
	}

	public void ApplyImpulseAtPoint(BodyId id, Vector2D impulse, Vector2D worldPoint)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.ApplyImpulseAtPoint(id, impulse, worldPoint));
	}

	public void ApplyAngularImpulse(BodyId id, float angularImpulse)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.ApplyAngularImpulse(id, angularImpulse));
	}

	public void ClearForces(BodyId id)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.ClearForces(id));
	}

	// Wakes without moving. True for any valid handle (static/kinematic bodies
	// never sleep, so waking them is a successful no-op).
	public bool WakeBody(BodyId id)
	{
		using (syncMonitor.Enter())
		{
			if (!storage.IsValid(id))
				return false;
			QueueLocal(PhysicsCommand.WakeBody(id));
			return true;
		}
	}

	public bool IsBodySleeping(BodyId id)
	{
		using (syncMonitor.Enter())
			return storage.IsSleeping(id);
	}

	public bool TryGetSleepTimer(BodyId id, out float seconds)
	{
		using (syncMonitor.Enter())
			return storage.TryGetSleepTimer(id, out seconds);
	}

	public int GetSleepingBodyCount()
	{
		using (syncMonitor.Enter())
		{
			int count = 0;
			for (int i = 0; i < storage.generations.Count; i++)
			{
				if (storage.active[i] && storage.flags[i].HasFlag(.IsSleeping))
					count++;
			}
			return count;
		}
	}

	// Number of body slots, including free slots. Diagnostics and tests walk
	// slots with GetBodyIdAtSlot().
	public int GetBodySlotCount()
	{
		using (syncMonitor.Enter())
			return storage.generations.Count;
	}

	public BodyId GetBodyIdAtSlot(int index)
	{
		using (syncMonitor.Enter())
		{
			if (index < 0 || index >= storage.generations.Count || !storage.active[index])
				return BodyId.Invalid;
			return storage.GetId(index);
		}
	}

	public bool TryGetBodyFilter(BodyId id, out CollisionFilter filter)
	{
		using (syncMonitor.Enter())
		{
			int index;
			if (!storage.TryGetIndex(id, out index))
			{
				filter = CollisionFilter.Default;
				return false;
			}

			filter = storage.GetCollisionFilter(index);
			return true;
		}
	}

	// Recomputes the sweep-and-prune candidate pairs for the current state and
	// copies the deterministically sorted canonical keys into the caller's list.
	// The headless SAP-vs-brute-force check uses this instead of the pairs from
	// the last Step(), whose sleep flags may have changed during the tick.
	public int ComputeBroadphasePairs(List<uint64> destination)
	{
		using (syncMonitor.Enter())
		{
			storage.UpdateAABBs();
			UpdateBroadphase();

			destination.Clear();
			List<uint64> active = ActivePairs;
			for (int i = 0; i < active.Count; i++)
				destination.Add(active[i]);
			return destination.Count;
		}
	}

	public bool TryGetRenderTransform(BodyId id, float alpha, out Vector2D outPos, out float outRotation)
	{
		using (syncMonitor.Enter())
			return storage.TryGetRenderTransform(id, alpha, out outPos, out outRotation);
	}

	// Render pose between the previous step (alpha 0) and the current one (alpha 1).
	// A body spawned or teleported (SetPose/SetPosition/SetRotation) shows its
	// current pose at every alpha until the step after. Never affects the hash.
	public bool GetInterpolatedPose(BodyId id, float alpha, out BodyTransform pose)
	{
		pose = default;
		return TryGetRenderTransform(id, alpha, out pose.position, out pose.rotation);
	}

	// Deterministic lockstep/rollback entry point: the caller tags the mutation
	// with the tick it must be applied for and a sender-assigned sequence id.
	// Commands wait until the start of the Step() that reaches their targetTick,
	// where they are sorted by (targetTick, sequenceId) before any physics runs.
	public void QueueCommand(PhysicsCommand command)
	{
		using (syncMonitor.Enter())
			commands.Enqueue(command);
	}

	public int GetPendingCommandCount()
	{
		using (syncMonitor.Enter())
			return commands.Count;
	}

	// Narrowphase query for a single pair, used by debug overlays and the
	// headless narrowphase checks. Callers must not retain the manifold across
	// steps because contact points and impulses are rebuilt every tick.
	public bool TryGetContact(BodyId bodyA, BodyId bodyB, out ContactManifold manifold)
	{
		using (syncMonitor.Enter())
			return CollisionDetector.Detect(storage, bodyA, bodyB, out manifold);
	}

	// Appends every contact manifold for the pair; chain bodies produce one per
	// overlapping segment (each carrying its (shapeIndex, segmentIndex) subKey).
	// The caller's list is cleared first and reused across calls.
	public int TryGetContacts(BodyId bodyA, BodyId bodyB, List<ContactManifold> manifolds)
	{
		using (syncMonitor.Enter())
		{
			manifolds.Clear();
			return CollisionDetector.DetectAll(storage, bodyA, bodyB, manifolds);
		}
	}

	// FNV-1a hash over the tick count, every active body in slot index order, the
	// shape pools and the warm-start impulse mirror; two worlds with bit-identical
	// state (including the cached impulses that drive the next tick) hash equally.
	public uint64 ComputeStateHash()
	{
		using (syncMonitor.Enter())
			return StateHasher.Compute(storage, shapes, joints, tickCount, warmStartImpulses, pairStates);
	}

	public uint64 ComputeBodyStateHash()
	{
		using (syncMonitor.Enter())
			return StateHasher.ComputeBodies(storage, tickCount);
	}

	public uint64 ComputeShapeStateHash()
	{
		using (syncMonitor.Enter())
			return StateHasher.ComputeShapes(shapes);
	}

	// Captures the whole simulation state into the world's reusable snapshot
	// buffer. RestoreSnapshot() rewinds to that capture.
	public void SaveSnapshot()
	{
		using (syncMonitor.Enter())
			PhysicsSnapshot.Save(storage, shapes, joints, tickCount, warmStartImpulses, pairStates, snapshotBuffer);
	}

	public bool RestoreSnapshot()
	{
		using (syncMonitor.Enter())
		{
			uint64 restoredTick;
			if (!PhysicsSnapshot.Restore(storage, shapes, joints, out restoredTick, warmStartImpulses, pairStates, snapshotBuffer))
				return false;

			FinishRestore(restoredTick);
			return true;
		}
	}

	// Everything derived from the restored arrays.
	private void FinishRestore(uint64 restoredTick)
	{
		tickCount = restoredTick;
		queryTreeStale = true;
		storage.hasNewBodies = false;
		eventBuffer.Clear();
		jointEvents.Clear();
		RebuildManifoldCache();
		RequeueJointBreaks();
	}

#if !STAMPEDE_NO_THREADS
	// Background wall-clock loop for the Example demo. Embedded hosts do not need
	// it: they call Step() themselves (see FixedStepAccumulator).
	public void Simulate()
	{
		if (running)
			return;

		stopwatch.Start();
		running = true;
		simThread = new Thread(new => physicsLoop);
		simThread.Start(false);
	}
#endif

	// Ends Simulate(); does nothing if it was never started.
	public void Stop()
	{
#if !STAMPEDE_NO_THREADS
		if (!running)
			return;

		running = false;
		if (simThread != null)
		{
			simThread.Join();
			DeleteAndNullify!(simThread);
		}
		stopwatch.Stop();
#endif
	}

#if !STAMPEDE_NO_THREADS
	private void physicsLoop()
	{
		double nextStepTime = stopwatch.Elapsed.TotalSeconds;

		while (running)
		{
			double now = stopwatch.Elapsed.TotalSeconds;
			if (now >= nextStepTime)
			{
				float deltaTime = fixedDeltaTime;
				Step(deltaTime);
				nextStepTime += deltaTime;

				if (now - nextStepTime > PhysicsSettings.MaxFrameTime)
					nextStepTime = now + deltaTime;
			}
			else
			{
				double remainingMs = (nextStepTime - now) * 1000.0;
				if (remainingMs > 2.0)
					Thread.Sleep((int32)(remainingMs - 1.5));
				else
					Thread.Yield();
			}
		}
	}
#endif

	// Stage context passed by pointer to the dispatch callbacks. Function pointers
	// and a shared read-only context (never a delegate) keep every DispatchRange
	// call allocation free.
	private struct StepContext
	{
		public BodyStorage storage;
		public ImpulseSolver solver;
		public AABB worldBounds;
		public bool useWorldBounds;
		public float maxCoordinate;
		public Vector2D gravity;
		public float deltaTime;
		public int subStep;
		public int subSteps;
		public int velocityIterations;
		public float restitutionThreshold;
		public float linearSleepThreshold;
		public float angularSleepThreshold;
	}

	private struct NarrowphaseContext
	{
		public BodyStorage storage;
		public List<uint64> pairs;
		public List<List<ContactManifold>> slices;
		public List<int> sliceStarts;
		public PhysicsWorld world;
		public float speculativeDistance;
	}

	// Advances the simulation by one fixed step:
	//   1. parallel velocity integration (gravity/forces/damping),
	//   2. parallel AABB refresh and serial sweep-and-prune broadphase,
	//   3. parallel narrowphase slices merged in pair order,
	//   4. serial wake propagation, events and greedy constraint-graph coloring,
	//   5. color-major constraints, serial warm start, parallel per-color velocity
	//      iterations, parallel position integration, parallel per-color NGS,
	//   6. parallel rest-timer update, serial island sleep and the serial
	//      cache/render swap.
	// Every buffer used here is owned and reused, so a steady-state step performs
	// no heap allocation. Public so lockstep clients and deterministic test
	// harnesses can drive the world manually; Simulate() wraps it in a wall-clock
	// fixed-timestep loop for interactive demos.
	// Advances by this world's fixedDeltaTime.
	public void Step()
	{
		Step(fixedDeltaTime);
	}

	public void Step(float deltaTime)
	{
		using (syncMonitor.Enter())
		{
			ApplyPendingCommands(tickCount);
			storage.hasNewBodies = false;
			queryTreeStale = true;

			int count = storage.generations.Count;

			StepContext context = .();
			context.storage = storage;
			context.solver = solver;
			context.worldBounds = worldBounds;
			context.useWorldBounds = useWorldBounds && worldBoundsMode == .Clamp;
			context.maxCoordinate = maxCoordinate;
			context.gravity = worldGravity;
			SolverSettings settings = solverTunables;
			int subSteps = settings.subSteps;
			float h = deltaTime / subSteps;
			context.deltaTime = h;
			context.subSteps = subSteps;
			context.velocityIterations = settings.velocityIterations;
			context.restitutionThreshold = settings.restitutionThreshold;
			context.linearSleepThreshold = settings.linearSleepThreshold;
			context.angularSleepThreshold = settings.angularSleepThreshold;
			jointSolver.jointRecovery = settings.jointRecovery;
			jointSolver.maxCorrection = settings.maxCorrection;
			solver.Configure(settings, h);

			// 1. Velocity integration on 1:1 body slots. Positions move after the
			// solver, so contacts are detected on start-of-tick transforms.
			ApplyEffectors(h);
			jobs.DispatchRange(0, (int32)count, => IntegrateVelocityBody, &context);

			// 2. AABB refresh (parallel), then the serial sweep-and-prune pass.
			// Joints with collideConnected == false drop their pair here.
			jobs.DispatchRange(0, (int32)count, => UpdateAABBBody, &context);
			UpdateBroadphase();

			// 3. Narrowphase over disjoint candidate-pair slices.
			eventBuffer.Clear();
			stepManifolds.Clear();
			int sliceCount = RunNarrowphase(settings.speculativeDistance);

			// 4. Ordered merge: wake propagation, contact/sensor events and the solid
			// manifold list, all in candidate-pair order. Jointed bodies wake their
			// partners before the solver runs.
			if (settings.internalEdgeRemoval)
				CollectStaticNeighbors();
			MergeSolidManifolds(sliceCount, deltaTime);
			UpdatePairStates(sliceCount);
			WakeJointPartners();

			// 5. Assemble joint rows, build the combined coloring list (all contacts
			// by pair key, then all active joints by type/index) and run greedy
			// coloring over both.
			jointSolver.Assemble(storage, joints, h);
			BuildColoringItems();
			constraintGraph.AssignColors(storage, coloringItems);

			// 6. Build solver constraints color-major and record every color's block
			// range. One block is one manifold or one joint, so its rows always run
			// in the same worker callback.
			solver.Begin();
			colorBlockStarts.Clear();
			colorBlockStarts.Add(0);
			int colorCount = constraintGraph.ColorCount;
			for (int color = 0; color < colorCount; color++)
			{
				int itemStart = constraintGraph.GetColorStart(color);
				int itemEnd = constraintGraph.GetColorEnd(color);
				for (int position = itemStart; position < itemEnd; position++)
				{
					ConstraintItem item = constraintGraph.GetItem(position);
					if (item.kind == .Contact)
						solver.AddManifold(storage, stepManifolds[item.payload], item.payload, manifoldCache);
					else
						solver.AddJointBlock(jointSolver.GetRowStart(item.payload), jointSolver.GetRowCount(item.payload), item.payload, subSteps > 1);
				}
				colorBlockStarts.Add(solver.BlockCount);
			}

			// 7-9, once per substep: warm start, velocity iterations, position
			// integration, position corrections. A color batch never contains two
			// manifolds that share a mutable body, so every dispatch writes disjoint
			// body state.
			for (int subStep = 0; subStep < subSteps; subStep++)
			{
				context.subStep = subStep;
				if (subStep > 0)
				{
					// Joint impulses carry over through the joint pools. Only the
					// last substep's break events survive.
					jointEvents.Clear();
					jointSolver.Publish(storage, joints, h, jointEvents);
					ApplyEffectors(h);
					jobs.DispatchRange(0, (int32)count, => IntegrateVelocityBody, &context);
					jointSolver.Assemble(storage, joints, h);
					solver.PrepareSubstep(storage);
				}

				solver.WarmStart(storage);
				SolveColors(&context, colorCount, settings.velocityIterations, => SolveVelocityBlockBody);

				// 8. Integrate positions (parallel), including world-bounds clamping.
				if (subStep == 0)
					CaptureContinuousStart(count);
				jobs.DispatchRange(0, (int32)count, => IntegratePositionBody, &context);

				// 9. Per-color parallel NGS position corrections.
				SolveColors(&context, colorCount, settings.positionIterations, => SolvePositionBlockBody);

				if (solver.soft)
				{
					solver.relaxing = true;
					SolveColors(&context, colorCount, settings.positionIterations, => SolveVelocityBlockBody);
					solver.relaxing = false;
				}
			}

			// Cut fast motion at its first time of impact (serial, see SolveContinuous).
			SolveContinuous();

			// 10. Publish impulses and the warm-start cache, evaluate sleep in
			// parallel, refresh AABBs and render buffers, advance the tick.
			solver.PublishImpulses(stepManifolds);
			PublishManifoldCache();
			RecordSolidContacts(deltaTime);

			// Joint impulses, reaction forces and break events (deterministically
			// queued for tickCount + 1 so this tick's hash is unaffected).
			jointEvents.Clear();
			jointSolver.Publish(storage, joints, h, jointEvents);
			EnqueueJointBreaks();

			// Auto-sleep uses the post-solver velocity, so a body resting on a
			// contact still counts down instead of being kept awake by gravity.
			// The parallel pass only accumulates rest timers; the serial island
			// pass is what actually sleeps a connected pile atomically.
			context.deltaTime = deltaTime;
			jobs.DispatchRange(0, (int32)count, => UpdateSleepBody, &context);
			SleepIslands();
			jobs.DispatchRange(0, (int32)count, => UpdateAABBBody, &context);

			storage.PublishRenderState();
			lastStepTime = stopwatch.Elapsed.TotalSeconds;
			tickCount++;
		}
	}

	private void SolveColors(StepContext* context, int colorCount, int iterations, function void(void*, int32) body)
	{
		for (int iteration = 0; iteration < iterations; iteration++)
		{
			for (int color = 0; color < colorCount; color++)
			{
				int start = colorBlockStarts[color];
				int rangeCount = colorBlockStarts[color + 1] - start;
				jobs.DispatchRange((int32)start, (int32)rangeCount, body, context);
			}
		}
	}

	// Narrowphase of the current candidate pairs into workerManifolds; returns the slice count.
	private int RunNarrowphase(float speculativeDistance = 0.0f)
	{
		int pairCount = ActivePairs.Count;
		int sliceCount = ComputeSliceCount(pairCount);
		PrepareSlices(pairCount, sliceCount);

		NarrowphaseContext context = .();
		context.storage = storage;
		context.pairs = ActivePairs;
		context.slices = workerManifolds;
		context.sliceStarts = sliceStarts;
		context.world = this;
		context.speculativeDistance = speculativeDistance;
		jobs.DispatchRange(0, (int32)sliceCount, => DetectManifoldsSlice, &context);
		return sliceCount;
	}

	// Kinematic and static bodies never collide among themselves.
	private static bool NeverCollide(BodyStorage storage, int indexA, int indexB)
	{
		bool fixedA = storage.motions[indexA] == .Kinematic || storage.flags[indexA].HasFlag(.IsStatic);
		bool fixedB = storage.motions[indexB] == .Kinematic || storage.flags[indexB].HasFlag(.IsStatic);
		return fixedA && fixedB;
	}

	// Spreads the candidate pairs over a bounded number of slices. More slices than
	// pool threads keep the pool's 16-element chunked claiming balanced, while each
	// slice still writes to its own list.
	private int ComputeSliceCount(int pairCount)
	{
		if (pairCount <= 0)
			return 0;
		if (jobs.WorkerCount == 0)
			return 1;
		return Math.Clamp(Math.Min(jobs.TotalThreadCount * SlicesPerWorker, pairCount), 1, workerManifolds.Count);
	}

	// Contiguous slice ranges. Integer division of pairCount * slice / sliceCount
	// is exact, deterministic and handles empty slices.
	private void PrepareSlices(int pairCount, int sliceCount)
	{
		sliceStarts.Resize(sliceCount + 1);
		if (sliceCount <= 0)
		{
			sliceStarts[0] = 0;
			return;
		}

		for (int slice = 0; slice <= sliceCount; slice++)
			sliceStarts[slice] = (int)((int64)pairCount * slice / sliceCount);
	}

	// One worker body per slice: clears the slice's reusable list and appends the
	// manifolds of every pair in the slice, preserving pair order.
	private static void DetectManifoldsSlice(void* rawContext, int32 sliceIndex)
	{
		NarrowphaseContext* context = (NarrowphaseContext*)rawContext;
		List<ContactManifold> manifolds = context.slices[sliceIndex];
		manifolds.Clear();

		int start = context.sliceStarts[sliceIndex];
		int end = context.sliceStarts[sliceIndex + 1];
		BodyStorage storage = context.storage;
		for (int pairIndex = start; pairIndex < end; pairIndex++)
		{
			uint64 pairKey = context.pairs[pairIndex];
			int indexA = BroadphaseSAP.PairLowIndex(pairKey);
			int indexB = BroadphaseSAP.PairHighIndex(pairKey);
			if (NeverCollide(storage, indexA, indexB))
				continue;
			int first = manifolds.Count;
			CollisionDetector.DetectAll(storage, storage.GetId(indexA), storage.GetId(indexB), manifolds);
			if (context.speculativeDistance > 0.0f)
				context.world.AddSpeculative(indexA, indexB, context.speculativeDistance, manifolds, first);
		}
	}

	private void CaptureAwake()
	{
		int bodyCount = storage.generations.Count;
		awakeAtMerge.Resize(bodyCount);
		for (int i = 0; i < bodyCount; i++)
			awakeAtMerge[i] = IsAwakeDynamic(i) || (storage.active[i] && storage.motions[i] == .Kinematic);
	}

	// Serial merge in slice order, which is exactly broadphase pair order. Wake
	// propagation, event emission and the solid manifold list are all built here so
	// none of them depends on which worker produced a manifold.
	private void MergeSolidManifolds(int sliceCount, float deltaTime)
	{
		CaptureAwake();

		for (int slice = 0; slice < sliceCount; slice++)
		{
			List<ContactManifold> manifolds = workerManifolds[slice];
			for (int manifoldIndex = 0; manifoldIndex < manifolds.Count; manifoldIndex++)
			{
				ContactManifold manifold = manifolds[manifoldIndex];
				if (manifold.pointCount <= 0)
					continue;

				if (manifold.isSensor)
				{
					RecordSensorEvent(manifold);
					continue;
				}

				if (solverTunables.internalEdgeRemoval)
				{
					bool kept = RemoveInternalEdge(ref manifold);
					if (!kept)
						manifold.pointCount = 0;
					// Pair states read the worker lists.
					manifolds[manifoldIndex] = manifold;
					if (!kept)
						continue;
				}

				if (!ModifyContact(ref manifold, deltaTime))
					continue;

				// Wake-on-touch: only an awake dynamic body that is genuinely
				// moving at the contact wakes a sleeping one, so a settled pile
				// does not wake itself ring by ring just because one body stirred.
				int indexA;
				int indexB;
				bool validA = storage.TryGetIndex(manifold.bodyA, out indexA);
				bool validB = storage.TryGetIndex(manifold.bodyB, out indexB);
				bool speculative = manifold.IsSpeculative;
				if (validA && validB && !speculative)
				{
					bool sleepingA = storage.IsSleeping(indexA);
					bool sleepingB = storage.IsSleeping(indexB);
					if (sleepingA != sleepingB)
					{
						int awakeIndex = sleepingA ? indexB : indexA;
						int sleepingIndex = sleepingA ? indexA : indexB;
						if (WouldMoveNeighbor(storage, awakeIndex, manifold, deltaTime / solverTunables.subSteps))
							storage.WakeBody(sleepingIndex);
					}
				}

				if (!speculative)
					eventBuffer.AddContact(manifold);
				stepManifolds.Add(manifold);
			}
		}
	}

	// Decides whether an awake body would actually move the sleeping one it touches.
	// Reconstructs the body's velocity from before this tick's gravity was added -
	// so a body merely resting on its neighbour reads as still - and asks whether
	// it is moving at the contact point faster than the sleep tolerance. Bodies
	// woken earlier in this same merge are excluded: they were not integrated and
	// would otherwise read as a phantom gravity fall and wake the next ring.
	private bool WouldMoveNeighbor(BodyStorage storage, int awakeIndex, ContactManifold manifold, float deltaTime)
	{
		if (awakeIndex < 0 || awakeIndex >= awakeAtMerge.Count || !awakeAtMerge[awakeIndex])
			return false;

		// A moving kinematic body wakes what it touches; its velocity is its own
		// (no damping or gravity to undo).
		Vector2D velocity = storage.velocities[awakeIndex];
		if (storage.motions[awakeIndex] != .Kinematic)
			velocity = velocity * (1.0f + storage.linearDampings[awakeIndex] * deltaTime)
				- worldGravity * storage.gravityScales[awakeIndex] * deltaTime;
		if (awakeIndex < effectorDeltas.Count)
			velocity -= effectorDeltas[awakeIndex];
		float angularVelocity = storage.angularVelocities[awakeIndex] * (1.0f + storage.angularDampings[awakeIndex] * deltaTime);

		Vector2D contactPoint = manifold.points[0].position;
		Vector2D r = contactPoint - storage.positions[awakeIndex];
		Vector2D contactVelocity = velocity + Vector2D.Cross(angularVelocity, r);

		float threshold = solverTunables.linearSleepThreshold;
		return contactVelocity.LengthSquared > threshold * threshold;
	}

	private static void IntegrateVelocityBody(void* rawContext, int32 index)
	{
		StepContext* context = (StepContext*)rawContext;
		BodyStorage storage = context.storage;
		if (!storage.active[index])
			return;

		BodyFlags flags = storage.flags[index];
		if (flags.HasFlag(.IsStatic) || flags.HasFlag(.IsSleeping) || flags.HasFlag(.OutOfWorld))
			return;

		if (context.subStep == 0)
		{
			storage.prevPositions[index] = storage.positions[index];
			storage.prevRotations[index] = storage.rotations[index];
		}

		// Kinematic: no dynamics. Step motion (dynamic with a target): no gravity or
		// forces either. A target sets the velocity that lands exactly on it.
		bool driven = storage.hasTargets[index];
		if (storage.motions[index] == .Kinematic || driven)
		{
			if (driven)
			{
				int remaining = context.subSteps * (storage.extras[index].targetDelay + 1) - context.subStep;
				float inverseRemaining = 1.0f / (context.deltaTime * remaining);
				storage.velocities[index] = (storage.targetPositions[index] - storage.positions[index]) * inverseRemaining;
				storage.angularVelocities[index] = (storage.targetRotations[index] - storage.rotations[index]) * inverseRemaining;
				storage.forces[index] = .Zero;
				storage.torques[index] = 0.0f;
			}
			return;
		}

		bool freezeRotation = flags.HasFlag(.FreezeRotation);
		float deltaTime = context.deltaTime;

		Vector2D velocity = storage.velocities[index];
		velocity += (storage.forces[index] * storage.invMasses[index]
			+ context.gravity * storage.gravityScales[index]) * deltaTime;

		float angularVelocity = storage.angularVelocities[index];
		if (!freezeRotation)
			angularVelocity += storage.torques[index] * storage.invInertias[index] * deltaTime;

		velocity *= 1.0f / (1.0f + storage.linearDampings[index] * deltaTime);
		angularVelocity *= 1.0f / (1.0f + storage.angularDampings[index] * deltaTime);

		BodyStorage.ClampSpeeds(storage.extras[index], ref velocity, ref angularVelocity);
		if (flags.HasFlag(.LockX))
			velocity.x = 0.0f;
		if (flags.HasFlag(.LockY))
			velocity.y = 0.0f;

		storage.velocities[index] = velocity;
		storage.angularVelocities[index] = angularVelocity;

		// Forces act on every substep of the tick.
		if (context.subStep == context.subSteps - 1)
		{
			storage.forces[index] = .Zero;
			storage.torques[index] = 0.0f;
		}
	}

	private static void IntegratePositionBody(void* rawContext, int32 index)
	{
		StepContext* context = (StepContext*)rawContext;
		BodyStorage storage = context.storage;
		if (!storage.active[index])
			return;

		BodyFlags flags = storage.flags[index];
		if (flags.HasFlag(.IsStatic) || flags.HasFlag(.IsSleeping) || flags.HasFlag(.OutOfWorld))
			return;

		// The solver may have pushed velocity past a cap or into a locked axis.
		Vector2D stepVelocity = storage.velocities[index];
		float stepAngular = storage.angularVelocities[index];
		BodyStorage.ClampSpeeds(storage.extras[index], ref stepVelocity, ref stepAngular);
		if (flags.HasFlag(.LockX))
			stepVelocity.x = 0.0f;
		if (flags.HasFlag(.LockY))
			stepVelocity.y = 0.0f;
		storage.velocities[index] = stepVelocity;
		storage.angularVelocities[index] = stepAngular;

		storage.positions[index] += stepVelocity * context.deltaTime;

		// Written as !(<=) so NaN also trips the flag.
		Vector2D p = storage.positions[index];
		if (!(Math.Abs(p.x) <= context.maxCoordinate && Math.Abs(p.y) <= context.maxCoordinate))
		{
			storage.flags[index] = storage.flags[index] | .OutOfWorld;
			storage.positions[index] = .(Math.Clamp(p.x == p.x ? p.x : 0.0f, -context.maxCoordinate, context.maxCoordinate), Math.Clamp(p.y == p.y ? p.y : 0.0f, -context.maxCoordinate, context.maxCoordinate));
			storage.velocities[index] = .Zero;
			storage.angularVelocities[index] = 0.0f;
			return;
		}

		if (!flags.HasFlag(.FreezeRotation))
			storage.rotations[index] += storage.angularVelocities[index] * context.deltaTime;

		if (storage.motions[index] == .Kinematic || storage.hasTargets[index])
		{
			// Land exactly on the target; velocity stays so contacts see the motion.
			if (storage.hasTargets[index] && context.subStep == context.subSteps - 1)
			{
				if (storage.extras[index].targetDelay > 0)
					storage.extras[index].targetDelay--;
				else
				{
					storage.positions[index] = storage.targetPositions[index];
					storage.rotations[index] = storage.targetRotations[index];
				}
			}
			return;
		}

		// Each body clamps itself, so the world-bounds pass needs no barrier of its
		// own and stays deterministic per slot.
		if (context.useWorldBounds)
			ImpulseSolver.ResolveWorldBounds(storage, storage.GetId(index), context.worldBounds, context.velocityIterations, context.restitutionThreshold);
	}

	private static void UpdateAABBBody(void* rawContext, int32 index)
	{
		StepContext* context = (StepContext*)rawContext;
		BodyStorage storage = context.storage;
		if (!storage.active[index])
			return;
		storage.bodyAABBs[index] = storage.ComputeAABB(index);
	}

	private static void UpdateSleepBody(void* rawContext, int32 index)
	{
		StepContext* context = (StepContext*)rawContext;
		context.storage.UpdateSleepTimer(index, context.deltaTime, context.linearSleepThreshold, context.angularSleepThreshold);
	}

	// One island per connected component of awake dynamic bodies linked by solid
	// contacts. Static bodies are not members (they cannot sleep), and sleeping
	// bodies are not members (wake-on-touch already woke anyone an awake body
	// actually touches). An island sleeps atomically once every member has been
	// resting for TimeToSleep, which is what stops a settled pile from waking
	// itself forever.
	private void BuildSleepUnions(int count)
	{

		sleepParents.Resize(count);
		sleepRootTimers.Resize(count);
		sleepPinnedRoots.Resize(count);
		for (int i = 0; i < count; i++)
		{
			sleepParents[i] = i;
			sleepRootTimers[i] = float.MaxValue;
			sleepPinnedRoots[i] = false;
		}

		for (int manifoldIndex = 0; manifoldIndex < stepManifolds.Count; manifoldIndex++)
		{
			ContactManifold manifold = stepManifolds[manifoldIndex];
			int indexA;
			int indexB;
			if (!storage.TryGetIndex(manifold.bodyA, out indexA))
				continue;
			if (!storage.TryGetIndex(manifold.bodyB, out indexB))
				continue;
			if (!CanAutoSleep(indexA) || !CanAutoSleep(indexB))
				continue;

			UnionSleep(indexA, indexB);
		}

		// Joint edges make a jointed pair one island, so half of it can never
		// sleep while the other half drifts away.
		for (int jointIndex = 0; jointIndex < joints.metas.Count; jointIndex++)
		{
			JointMeta meta = joints.metas[jointIndex];
			if (!meta.active || !meta.flags.HasFlag(.Enabled))
				continue;
			if (!meta.bodyB.IsValid)
				continue;

			int indexA;
			int indexB;
			if (!storage.TryGetIndex(meta.bodyA, out indexA))
				continue;
			if (!storage.TryGetIndex(meta.bodyB, out indexB))
				continue;
			if (!IsAwakeDynamic(indexA) || !IsAwakeDynamic(indexB))
				continue;

			UnionSleep(indexA, indexB);
		}
	}

	private bool CanAutoSleep(int index)
	{
		return IsAwakeDynamic(index) && !storage.extras[index].disallowSleep;
	}

	private float SleepTimeFor(int index)
	{
		float seconds = storage.extras[index].sleepTime;
		return seconds > 0.0f ? seconds : PhysicsSettings.TimeToSleep;
	}

	// Explicit sleep puts the body's whole contact/joint island to sleep, so
	// neighbours are never left awake against a frozen body. Bodies with
	// allowSleep == false refuse. Uses the previous tick's manifolds.
	private void SleepBodyIsland(BodyId id)
	{
		int target;
		int count = storage.generations.Count;
		if (!storage.TryGetIndex(id, out target) || !CanAutoSleep(target))
			return;

		BuildSleepUnions(count);
		int root = FindSleepRoot(target);
		for (int i = 0; i < count; i++)
		{
			if (CanAutoSleep(i) && FindSleepRoot(i) == root)
				storage.SleepBody(i);
		}
	}

	// Tallow-form operation: 0 sleep, 1 wake, 2 query (true = asleep).
	// Returns false for an invalid handle or operation.
	public bool BodySleepOperation(BodyId id, int operation)
	{
		switch (operation)
		{
		case 0: return SleepBody(id);
		case 1: return WakeBody(id);
		case 2:
			using (syncMonitor.Enter())
				return storage.IsSleeping(id);
		default: return false;
		}
	}

	public bool SleepBody(BodyId id)
	{
		using (syncMonitor.Enter())
		{
			if (!storage.IsValid(id))
				return false;
			QueueLocal(PhysicsCommand.Simple(.SleepBody, id, 0.0f));
			return true;
		}
	}

	public void SetAllowSleep(BodyId id, bool allowSleep)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.Simple(.SetAllowSleep, id, allowSleep ? 1.0f : 0.0f));
	}

	// 0 = default for each value; applies from the next step. Never wakes.
	public void SetSleepThresholds(BodyId id, float linearSpeed, float angularSpeed, float timeToSleep)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.Simple(.SetSleepThresholds, id, linearSpeed, angularSpeed, .(timeToSleep, 0.0f)));
	}

	public bool IsBodyAllowedToSleep(BodyId id)
	{
		using (syncMonitor.Enter())
		{
			BodyExtras value;
			return storage.TryGetExtras(id, out value) && !value.disallowSleep;
		}
	}

	private void SleepIslands()
	{
		int count = storage.generations.Count;
		if (count <= 0)
			return;

		BuildSleepUnions(count);

		for (int i = 0; i < count; i++)
		{
			if (!IsAwakeDynamic(i))
				continue;
			int root = FindSleepRoot(i);
			// Slack against this body's own time-to-sleep; a no-sleep body pins its
			// joint island instead of keeping contact neighbours awake.
			float slack = storage.sleepTimers[i] - SleepTimeFor(i);
			if (slack < sleepRootTimers[root])
				sleepRootTimers[root] = slack;
			if (storage.extras[i].disallowSleep)
				sleepPinnedRoots[root] = true;
		}

		// Springs, motors and active limits keep their island awake.
		for (int jointIndex = 0; jointIndex < joints.metas.Count; jointIndex++)
		{
			JointMeta meta = joints.metas[jointIndex];
			if (!meta.active || !meta.flags.HasFlag(.Enabled))
				continue;
			if (!meta.flags.HasFlag(.UseSpring) && !meta.flags.HasFlag(.EnableMotor) && !meta.flags.HasFlag(.EnableLimit))
				continue;

			int index;
			if (storage.TryGetIndex(meta.bodyA, out index) && IsAwakeDynamic(index))
				sleepPinnedRoots[FindSleepRoot(index)] = true;
			if (meta.bodyB.IsValid && storage.TryGetIndex(meta.bodyB, out index) && IsAwakeDynamic(index))
				sleepPinnedRoots[FindSleepRoot(index)] = true;
		}

		for (int i = 0; i < count; i++)
		{
			if (!CanAutoSleep(i))
				continue;
			int root = FindSleepRoot(i);
			if (!sleepPinnedRoots[root] && sleepRootTimers[root] >= 0.0f)
				storage.SleepBody(i);
		}
	}

	// Union by lowest slot keeps the parent tree deterministic; path compression
	// keeps the near-linear cost in practice.
	private void UnionSleep(int indexA, int indexB)
	{
		int rootA = FindSleepRoot(indexA);
		int rootB = FindSleepRoot(indexB);
		if (rootA == rootB)
			return;
		if (rootA < rootB)
			sleepParents[rootB] = rootA;
		else
			sleepParents[rootA] = rootB;
	}

	private int FindSleepRoot(int index)
	{
		int root = index;
		while (sleepParents[root] != root)
			root = sleepParents[root];

		int current = index;
		while (sleepParents[current] != current)
		{
			int next = sleepParents[current];
			sleepParents[current] = root;
			current = next;
		}
		return root;
	}

	private bool IsAwakeDynamic(int index)
	{
		return storage.active[index]
			&& !storage.flags[index].HasFlag(.IsStatic)
			&& storage.motions[index] != .Kinematic
			&& !storage.flags[index].HasFlag(.IsSleeping);
	}

	// A jointed body wakes its sleeping partner, iterating to a fixed point so a
	// whole chain wakes from one end. Bounded by the joint count.
	private void WakeJointPartners()
	{
		if (joints.metas.Count == 0)
			return;

		bool changed = true;
		int passes = 0;
		while (changed && passes <= joints.metas.Count)
		{
			changed = false;
			for (int jointIndex = 0; jointIndex < joints.metas.Count; jointIndex++)
			{
				JointMeta meta = joints.metas[jointIndex];
				if (!meta.active || !meta.flags.HasFlag(.Enabled))
					continue;
				if (!meta.bodyB.IsValid)
					continue;

				int indexA;
				int indexB;
				if (!storage.TryGetIndex(meta.bodyA, out indexA))
					continue;
				if (!storage.TryGetIndex(meta.bodyB, out indexB))
					continue;

				if (IsAwakeDynamic(indexA) && storage.IsSleeping(indexB))
				{
					storage.WakeBody(indexB);
					changed = true;
				}
				else if (IsAwakeDynamic(indexB) && storage.IsSleeping(indexA))
				{
					storage.WakeBody(indexA);
					changed = true;
				}
			}
			passes++;
		}
	}

	// Contacts first (pair-key order), then active joint blocks (type/index
	// order). This is the deterministic assembly order Section 1.3 requires.
	private void BuildColoringItems()
	{
		coloringItems.Clear();

		for (int manifoldIndex = 0; manifoldIndex < stepManifolds.Count; manifoldIndex++)
		{
			ContactManifold manifold = stepManifolds[manifoldIndex];
			int indexA;
			int indexB;
			if (!storage.TryGetIndex(manifold.bodyA, out indexA))
				indexA = -1;
			if (!storage.TryGetIndex(manifold.bodyB, out indexB))
				indexB = -1;

			ConstraintItem item = .();
			item.indexA = indexA;
			item.indexB = indexB;
			item.indexC = -1;
			item.indexD = -1;
			item.payload = manifoldIndex;
			item.kind = .Contact;
			coloringItems.Add(item);
		}

		for (int jointIndex = 0; jointIndex < joints.metas.Count; jointIndex++)
		{
			if (jointSolver.GetRowCount(jointIndex) <= 0)
				continue;

			// The joint's first row carries every body the block can write. For a
			// Gear joint that is up to four slots (its row couples two referenced
			// joints), so the whole geared set is colored as one unit.
			int indexA;
			int indexB;
			int indexC;
			int indexD;
			if (!jointSolver.TryGetRowBodySlots(jointIndex, out indexA, out indexB, out indexC, out indexD))
				continue;

			ConstraintItem item = .();
			item.indexA = indexA;
			item.indexB = indexB;
			item.indexC = indexC;
			item.indexD = indexD;
			item.payload = jointIndex;
			item.kind = .Joint;
			coloringItems.Add(item);
		}
	}

	// Break events were sorted by JointId in the publish phase, so the destroy
	// commands enter the queue in a deterministic order for tickCount + 1.
	private void EnqueueJointBreaks()
	{
		if (jointEvents.breakEvents.Count == 0)
			return;

		jointEvents.SortByJointId();
		totalJointBreakCount += jointEvents.breakEvents.Count;
		for (int i = 0; i < jointEvents.breakEvents.Count; i++)
		{
			ref JointBreakEvent event = ref jointEvents.breakEvents[i];
			int index = (int)event.joint.index;
			JointMeta meta = joints.metas[index];
			event.jointToken = joints.tokens[index];
			int bodyIndex;
			if (storage.TryGetIndex(meta.bodyA, out bodyIndex))
				event.tokenA = storage.tokens[bodyIndex];
			if (storage.TryGetIndex(meta.bodyB, out bodyIndex))
				event.tokenB = storage.tokens[bodyIndex];
			QueueJointBreak(event.joint, tickCount + 1);
		}
	}

	private void WakeJointBodies(JointId id)
	{
		int index;
		if (!joints.TryGetMeta(id, out index))
			return;

		JointMeta meta = joints.metas[index];
		int bodyIndex;
		if (storage.TryGetIndex(meta.bodyA, out bodyIndex))
			storage.WakeBody(bodyIndex);
		if (meta.bodyB.IsValid && storage.TryGetIndex(meta.bodyB, out bodyIndex))
			storage.WakeBody(bodyIndex);
	}

	private static void SolveVelocityBlockBody(void* rawContext, int32 blockIndex)
	{
		StepContext* context = (StepContext*)rawContext;
		context.solver.SolveVelocityBlockAt(context.storage, blockIndex);
	}

	private static void SolvePositionBlockBody(void* rawContext, int32 blockIndex)
	{
		StepContext* context = (StepContext*)rawContext;
		context.solver.SolvePositionBlockAt(context.storage, blockIndex);
	}

	private void RecordSensorEvent(ContactManifold manifold)
	{
		int indexA;
		int indexB;
		bool sensorA = storage.TryGetIndex(manifold.bodyA, out indexA) && shapes.metas[manifold.shapeA].isSensor;
		bool sensorB = storage.TryGetIndex(manifold.bodyB, out indexB) && shapes.metas[manifold.shapeB].isSensor;

		BodyId sensorBody = manifold.bodyA;
		BodyId otherBody = manifold.bodyB;
		if (!sensorA && sensorB)
		{
			sensorBody = manifold.bodyB;
			otherBody = manifold.bodyA;
		}

		eventBuffer.AddSensor(manifold, sensorBody, otherBody);
		RecordContacts(manifold);
	}

	// Replaces the warm-start cache with this tick's solved manifolds and fills the
	// flat snapshot mirror. Both structures are cleared and refilled without
	// allocating once their capacity has grown to the scene's contact count.
	private void PublishManifoldCache()
	{
		manifoldCache.Clear();
		warmStartImpulses.Clear();

		for (int i = 0; i < stepManifolds.Count; i++)
		{
			var manifold = ref stepManifolds[i];
			if (manifold.IsUntouched)
				continue;
			SetCacheEntry(ContactManifold.ComputeCacheKey(manifold.pairKey, manifold.subKey), manifold);

			for (int pointIndex = 0; pointIndex < manifold.pointCount; pointIndex++)
			{
				var point = ref manifold.points[pointIndex];
				warmStartImpulses.Add(.(
					manifold.pairKey,
					manifold.subKey,
					point.featureId,
					point.position,
					point.normalImpulse,
					point.tangentImpulse));
			}
		}
	}

	private void SetCacheEntry(uint64 key, ContactManifold manifold)
	{
		uint64* existingKey;
		ContactManifold* existingValue;
		if (manifoldCache.TryGetRef(key, out existingKey, out existingValue))
		{
			*existingValue = manifold;
			return;
		}

		manifoldCache.Add(key, manifold);
	}

	// Snapshot restore path: rebuilds manifoldCache from the restored flat impulse
	// list. Points of one manifold arrive consecutively because PublishManifoldCache
	// emits them in manifold order.
	private void RebuildManifoldCache()
	{
		manifoldCache.Clear();

		bool hasCurrent = false;
		uint64 currentKey = 0;
		ContactManifold current = .();

		for (int i = 0; i < warmStartImpulses.Count; i++)
		{
			var impulse = warmStartImpulses[i];
			uint64 key = ContactManifold.ComputeCacheKey(impulse.pairKey, impulse.subKey);

			if (!hasCurrent || key != currentKey)
			{
				if (hasCurrent)
					SetCacheEntry(currentKey, current);

				current = .();
				current.pairKey = impulse.pairKey;
				current.subKey = impulse.subKey;
				currentKey = key;
				hasCurrent = true;
			}

			if (current.pointCount >= ContactManifold.MaxPoints)
				continue;

			ContactPoint point = .();
			point.featureId = impulse.featureId;
			point.position = impulse.position;
			point.normalImpulse = impulse.normalImpulse;
			point.tangentImpulse = impulse.tangentImpulse;
			current.points[current.pointCount] = point;
			current.pointCount++;
		}

		if (hasCurrent)
			SetCacheEntry(currentKey, current);
	}

	// Local mutations keep the classic "set then read" behavior: the command is
	// tagged with the current tick and applied immediately outside a step.
	// Deterministic callers use QueueCommand with explicit (targetTick, sequenceId).
	private void QueueLocal(PhysicsCommand command)
	{
		var queued = command;
		queued.targetTick = tickCount;
		queued.sequenceId = commands.NextSequenceId();
		commands.Enqueue(queued);
		ApplyPendingCommands(tickCount);
	}

	private void ApplyPendingCommands(uint64 tick)
	{
		var due = commands.ExtractDue(tick);
		for (int i = 0; i < due.Count; i++)
			ApplyCommand(due[i]);
	}

	private void ApplyCommand(PhysicsCommand command)
	{
		switch (command.type)
		{
		case .SetPosition:
			storage.SetPosition(command.body, command.vector);
			queryTreeStale = true;
		case .SetRotation:
			storage.SetRotation(command.body, command.scalar);
			queryTreeStale = true;
		case .SetPose:
			if (command.boolValue)
				TeleportCarrying(command.body, command.vector, command.scalar);
			else
				TeleportBody(command.body, command.vector, command.scalar);
		case .SetVelocity:
			storage.SetVelocity(command.body, command.vector);
		case .SetAngularVelocity:
			storage.SetAngularVelocity(command.body, command.scalar);
		case .SetMass:
			storage.SetMass(command.body, command.scalar);
		case .SetMassProperties:
			storage.SetMassProperties(command.body, command.scalar, command.vector, command.scalar2);
		case .SetCentreOfMass:
			storage.SetCentreOfMass(command.body, command.vector);
		case .SetAdditionalMass:
			storage.SetAdditionalMass(command.body, command.scalar);
		case .SetSpeedLimits:
			storage.SetSpeedLimits(command.body, command.scalar, command.scalar2);
		case .SetPositionLocks:
			storage.SetPositionLocks(command.body, command.scalar != 0.0f, command.scalar2 != 0.0f);
		case .SetMassFromDensity:
			storage.SetMassFromDensity(command.body);
		case .SetShapeDensity:
			storage.SetShapeDensity(command.shape, command.scalar);
		case .SetGravityScale:
			storage.SetGravityScale(command.body, command.scalar);
		case .SetStatic:
			storage.SetStatic(command.body, command.boolValue);
			joints.RetireWithoutDynamic(command.body);
		case .SetMotion:
			storage.SetMotion(command.body, (BodyMotion)(int)command.scalar);
			joints.RetireWithoutDynamic(command.body);
		case .SetKinematicTarget:
			storage.SetKinematicTarget(command.body, command.vector, command.scalar, (int32)command.scalar2 + 1);
		case .SetStepTarget:
			storage.SetStepTarget(command.body, command.vector, command.scalar);
		case .SetFreezeRotation:
			storage.SetFreezeRotation(command.body, command.boolValue);
		case .SetLinearDamping:
			storage.SetLinearDamping(command.body, command.scalar);
		case .SetAngularDamping:
			storage.SetAngularDamping(command.body, command.scalar);
		case .ApplyForce:
			storage.ApplyForce(command.body, command.vector);
		case .ApplyTorque:
			storage.ApplyTorque(command.body, command.scalar);
		case .ApplyForceAtPoint:
			storage.ApplyForceAtPoint(command.body, command.vector, command.point);
		case .ApplyImpulse:
			storage.ApplyImpulse(command.body, command.vector);
		case .ApplyImpulseAtPoint:
			storage.ApplyImpulseAtPoint(command.body, command.vector, command.point);
		case .ApplyAngularImpulse:
			storage.ApplyAngularImpulse(command.body, command.scalar);
		case .ClearForces:
			storage.ClearForces(command.body);
		case .WakeBody:
			storage.WakeBody(command.body);
		case .SleepBody:
			SleepBodyIsland(command.body);
		case .SetAllowSleep:
			storage.SetAllowSleep(command.body, command.scalar != 0.0f);
		case .SetSleepThresholds:
			storage.SetSleepThresholds(command.body, command.scalar, command.scalar2, command.vector.x);
		case .DestroyBody:
			joints.DestroyJointsOfBody(command.body);
			storage.Destroy(command.body);
		case .RemoveShape:
			storage.RemoveShape(command.shape);
		case .CreateJoint:
			joints.ApplyCreateJoint(command.joint, command.jointDef);
		case .CreateRevoluteJoint:
			joints.ApplyCreateRevoluteJoint(command.joint, command.revoluteDef);
		case .CreatePrismaticJoint:
			joints.ApplyCreatePrismaticJoint(command.joint, command.prismaticDef);
		case .CreateWheelJoint:
			joints.ApplyCreateWheelJoint(command.joint, command.wheelDef);
		case .CreateWeldJoint:
			joints.ApplyCreateWeldJoint(command.joint, command.weldDef);
		case .CreateFrictionJoint:
			joints.ApplyCreateFrictionJoint(command.joint, command.frictionDef);
		case .CreateMotorJoint:
			joints.ApplyCreateMotorJoint(command.joint, command.motorDef);
		case .CreatePulleyJoint:
			joints.ApplyCreatePulleyJoint(command.joint, command.pulleyDef);
		case .CreateGearJoint:
			joints.ApplyCreateGearJoint(command.joint, command.gearDef);
		case .CreateGrooveJoint:
			joints.ApplyCreateGrooveJoint(command.joint, command.grooveDef);
		case .CreateRatchetJoint:
			joints.ApplyCreateRatchetJoint(command.joint, command.ratchetDef);
		case .CreateGenericJoint:
			joints.ApplyCreateGenericJoint(command.joint, command.genericDef);
		case .CreateMouseJoint:
			joints.ApplyCreateMouseJoint(command.joint, command.mouseDef);
		case .CreateDampedRotarySpring:
			joints.ApplyCreateAuxJoint(command.joint, command.auxDef);
		case .CreateRotaryLimit:
			joints.ApplyCreateAuxJoint(command.joint, command.auxDef);
		case .CreateSimpleMotor:
			joints.ApplyCreateAuxJoint(command.joint, command.auxDef);
		case .DestroyJoint:
			WakeJointBodies(command.joint);
			joints.Destroy(command.joint);
		case .SetJointAnchors, .SetJointAxis, .SetJointFrames:
			ApplyJointEdit(command);
		case .SetJointEnabled:
			WakeJointBodies(command.joint);
			joints.SetEnabled(command.joint, command.boolValue);
		case .SetJointBreakThresholds:
			joints.SetBreakThresholds(command.joint, command.scalar, command.scalar2);
		case .ConfigureJoint:
			// Revalidated here: queued (networked) commands skip ConfigureJoint().
			if (ValidateJointControls(command.joint, command.jointControls) == .None)
			{
				WakeJointBodies(command.joint);
				joints.Configure(command.joint, command.jointControls);
			}
		case .SetJointMotor:
			WakeJointBodies(command.joint);
			joints.SetMotor(command.joint, command.boolValue, command.scalar, command.scalar2);
		case .SetJointLimits:
			WakeJointBodies(command.joint);
			joints.SetLimits(command.joint, command.boolValue, command.scalar, command.scalar2);
		case .SetJointSuspension:
			WakeJointBodies(command.joint);
			joints.SetSuspension(command.joint, command.scalar, command.scalar2);
		case .SetJointWeldSoftness:
			WakeJointBodies(command.joint);
			joints.SetWeldSoftness(command.joint, command.scalar, command.scalar2);
		case .SetJointFrictionLimits:
			WakeJointBodies(command.joint);
			joints.SetFrictionLimits(command.joint, command.scalar, command.scalar2);
		case .SetJointMotorTarget:
			WakeJointBodies(command.joint);
			joints.SetMotorJointTarget(command.joint, command.vector, command.scalar, command.scalar2);
		case .SetJointMotorLimits:
			WakeJointBodies(command.joint);
			joints.SetMotorJointLimits(command.joint, command.scalar, command.scalar2);
		case .SetJointTarget:
			WakeJointBodies(command.joint);
			joints.SetTarget(command.joint, command.vector);
		case .WakeJoint:
			WakeJointBodies(command.joint);
		default:
			break;
		}
	}

	public ~this()
	{
		Stop();

		// The outer list only deletes its own storage; the per-slice lists are
		// owned here.
		for (int i = 0; i < workerManifolds.Count; i++)
			delete workerManifolds[i];
		workerManifolds.Clear();
	}
}


// ---------------------------------------------------------------------------
// src/Queries/ContactData.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

// Per-point contact data and contact force events of the last step. Both are
// derived output: never hashed or snapshotted, cleared by RestoreSnapshot, and
// (like contact events) silent for pairs with no awake body.
extension PhysicsWorld
{
	// Writes the first output.Length contacts and returns the total.
	public int Contacts(Span<Contact2D> output, bool includeSensors = false)
	{
		using (syncMonitor.Enter())
		{
			int total = 0;
			for (let contact in eventBuffer.contacts)
			{
				if (contact.isSensor && !includeSensors)
					continue;
				if (total < output.Length)
					output[total] = contact;
				total++;
			}
			return total;
		}
	}

	// Writes the first output.Length events and returns the total.
	public int ContactForceEvents(Span<ContactForceEvent> output)
	{
		using (syncMonitor.Enter())
		{
			for (int i = 0; i < Math.Min(eventBuffer.forceEvents.Count, output.Length); i++)
				output[i] = eventBuffer.forceEvents[i];
			return eventBuffer.forceEvents.Count;
		}
	}

	// A pair is reported when either collider opts in and the pair's total normal
	// force exceeds the lowest threshold among the colliders that opted in.
	public bool SetShapeContactEvents(ShapeId shapeId, bool reportContacts, float forceThreshold = 0.0f)
	{
		using (syncMonitor.Enter())
		{
			int metaIndex;
			if (!shapes.TryGetMeta(shapeId, out metaIndex) || !(forceThreshold >= 0.0f && forceThreshold < float.MaxValue))
				return false;
			shapes.metas[metaIndex].reportContacts = reportContacts;
			shapes.metas[metaIndex].forceThreshold = forceThreshold;
			return true;
		}
	}

	private void RecordContacts(ContactManifold manifold)
	{
		int indexA;
		int indexB;
		if (!storage.TryGetIndex(manifold.bodyA, out indexA))
			return;
		if (!storage.TryGetIndex(manifold.bodyB, out indexB))
			return;

		bool swap = storage.tokens[indexA] > storage.tokens[indexB];
		int first = swap ? indexB : indexA;
		int second = swap ? indexA : indexB;

		Contact2D contact = .();
		contact.bodyA = storage.tokens[first];
		contact.bodyB = storage.tokens[second];
		contact.colliderA = (int32)shapes.metas[swap ? manifold.shapeB : manifold.shapeA].colliderIndex;
		contact.colliderB = (int32)shapes.metas[swap ? manifold.shapeA : manifold.shapeB].colliderIndex;
		contact.normal = swap ? -manifold.normal : manifold.normal;
		contact.isSensor = manifold.isSensor;

		for (int i = 0; i < manifold.pointCount; i++)
		{
			ContactPoint point = manifold.points[i];
			contact.point = point.position;
			// The tangent flips with the normal, so the scalars survive a swap.
			// Solver impulses are per substep.
			contact.normalImpulse = point.normalImpulse * solverTunables.subSteps;
			contact.tangentImpulse = point.tangentImpulse * solverTunables.subSteps;
			contact.relativeVelocity = VelocityAt(first, point.position) - VelocityAt(second, point.position);
			eventBuffer.contacts.Add(contact);
		}
	}

	private Vector2D VelocityAt(int index, Vector2D point)
	{
		return storage.velocities[index] + Vector2D.Cross(storage.angularVelocities[index], point - storage.positions[index]);
	}

	// Called after impulses are published into stepManifolds.
	private void RecordSolidContacts(float deltaTime)
	{
		for (int i = 0; i < stepManifolds.Count; i++)
		{
			if (!stepManifolds[i].IsUntouched)
				RecordContacts(stepManifolds[i]);
		}

		if (deltaTime <= 0.0f)
			return;

		// A chain's segment manifolds are consecutive and make one event.
		int start = 0;
		while (start < stepManifolds.Count)
		{
			ContactManifold head = stepManifolds[start];
			float impulseSum = 0.0f;
			float impulseMax = 0.0f;
			Vector2D total = .Zero;
			Vector2D maxDirection = .Zero;
			int end = start;
			for (; end < stepManifolds.Count; end++)
			{
				ContactManifold manifold = stepManifolds[end];
				if (manifold.shapeA != head.shapeA || manifold.shapeB != head.shapeB)
					break;
				for (int i = 0; i < manifold.pointCount; i++)
				{
					float impulse = manifold.points[i].normalImpulse * solverTunables.subSteps;
					total += manifold.normal * impulse;
					impulseSum += impulse;
					if (impulse > impulseMax)
					{
						impulseMax = impulse;
						maxDirection = manifold.normal;
					}
				}
			}
			start = end;

			ShapeMeta metaA = shapes.metas[head.shapeA];
			ShapeMeta metaB = shapes.metas[head.shapeB];
			if (!metaA.reportContacts && !metaB.reportContacts)
				continue;
			float threshold = float.MaxValue;
			if (metaA.reportContacts)
				threshold = metaA.forceThreshold;
			if (metaB.reportContacts)
				threshold = Math.Min(threshold, metaB.forceThreshold);
			if (head.IsUntouched && impulseSum == 0.0f)
				continue;
			if (impulseSum / deltaTime <= threshold)
				continue;

			int indexA;
			int indexB;
			if (!storage.TryGetIndex(head.bodyA, out indexA))
				continue;
			if (!storage.TryGetIndex(head.bodyB, out indexB))
				continue;
			bool swap = storage.tokens[indexA] > storage.tokens[indexB];
			float sign = swap ? -1.0f : 1.0f;

			ContactForceEvent event = .();
			event.bodyA = storage.tokens[swap ? indexB : indexA];
			event.bodyB = storage.tokens[swap ? indexA : indexB];
			event.colliderA = (int32)(swap ? metaB : metaA).colliderIndex;
			event.colliderB = (int32)(swap ? metaA : metaB).colliderIndex;
			event.totalForce = total * (sign / deltaTime);
			event.totalForceMagnitude = impulseSum / deltaTime;
			event.maxForceMagnitude = impulseMax / deltaTime;
			event.maxForceDirection = maxDirection * sign;
			eventBuffer.forceEvents.Add(event);
		}
	}
}


// ---------------------------------------------------------------------------
// src/Queries/ContactGeometry.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

// Speculative contacts and internal-edge removal (see SolverSettings). Both
// build contacts by clipping one convex core against a face of another.
// shortcut: Step only; RefreshContacts, probes and CCD sweeps still see raw geometry.
extension PhysicsWorld
{
	// (mover slot << 32 | static slot) of this tick's candidate pairs, ascending.
	private List<uint64> staticNeighbors = new .() ~ delete _;

	private static Vector2D FaceNormal(ref ConvexProxy proxy, int face)
	{
		Vector2D start = proxy.points[face];
		Vector2D normal = (proxy.points[(face + 1) % proxy.count] - start).Perp.Normalized;
		Vector2D centre = .Zero;
		for (int i = 0; i < proxy.count; i++)
			centre += proxy.points[i];
		centre *= 1.0f / proxy.count;
		return Vector2D.Dot(normal, start - centre) < 0.0f ? -normal : normal;
	}

	// Writes the points of mover that lie within maxSeparation of the face.
	private static void ClipToFace(ref ConvexProxy reference, int face, Vector2D normal, ref ConvexProxy mover,
		float maxSeparation, Vector2D origin, ref ContactManifold manifold)
	{
		manifold.pointCount = 0;
		Vector2D start = reference.points[face];
		Vector2D edge = reference.points[(face + 1) % reference.count] - start;
		float length = edge.Length;
		if (!(length > 0.0f))
			return;
		Vector2D tangent = edge * (1.0f / length);

		// Incident edge: the deepest point and its deeper neighbour.
		int deepest = mover.Support(-normal);
		Vector2D p0 = mover.points[deepest];
		Vector2D p1 = p0;
		if (mover.count == 2)
			p1 = mover.points[1 - deepest];
		else if (mover.count > 2)
		{
			Vector2D previous = mover.points[(deepest + mover.count - 1) % mover.count];
			Vector2D next = mover.points[(deepest + 1) % mover.count];
			p1 = Vector2D.Dot(previous, normal) < Vector2D.Dot(next, normal) ? previous : next;
		}
		p0 -= normal * mover.radius;
		p1 -= normal * mover.radius;
		if (Vector2D.Dot(p0, tangent) > Vector2D.Dot(p1, tangent))
			Swap!(p0, p1);

		float low = Vector2D.Dot(start, tangent);
		float high = low + length;
		float t0 = Vector2D.Dot(p0, tangent);
		float t1 = Vector2D.Dot(p1, tangent);
		if (t1 < low || t0 > high)
			return;
		Vector2D delta = p1 - p0;
		Vector2D first = t0 < low ? p0 + delta * ((low - t0) / (t1 - t0)) : p0;
		Vector2D second = t1 > high ? p0 + delta * ((high - t0) / (t1 - t0)) : p1;

		int count = (second - first).LengthSquared > 0.000001f ? 2 : 1;
		for (int i = 0; i < count; i++)
		{
			Vector2D point = i == 0 ? first : second;
			float separation = Vector2D.Dot(point - start, normal) - reference.radius;
			if (separation <= maxSeparation)
				manifold.AddPoint(point + origin, -separation, 0x7E000000 | (uint32)(face << 4) | (uint32)i);
		}
	}

	// Keeps the face of reference that separates it furthest from mover.
	private static void BestFace(ref ConvexProxy reference, ref ConvexProxy mover, ref int best, ref float bestSeparation, uint64 skip = 0)
	{
		if (reference.count < 3)
			return;
		for (int face = 0; face < reference.count; face++)
		{
			if ((skip & (1UL << face)) != 0)
				continue;
			Vector2D normal = FaceNormal(ref reference, face);
			float separation = Vector2D.Dot(mover.points[mover.Support(-normal)] - reference.points[face], normal) - mover.radius - reference.radius;
			if (separation > bestSeparation)
			{
				best = face;
				bestSeparation = separation;
			}
		}
	}

	// Appends contacts for the shape pairs of two bodies that are separated by at
	// most margin. manifolds[first..] are the pair's overlapping manifolds.
	// shortcut: segment and chain colliders get no speculative contacts.
	private void AddSpeculative(int indexA, int indexB, float margin, List<ContactManifold> manifolds, int first)
	{
		int end = manifolds.Count;
		for (int shapeA = shapes.GetFirstShapeIndex(indexA); shapeA >= 0; shapeA = shapes.GetNextShapeIndex(shapeA))
		{
			shapeLoop: for (int shapeB = shapes.GetFirstShapeIndex(indexB); shapeB >= 0; shapeB = shapes.GetNextShapeIndex(shapeB))
			{
				var metaA = ref shapes.metas[shapeA];
				var metaB = ref shapes.metas[shapeB];
				if (metaA.isSensor || metaB.isSensor || metaA.type == .Chain || metaB.type == .Chain
					|| metaA.type == .Segment || metaB.type == .Segment
					|| !metaA.filter.Normalized.ShouldCollide(metaB.filter.Normalized))
					continue;
				for (int i = first; i < end; i++)
				{
					ContactManifold existing = manifolds[i];
					if ((existing.shapeA == shapeA && existing.shapeB == shapeB) || (existing.shapeA == shapeB && existing.shapeB == shapeA))
						continue shapeLoop;
				}

				Vector2D origin = storage.positions[indexA];
				ConvexProxy proxyA = default;
				ConvexProxy proxyB = default;
				Vector2D front;
				BuildShapeProxy(shapeA, 0, origin, ref proxyA, out front);
				BuildShapeProxy(shapeB, 0, origin, ref proxyB, out front);
				ProxyDistance gap = ConvexDistance.Compute(&proxyA, .Zero, &proxyB);
				if (!(gap.distance > 0.0f && gap.distance <= margin))
					continue;

				// Face contacts keep two points; the GJK normal is noise at tiny gaps.
				ContactManifold manifold = .();
				int faceA = -1;
				int faceB = -1;
				float separationA = -float.MaxValue;
				float separationB = -float.MaxValue;
				BestFace(ref proxyA, ref proxyB, ref faceA, ref separationA);
				BestFace(ref proxyB, ref proxyA, ref faceB, ref separationB);
				if (faceB >= 0 && separationB >= separationA)
				{
					manifold.normal = FaceNormal(ref proxyB, faceB);
					ClipToFace(ref proxyB, faceB, manifold.normal, ref proxyA, margin, origin, ref manifold);
				}
				else if (faceA >= 0)
				{
					Vector2D outward = FaceNormal(ref proxyA, faceA);
					manifold.normal = -outward;
					ClipToFace(ref proxyA, faceA, outward, ref proxyB, margin, origin, ref manifold);
				}
				if (manifold.pointCount == 0)
				{
					manifold.normal = gap.normal;
					manifold.AddPoint((gap.pointA + gap.pointB) * 0.5f + origin, -gap.distance, 0x7F000000);
				}
				CollisionDetector.StampPair(storage, storage.GetId(indexA), storage.GetId(indexB), shapeA, shapeB, ref manifold);
				manifolds.Add(manifold);
			}
		}
	}

	private void CollectStaticNeighbors()
	{
		staticNeighbors.Clear();
		for (uint64 pairKey in ActivePairs)
		{
			int low = BroadphaseSAP.PairLowIndex(pairKey);
			int high = BroadphaseSAP.PairHighIndex(pairKey);
			bool lowStatic = storage.flags[low].HasFlag(.IsStatic);
			if (lowStatic == storage.flags[high].HasFlag(.IsStatic))
				continue;
			staticNeighbors.Add(((uint64)(lowStatic ? high : low) << 32) | (uint64)(lowStatic ? low : high));
		}
		BroadphaseTree.HeapSort<uint64>(staticNeighbors);
	}

	// Is point inside another solid static box / polygon near the mover?
	// shortcut: a face counts as covered when its midpoint is, so half-offset tiles keep their seams.
	private bool IsCovered(int mover, int tileShape, Vector2D point)
	{
		uint64 key = (uint64)mover << 32;
		int low = 0;
		int high = staticNeighbors.Count;
		while (low < high)
		{
			int middle = (low + high) / 2;
			if (staticNeighbors[middle] < key)
				low = middle + 1;
			else
				high = middle;
		}

		ConvexProxy proxy = default;
		for (int i = low; i < staticNeighbors.Count && (staticNeighbors[i] >> 32) == (uint64)mover; i++)
		{
			int body = (int)(staticNeighbors[i] & 0xFFFFFFFF);
			for (int shape = shapes.GetFirstShapeIndex(body); shape >= 0; shape = shapes.GetNextShapeIndex(shape))
			{
				var meta = ref shapes.metas[shape];
				if (shape == tileShape || meta.isSensor || (meta.type != .Box && meta.type != .Polygon))
					continue;
				Vector2D front;
				BuildShapeProxy(shape, 0, point, ref proxy, out front);
				bool inside = true;
				for (int face = 0; face < proxy.count && inside; face++)
					inside = Vector2D.Dot(FaceNormal(ref proxy, face), -proxy.points[face]) <= proxy.radius;
				if (inside)
					return true;
			}
		}
		return false;
	}

	// A contact against a static tile whose normal leans into a covered face is
	// rebuilt against the best exposed face. False when nothing is left of it.
	private bool RemoveInternalEdge(ref ContactManifold manifold)
	{
		int indexA;
		int indexB;
		if (!storage.TryGetIndex(manifold.bodyA, out indexA))
			return true;
		if (!storage.TryGetIndex(manifold.bodyB, out indexB))
			return true;
		bool tileIsB = storage.flags[indexB].HasFlag(.IsStatic);
		if (!tileIsB && !storage.flags[indexA].HasFlag(.IsStatic))
			return true;
		int tile = tileIsB ? manifold.shapeB : manifold.shapeA;
		int other = tileIsB ? manifold.shapeA : manifold.shapeB;
		int mover = tileIsB ? indexA : indexB;
		ShapeMeta tileMeta = shapes.metas[tile];
		ShapeMeta otherMeta = shapes.metas[other];
		if ((tileMeta.type != .Box && tileMeta.type != .Polygon) || otherMeta.type == .Chain)
			return true;

		Vector2D normal = tileIsB ? manifold.normal : -manifold.normal;
		Vector2D origin = storage.positions[mover];
		ConvexProxy face = default;
		Vector2D front;
		BuildShapeProxy(tile, 0, origin, ref face, out front);

		uint64 covered = 0;
		bool leansIn = false;
		for (int i = 0; i < face.count; i++)
		{
			Vector2D outward = FaceNormal(ref face, i);
			Vector2D middle = (face.points[i] + face.points[(i + 1) % face.count]) * 0.5f;
			if (!IsCovered(mover, tile, origin + middle + outward * (face.radius + PhysicsSettings.LinearSlop * 2.0f)))
				continue;
			covered |= 1UL << i;
			leansIn |= Vector2D.Dot(outward, normal) > 0.01f;
		}
		if (!leansIn)
			return true;

		ConvexProxy proxy = default;
		BuildShapeProxy(other, 0, origin, ref proxy, out front);
		int best = -1;
		float bestSeparation = -float.MaxValue;
		BestFace(ref face, ref proxy, ref best, ref bestSeparation, covered);
		if (best < 0)
			return false;

		Vector2D exposed = FaceNormal(ref face, best);
		ClipToFace(ref face, best, exposed, ref proxy, solverTunables.speculativeDistance, origin, ref manifold);
		manifold.normal = tileIsB ? exposed : -exposed;
		return manifold.pointCount > 0;
	}
}


// ---------------------------------------------------------------------------
// src/Queries/ContactModification.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

// One solid collider pair as shown to the contact filter. bodyA's token is the
// lower one and normal points from bodyB toward bodyA. Only enabled, friction,
// restitution and tangentSpeed may be changed; they last for this tick only.
public struct ContactModification
{
	public uint32 bodyA;
	public uint32 bodyB;
	public int32 colliderA;
	public int32 colliderB;
	public Vector2D normal;
	public Vector2D point;
	public uint64 tick;

	public bool enabled;
	public float friction;
	public float restitution;
	// Conveyor speed of the pair (the sum of both colliders' surface speeds).
	public float tangentSpeed;
}

// Pre-solve hook. DETERMINISM-SENSITIVE: it must be pure, deciding from its
// argument and from captured data that every peer and every replay of that tick
// holds identically (it is not snapshotted or hashed). It runs serially, may run
// more than once per pair and tick (continuous sweep, RefreshContacts), and
// must not call back into the world or allocate.
public delegate void ContactFilterFunc(ref ContactModification modification);

// Contact modification: one-way colliders, conveyor surfaces and the filter.
// A rejected contact gets no impulse, contact event or Contacts entry; pair
// events and the geometric queries still see the overlap. Pairs with no awake
// body are not examined, so wake sleepers when the filter's captured data changes.
extension PhysicsWorld
{
	// A new one-way contact may be this deep, plus one tick of approach.
	private const float OneWaySlop = PhysicsSettings.LinearSlop * 4.0f;
	// Separating faster than this (m/s) is not an approach.
	private const float OneWaySeparatingSpeed = 0.01f;

	private ContactFilterFunc contactFilter;

	// The caller keeps ownership of the delegate; null removes it.
	public void SetContactFilter(ContactFilterFunc filter)
	{
		using (syncMonitor.Enter())
			contactFilter = filter;
	}

	// direction (collider frame) is the solid face: the other body collides only
	// while the contact normal toward it is within arc radians of it. Contacts
	// from any other side are ignored. A zero direction turns one-way off.
	public bool SetShapeOneWay(ShapeId shapeId, Vector2D direction, float arc = PhysicsMath.Pi * 0.25f)
	{
		using (syncMonitor.Enter())
		{
			int metaIndex;
			if (!shapes.TryGetMeta(shapeId, out metaIndex) || !(arc >= 0.0f && arc <= PhysicsMath.Pi)
				|| !(direction.LengthSquared < float.MaxValue))
				return false;
			var meta = ref shapes.metas[metaIndex];
			meta.oneWayDirection = direction == .Zero ? .Zero : direction.Normalized;
			meta.oneWayCos = direction == .Zero ? 0.0f : PhysicsMath.Cos(arc);
			WakeAround(meta.bodyIndex);
			return true;
		}
	}

	// World-space solid direction and cosine of the accepted arc. False when the
	// shape is stale or not one-way.
	public bool TryGetShapeOneWay(ShapeId shapeId, out Vector2D direction, out float arcCos)
	{
		direction = .Zero;
		arcCos = 0.0f;
		using (syncMonitor.Enter())
		{
			int metaIndex;
			if (!shapes.TryGetMeta(shapeId, out metaIndex) || shapes.metas[metaIndex].oneWayDirection == .Zero)
				return false;
			var meta = ref shapes.metas[metaIndex];
			direction = meta.oneWayDirection.Rotate(meta.localRotation + storage.rotations[meta.bodyIndex]);
			arcCos = meta.oneWayCos;
			return true;
		}
	}

	// Conveyor surface: positive speed runs clockwise around the collider (a top
	// face carries toward +x). It acts only through friction.
	public bool SetShapeSurfaceVelocity(ShapeId shapeId, float speed)
	{
		using (syncMonitor.Enter())
		{
			int metaIndex;
			if (!shapes.TryGetMeta(shapeId, out metaIndex) || !(speed > float.MinValue && speed < float.MaxValue))
				return false;
			shapes.metas[metaIndex].surfaceSpeed = speed;
			WakeAround(shapes.metas[metaIndex].bodyIndex);
			return true;
		}
	}

	// Whatever sleeps on a changed surface has to notice.
	private void WakeAround(int bodyIndex)
	{
		AABB bounds = storage.ComputeAABB(bodyIndex).Expanded(PhysicsSettings.BroadphaseMargin);
		for (int i = 0; i < storage.generations.Count; i++)
		{
			if (storage.active[i] && storage.IsSleeping(i) && storage.ComputeAABB(i).Overlaps(bounds))
				storage.WakeBody(i);
		}
	}

	// Fills the manifold's material values and applies one-way and the filter.
	// False when the contact must be ignored. Serial only.
	private bool ModifyContact(ref ContactManifold manifold, float deltaTime)
	{
		ShapeMeta metaA = shapes.metas[manifold.shapeA];
		ShapeMeta metaB = shapes.metas[manifold.shapeB];
		manifold.friction = CombineRules.Combine(metaA.friction, metaA.frictionCombine, metaB.friction, metaB.frictionCombine);
		manifold.restitution = CombineRules.Combine(metaA.restitution, metaA.restitutionCombine, metaB.restitution, metaB.restitutionCombine);
		manifold.tangentSpeed = metaA.surfaceSpeed + metaB.surfaceSpeed;

		int indexA;
		int indexB;
		if (!storage.TryGetIndex(manifold.bodyA, out indexA))
			return true;
		if (!storage.TryGetIndex(manifold.bodyB, out indexB))
			return true;

		if (!PassesOneWay(metaA, indexA, indexB, -manifold.normal, manifold, deltaTime)
			|| !PassesOneWay(metaB, indexB, indexA, manifold.normal, manifold, deltaTime))
			return false;

		if (contactFilter == null)
			return true;

		ContactModification modification = MakeModification(indexA, manifold.shapeA, indexB, manifold.shapeB,
			manifold.normal, manifold.points[0].position);
		modification.friction = manifold.friction;
		modification.restitution = manifold.restitution;
		modification.tangentSpeed = manifold.tangentSpeed;
		contactFilter(ref modification);
		manifold.friction = Math.Max(modification.friction, 0.0f);
		manifold.restitution = Math.Max(modification.restitution, 0.0f);
		manifold.tangentSpeed = modification.tangentSpeed;
		return modification.enabled;
	}

	private ContactModification MakeModification(int indexA, int shapeA, int indexB, int shapeB, Vector2D normal, Vector2D point)
	{
		bool swap = storage.tokens[indexA] > storage.tokens[indexB];
		ContactModification modification = .();
		modification.bodyA = storage.tokens[swap ? indexB : indexA];
		modification.bodyB = storage.tokens[swap ? indexA : indexB];
		modification.colliderA = (int32)shapes.metas[swap ? shapeB : shapeA].colliderIndex;
		modification.colliderB = (int32)shapes.metas[swap ? shapeA : shapeB].colliderIndex;
		modification.normal = swap ? -normal : normal;
		modification.point = point;
		modification.tick = tickCount;
		modification.enabled = true;
		return modification;
	}

	private bool WithinOneWayArc(ShapeMeta platform, float rotation, Vector2D towardOther, out Vector2D direction)
	{
		direction = platform.oneWayDirection.Rotate(platform.localRotation + rotation);
		return Vector2D.Dot(towardOther, direction) >= platform.oneWayCos - 0.0001f;
	}

	// A contact solved last tick (it has warm-start data) only has to stay within
	// the arc. A new one must also be an approach and still shallow, so a body
	// already part way through does not get caught.
	private bool PassesOneWay(ShapeMeta platform, int platformIndex, int otherIndex, Vector2D towardOther,
		ContactManifold manifold, float deltaTime)
	{
		if (platform.oneWayDirection == .Zero)
			return true;

		Vector2D direction;
		if (!WithinOneWayArc(platform, storage.rotations[platformIndex], towardOther, out direction))
			return false;
		if (manifoldCache.ContainsKey(ContactManifold.ComputeCacheKey(manifold.pairKey, manifold.subKey)))
			return true;

		Vector2D point = manifold.points[0].position;
		float closing = Vector2D.Dot(VelocityAt(platformIndex, point) - VelocityAt(otherIndex, point), direction);
		return closing >= -OneWaySeparatingSpeed
			&& manifold.MaxPenetration <= OneWaySlop + Math.Max(closing, 0.0f) * deltaTime;
	}

	// Whether the continuous sweep may cut travel at this impact. A one-way
	// collider only stops motion against its direction that starts outside it;
	// the filter is asked as for a discrete contact.
	private bool SweepStops(int indexA, int shapeA, int partA, int indexB, int shapeB, int partB, float time)
	{
		ShapeMeta metaA = shapes.metas[shapeA];
		ShapeMeta metaB = shapes.metas[shapeB];
		bool oneWayA = metaA.oneWayDirection != .Zero;
		bool oneWayB = metaB.oneWayDirection != .Zero;
		if (!oneWayA && !oneWayB && contactFilter == null)
			return true;

		CcdBody a = ccdBodies[indexA];
		CcdBody b = ccdBodies[indexB];
		ConvexProxy proxyA = default;
		ConvexProxy proxyB = default;
		Vector2D frontA, frontB;
		BuildShapeProxyAt(shapeA, partA, .Zero, a.startRotation, ref proxyA, out frontA);
		BuildShapeProxyAt(shapeB, partB, b.start - a.start, b.startRotation, ref proxyB, out frontB);
		Vector2D relative = a.move - b.move;
		ProxyDistance hit = ConvexDistance.Compute(&proxyA, relative * time, &proxyB);

		// shortcut: a body already resting on a one-way collider is left to the
		// discrete phase, however hard it was just pushed.
		if ((oneWayA || oneWayB) && ConvexDistance.Compute(&proxyA, .Zero, &proxyB).distance <= 0.0f)
			return false;

		Vector2D direction;
		if (oneWayA && (!WithinOneWayArc(metaA, a.startRotation, -hit.normal, out direction) || Vector2D.Dot(relative, direction) <= 0.0f))
			return false;
		if (oneWayB && (!WithinOneWayArc(metaB, b.startRotation, hit.normal, out direction) || Vector2D.Dot(relative, direction) >= 0.0f))
			return false;

		if (contactFilter == null)
			return true;

		// Proxies are relative to A's start; B's motion up to the hit is added back.
		ContactModification modification = MakeModification(indexA, shapeA, indexB, shapeB, hit.normal,
			a.start + hit.pointB + b.move * time);
		modification.friction = CombineRules.Combine(metaA.friction, metaA.frictionCombine, metaB.friction, metaB.frictionCombine);
		modification.restitution = CombineRules.Combine(metaA.restitution, metaA.restitutionCombine, metaB.restitution, metaB.restitutionCombine);
		modification.tangentSpeed = metaA.surfaceSpeed + metaB.surfaceSpeed;
		contactFilter(ref modification);
		return modification.enabled;
	}
}


// ---------------------------------------------------------------------------
// src/Queries/ContactRefresh.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

// Contact queries and refresh between steps, plus the teleport that needs them.
extension PhysicsWorld
{
	// Scratch, reused so none of this allocates once warm.
	private HashSet<uint64> knownContacts = new .() ~ delete _;
	private HashSet<uint64> knownSensors = new .() ~ delete _;
	private List<ContactManifold> probeManifolds = new .() ~ delete _;
	private List<uint32> probeTokens = new .() ~ delete _;

	// Brings query AABBs and the tree up to the current poses now, instead of on
	// the next query. No integration; queued commands and events are untouched.
	public void PrepareQueries()
	{
		using (syncMonitor.Enter())
		{
			queryTreeStale = true;
			SyncQueryTree();
		}
	}

	// Reruns broadphase and narrowphase on the current poses without integrating
	// or solving, appends contact and sensor events for collider pairs the buffers
	// do not hold yet and pair events for transitions (so a second call adds
	// nothing). Only the carried pair state changes among hashed data. False before the first step or while a new body awaits one.
	// As in Step, pairs with no awake body are not reported.
	public bool RefreshContacts()
	{
		using (syncMonitor.Enter())
		{
			if (tickCount == 0 || storage.hasNewBodies)
				return false;

			storage.UpdateAABBs();
			UpdateBroadphase();
			queryTreeStale = true;
			int sliceCount = RunNarrowphase();
			CaptureAwake();
			UpdatePairStates(sliceCount);

			knownContacts.Clear();
			for (let event in eventBuffer.contactEvents)
				knownContacts.Add(ContactManifold.ComputeCacheKey(event.pairKey, event.subKey));
			knownSensors.Clear();
			for (let event in eventBuffer.sensorEvents)
				knownSensors.Add(ContactManifold.ComputeCacheKey(event.pairKey, event.subKey));

			for (int slice = 0; slice < sliceCount; slice++)
			{
				for (var manifold in workerManifolds[slice])
				{
					if (manifold.pointCount <= 0)
						continue;

					uint64 key = ContactManifold.ComputeCacheKey(manifold.pairKey, manifold.subKey);
					if (manifold.isSensor)
					{
						if (knownSensors.Add(key))
							RecordSensorEvent(manifold);
					}
					else if (ModifyContact(ref manifold, fixedDeltaTime) && knownContacts.Add(key))
					{
						eventBuffer.AddContact(manifold);
						RecordContacts(manifold);
					}
				}
			}
			return true;
		}
	}

	// Tokens of the bodies in solid (non-sensor) contact with this one at the
	// current poses, ascending, one per body. Sleeping bodies are included.
	// Writes the first peers.Length and returns the total, or -1 for a stale or
	// foreign token.
	public int ProbeBodyContacts(uint32 body, Span<uint32> peers)
	{
		using (syncMonitor.Enter())
		{
			BodyId id;
			if (!TryGetBodyId(body, out id))
				return -1;

			SyncQueryTree();
			int index = (int)id.index;
			if (storage.colliderTypes[index] == .None || storage.flags[index].HasFlag(.OutOfWorld))
				return 0;

			CollisionFilter filter = storage.GetCollisionFilter(index);
			probeTokens.Clear();
			treeBroadphase.QueryAABB(storage.bodyAABBs[index].Expanded(PhysicsSettings.BroadphaseMargin), queryCandidates);
			for (int other in queryCandidates)
			{
				if (other == index || NeverCollide(storage, index, other)
					|| !filter.ShouldCollide(storage.GetCollisionFilter(other))
					|| joints.SuppressesContact(index, other))
					continue;

				probeManifolds.Clear();
				CollisionDetector.DetectAll(storage, id, storage.GetId(other), probeManifolds);
				for (let manifold in probeManifolds)
				{
					if (manifold.pointCount > 0 && !manifold.isSensor)
					{
						probeTokens.Add(storage.tokens[other]);
						break;
					}
				}
			}

			BroadphaseTree.HeapSort<uint32>(probeTokens);
			for (int i = 0; i < Math.Min(probeTokens.Count, peers.Length); i++)
				peers[i] = probeTokens[i];
			return probeTokens.Count;
		}
	}

	private void TeleportBody(BodyId id, Vector2D position, float rotation)
	{
		int index;
		if (!storage.TryGetIndex(id, out index))
			return;

		// Whatever slept against the old pose must not stay asleep in mid-air.
		AABB old = storage.ComputeAABB(index).Expanded(PhysicsSettings.BroadphaseMargin);
		for (int other = 0; other < storage.generations.Count; other++)
		{
			if (storage.active[other] && storage.IsSleeping(other) && storage.ComputeAABB(other).Overlaps(old))
				storage.WakeBody(other);
		}

		float turn = rotation - storage.rotations[index];
		storage.SetPosition(id, position);
		storage.SetRotation(id, rotation);
		ReanchorJoints(index, turn);
		// A standing target would drag the body straight back.
		if (storage.hasTargets[index])
		{
			storage.targetPositions[index] = position;
			storage.targetRotations[index] = rotation;
			storage.extras[index].targetDelay = 0;
		}
		storage.WakeBody(index);
		storage.bodyAABBs[index] = storage.ComputeAABB(index);
		queryTreeStale = true;

		// Impulses cached at the old pose must not warm-start contacts at the new one.
		int write = 0;
		for (int read = 0; read < warmStartImpulses.Count; read++)
		{
			uint64 pairKey = warmStartImpulses[read].pairKey;
			if (BroadphaseSAP.PairLowIndex(pairKey) != index && BroadphaseSAP.PairHighIndex(pairKey) != index)
				warmStartImpulses[write++] = warmStartImpulses[read];
		}
		if (write < warmStartImpulses.Count)
		{
			warmStartImpulses.Count = write;
			RebuildManifoldCache();
		}
	}
}


// ---------------------------------------------------------------------------
// src/Queries/ContinuousCollision.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

// Continuous collision. Runs once per step after the position solver: each moving
// dynamic body's start-to-end translation is swept (at its start orientation) by
// conservative advancement and cut at the first time of impact, leaving it
// slightly overlapping so the next tick's discrete phase sees the contact.
// Velocities are untouched, so no energy is added; the rest of that tick's travel
// and turn is dropped.
//
// Minimum guarantee:
//  - Always (flag or not): the translation of a dynamic body cannot carry it
//    through a solid collider of a static or kinematic body (one-sided segments
//    and chains: from the front only).
//  - With the flag on either body: the same between two dynamic bodies, judged
//    on their straight-line motions of this tick (one pass: a body cut short by
//    a wall is not re-tested against dynamic bodies).
// Sensors never cut travel (see PairEvents.bf for pass-through events).
// Not covered: step-motion (target driven) bodies as movers, tunnelling
// caused by rotation alone (not swept), and a shape whose centre is already past
// a surface. Motion under half the shape's half-thickness per tick is not swept;
// it cannot carry the centre across.
//
// Serial and in slot order, so it is independent of the worker count.
extension PhysicsWorld
{
	// shortcut: an unconverged sweep stops the body where it got to (safe, but
	// it loses travel); raise this if fast grazing motion looks sticky.
	private const int MaxToiIterations = 32;

	private struct CcdBody
	{
		public Vector2D start;
		public float startRotation;
		public Vector2D move;
		public float toi;
		// Kinematic partner's motion at the impact, ridden for the rest of the tick.
		public Vector2D carry;
		public bool hitStatic;
	}

	private List<CcdBody> ccdBodies = new .() ~ delete _;
	private List<int> ccdCandidates = new .() ~ delete _;

	public bool SetContinuous(BodyId id, bool continuous)
	{
		using (syncMonitor.Enter())
		{
			if (!storage.IsValid(id))
				return false;
			int i = (int)id.index;
			storage.flags[i] = continuous ? (storage.flags[i] | .Continuous) : (BodyFlags)((uint8)storage.flags[i] & ~(uint8)BodyFlags.Continuous);
			return true;
		}
	}

	// False for a stale handle.
	public bool IsContinuous(BodyId id)
	{
		using (syncMonitor.Enter())
			return storage.IsValid(id) && storage.flags[(int)id.index].HasFlag(.Continuous);
	}

	// Poses before position integration; contacts were detected on these.
	private void CaptureContinuousStart(int count)
	{
		ccdBodies.Resize(count);
		for (int i = 0; i < count; i++)
		{
			CcdBody body = default;
			body.start = storage.positions[i];
			body.startRotation = storage.rotations[i];
			body.toi = 1.0f;
			ccdBodies[i] = body;
		}
	}

	private bool IsCcdMover(int index)
	{
		return IsAwakeDynamic(index) && !storage.hasTargets[index]
			&& !storage.flags[index].HasFlag(.OutOfWorld) && storage.colliderTypes[index] != .None;
	}

	private void SolveContinuous()
	{
		int count = ccdBodies.Count;
		float maxKinematicMove = 0.0f;
		float maxDynamicMove = 0.0f;
		bool anyContinuous = false;
		for (int i = 0; i < count; i++)
		{
			if (!storage.active[i])
				continue;
			var body = ref ccdBodies[i];
			body.move = storage.positions[i] - body.start;
			anyContinuous |= storage.flags[i].HasFlag(.Continuous);
			if (storage.motions[i] == .Kinematic)
				maxKinematicMove = Math.Max(maxKinematicMove, body.move.Length);
			else if (storage.motions[i] == .Dynamic)
				maxDynamicMove = Math.Max(maxDynamicMove, body.move.Length);
		}

		float reach = maxKinematicMove + (anyContinuous ? maxDynamicMove : 0.0f);
		bool treeSynced = broadphaseKind == .Tree;
		for (int i = 0; i < count; i++)
		{
			if (!IsCcdMover(i))
				continue;

			float halfWidth = float.MaxValue;
			ConvexProxy proxy = default;
			for (int shape = shapes.GetFirstShapeIndex(i); shape >= 0; shape = shapes.GetNextShapeIndex(shape))
				halfWidth = Math.Min(halfWidth, HalfWidth(shape, ref proxy));

			// Too slow to get past any centre line: the discrete phase handles it.
			if (ccdBodies[i].move.Length + reach <= halfWidth * 0.5f)
				continue;

			// Under SAP the tree is only synced on demand. Bounds are still
			// those of the start poses.
			if (!treeSynced)
			{
				treeBroadphase.Sync(storage);
				treeSynced = true;
			}

			AABB bounds = storage.bodyAABBs[i];
			Vector2D move = ccdBodies[i].move;
			AABB swept = bounds.Combined(.(bounds.min + move, bounds.max + move)).Expanded(reach);
			treeBroadphase.QueryAABB(swept, ccdCandidates);
			for (int other in ccdCandidates)
				SweepBodyPair(i, other);
		}


		for (int i = 0; i < count; i++)
		{
			if (!IsCcdMover(i))
				continue;
			CcdBody body = ccdBodies[i];
			if (body.toi >= 1.0f)
				continue;

			storage.positions[i] = body.start + body.move * body.toi;
			if (!body.hitStatic)
				storage.positions[i] += body.carry * (1.0f - body.toi);
			// Turn only as far as the travel got, to stay near the swept orientation.
			storage.rotations[i] = body.startRotation + (storage.rotations[i] - body.startRotation) * body.toi;
		}

		EmitSweptSensors();
	}

	private void SweepBodyPair(int indexA, int indexB)
	{
		if (indexA == indexB || storage.flags[indexB].HasFlag(.OutOfWorld))
			return;

		bool dynamicB = storage.motions[indexB] == .Dynamic && !storage.flags[indexB].HasFlag(.IsStatic);
		if (dynamicB && !storage.flags[indexA].HasFlag(.Continuous) && !storage.flags[indexB].HasFlag(.Continuous))
			return;
		if (joints.SuppressesContact(indexA, indexB))
			return;

		ConvexProxy extent = default;
		for (int shapeA = shapes.GetFirstShapeIndex(indexA); shapeA >= 0; shapeA = shapes.GetNextShapeIndex(shapeA))
		{
			float halfWidthA = HalfWidth(shapeA, ref extent);

			for (int shapeB = shapes.GetFirstShapeIndex(indexB); shapeB >= 0; shapeB = shapes.GetNextShapeIndex(shapeB))
			{
				if (!shapes.metas[shapeA].filter.Normalized.ShouldCollide(shapes.metas[shapeB].filter.Normalized))
					continue;

				CcdBody a = ccdBodies[indexA];
				CcdBody b = ccdBodies[indexB];
				float thinnest = dynamicB ? Math.Min(halfWidthA, HalfWidth(shapeB, ref extent)) : halfWidthA;
				if ((a.move - b.move).Length <= thinnest * 0.5f)
					continue;

				if (shapes.metas[shapeA].isSensor || shapes.metas[shapeB].isSensor)
				{
					SweepSensorPair(indexA, shapeA, indexB, shapeB, halfWidthA);
					continue;
				}

				for (int partA = 0; partA < PartCount(shapeA); partA++)
				{
					for (int partB = 0; partB < PartCount(shapeB); partB++)
					{
						float time;
						if (!TimeOfImpact(shapeA, partA, a, shapeB, partB, b, halfWidthA, out time)
							|| !SweepStops(indexA, shapeA, partA, indexB, shapeB, partB, time))
							continue;

						if (time < ccdBodies[indexA].toi)
						{
							ccdBodies[indexA].toi = time;
							ccdBodies[indexA].carry = storage.motions[indexB] == .Kinematic ? b.move : .Zero;
						}
						ccdBodies[indexA].hitStatic |= storage.flags[indexB].HasFlag(.IsStatic);
						// Ignored for bodies that are not movers.
						if (dynamicB)
							ccdBodies[indexB].toi = Math.Min(ccdBodies[indexB].toi, time);
					}
				}
			}
		}
	}

	// Smallest half-thickness, never below LinearSlop.
	private float HalfWidth(int shapeIndex, ref ConvexProxy proxy)
	{
		Vector2D front;
		BuildShapeProxyAt(shapeIndex, 0, .Zero, 0.0f, ref proxy, out front);

		float inner = 0.0f;
		if (proxy.count > 2)
		{
			Vector2D centre = Centroid(proxy);
			inner = float.MaxValue;
			for (int i = 0; i < proxy.count; i++)
			{
				Vector2D edge = proxy.points[(i + 1) % proxy.count] - proxy.points[i];
				inner = Math.Min(inner, Math.Abs(Vector2D.Cross(edge.Normalized, centre - proxy.points[i])));
			}
		}
		return Math.Max(inner + proxy.radius, PhysicsSettings.LinearSlop);
	}

	private static Vector2D Centroid(ConvexProxy proxy)
	{
		Vector2D sum = .Zero;
		for (int i = 0; i < proxy.count; i++)
			sum += proxy.points[i];
		return sum / (float)proxy.count;
	}

	// Conservative advancement over t in [0, 1). Impact means the separation fell
	// slightly below zero (or below where it started, for already touching pairs).
	// A pair already overlapping by half of A's thickness sweeps only A's centre
	// point, so it can slide and leave but not cross.
	// shortcut: while that centre keeps approaching, the whole tick's travel is
	// dropped, tangential part included; slide instead if bodies ever look stuck.
	private bool TimeOfImpact(int shapeA, int partA, CcdBody a, int shapeB, int partB, CcdBody b,
		float halfWidth, out float time)
	{
		time = 0.0f;
		Vector2D relative = a.move - b.move;
		ConvexProxy proxyA = default;
		ConvexProxy proxyB = default;
		Vector2D frontA, frontB;
		BuildShapeProxyAt(shapeA, partA, .Zero, a.startRotation, ref proxyA, out frontA);
		BuildShapeProxyAt(shapeB, partB, b.start - a.start, b.startRotation, ref proxyB, out frontB);
		// One-sided geometry lets motion from behind through.
		if ((frontB != .Zero && Vector2D.Dot(relative, frontB) >= 0.0f)
			|| (frontA != .Zero && Vector2D.Dot(relative, frontA) <= 0.0f))
			return false;

		ProxyDistance contact = ConvexDistance.Compute(&proxyA, .Zero, &proxyB);
		float allowance = Math.Min(PhysicsSettings.LinearSlop * 2.0f, halfWidth * 0.25f);
		float target = Math.Min(contact.distance, 0.0f) - allowance;
		if (target < -halfWidth * 0.5f)
		{
			Vector2D centre = Centroid(proxyA);
			proxyA.count = 0;
			proxyA.radius = 0.0f;
			proxyA.Add(centre);
			contact = ConvexDistance.Compute(&proxyA, .Zero, &proxyB);
			target = 0.0f;
		}

		float t = 0.0f;
		for (int iteration = 0; iteration < MaxToiIterations; iteration++)
		{
			// Signed distance is convex under translation, so this step cannot
			// pass the first time it reaches the target.
			float closing = -Vector2D.Dot(relative, contact.normal);
			if (closing <= 0.0f)
				return false;
			if (contact.distance <= target + TouchTolerance)
			{
				time = t;
				return true;
			}
			t += (contact.distance - target) / closing;
			if (!(t < 1.0f))
				return false;
			contact = ConvexDistance.Compute(&proxyA, relative * t, &proxyB);
		}
		time = t;
		return true;
	}
}


// ---------------------------------------------------------------------------
// src/Queries/ConvexDistance.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

// A convex point set inflated by radius: circle = 1 point, capsule and segment
// = 2, box and polygon = their corners. One distance routine covers every pair.
struct ConvexProxy
{
	public int count;
	public float radius;
	public Vector2D[PolygonShape.MaxVertices] points;

	public void Add(Vector2D point) mut
	{
		points[count++] = point;
	}

	public int Support(Vector2D direction)
	{
		int best = 0;
		float bestDot = Vector2D.Dot(points[0], direction);
		for (int i = 1; i < count; i++)
		{
			float dot = Vector2D.Dot(points[i], direction);
			if (dot > bestDot)
			{
				best = i;
				bestDot = dot;
			}
		}
		return best;
	}
}

struct ProxyDistance
{
	// Surface separation; negative is penetration depth.
	public float distance;
	public Vector2D pointA;
	public Vector2D pointB;
	// Unit, from B toward A.
	public Vector2D normal;
}

// Deterministic 2D GJK with an EPA fallback for overlapping cores: fixed
// iteration caps, lowest index wins ties, no heap use.
static class ConvexDistance
{
	// Cores closer than this are resolved by EPA (the GJK normal is noise there).
	private const float CoreEpsilon = 0.00001f;
	private const int MaxIterations = 64;
	// A Minkowski difference of two 64-gons has at most 128 corners.
	private const int MaxPolytope = PolygonShape.MaxVertices * 2 + 4;

	// A vertex of the Minkowski difference B - A.
	struct Vertex
	{
		public Vector2D a;
		public Vector2D b;
		public Vector2D w;
		public int indexA;
		public int indexB;
		public float weight;
	}

	// offsetA translates A (used to sweep it).
	public static ProxyDistance Compute(ConvexProxy* proxyA, Vector2D offsetA, ConvexProxy* proxyB)
	{
		ProxyDistance result = default;
		Vector2D pointA, pointB;
		if (!Gjk(proxyA, offsetA, proxyB, out pointA, out pointB))
		{
			Vector2D delta = pointA - pointB;
			float length = delta.Length;
			result.normal = delta / length;
			result.distance = length;
		}
		else
		{
			float depth;
			Epa(proxyA, offsetA, proxyB, out result.normal, out depth, out pointA, out pointB);
			result.distance = -depth;
		}

		result.distance -= proxyA.radius + proxyB.radius;
		result.pointA = pointA - result.normal * proxyA.radius;
		result.pointB = pointB + result.normal * proxyB.radius;
		return result;
	}

	private static Vertex MakeVertex(ConvexProxy* proxyA, Vector2D offsetA, int indexA, ConvexProxy* proxyB, int indexB)
	{
		Vertex v = default;
		v.indexA = indexA;
		v.indexB = indexB;
		v.a = proxyA.points[indexA] + offsetA;
		v.b = proxyB.points[indexB];
		v.w = v.b - v.a;
		return v;
	}

	private static Vertex Support(ConvexProxy* proxyA, Vector2D offsetA, ConvexProxy* proxyB, Vector2D direction)
	{
		return MakeVertex(proxyA, offsetA, proxyA.Support(-direction), proxyB, proxyB.Support(direction));
	}

	// Returns true when the cores overlap or touch; otherwise the closest points.
	private static bool Gjk(ConvexProxy* proxyA, Vector2D offsetA, ConvexProxy* proxyB, out Vector2D pointA, out Vector2D pointB)
	{
		Vertex[3] simplex = default;
		simplex[0] = MakeVertex(proxyA, offsetA, 0, proxyB, 0);
		int count = 1;

		for (int iteration = 0; iteration < MaxIterations; iteration++)
		{
			if (count == 2)
				SolveEdge(ref simplex, ref count);
			else if (count == 3)
				SolveTriangle(ref simplex, ref count);
			else
				simplex[0].weight = 1.0f;

			if (count == 3)
				break;

			Vector2D closest = simplex[0].w * simplex[0].weight;
			if (count == 2)
				closest += simplex[1].w * simplex[1].weight;
			if (closest.LengthSquared <= CoreEpsilon * CoreEpsilon)
				break;

			// For an edge, the perpendicular is more accurate than the closest point.
			Vector2D direction = -closest;
			if (count == 2)
			{
				Vector2D perpendicular = (simplex[1].w - simplex[0].w).Perp;
				direction = Vector2D.Dot(perpendicular, direction) >= 0.0f ? perpendicular : -perpendicular;
			}

			Vertex next = Support(proxyA, offsetA, proxyB, direction);
			bool repeated = false;
			for (int i = 0; i < count; i++)
				repeated |= simplex[i].indexA == next.indexA && simplex[i].indexB == next.indexB;
			// Ties along a flat face offer new corners that get no closer; stop there.
			if (repeated || Vector2D.Dot(next.w - simplex[0].w, direction) <= CoreEpsilon * direction.Length)
				break;
			simplex[count++] = next;
		}

		pointA = .Zero;
		pointB = .Zero;
		// A capped loop can leave the last simplex unsolved.
		if (count == 3)
			SolveTriangle(ref simplex, ref count);
		if (count == 3)
			return true;
		if (count == 2)
			SolveEdge(ref simplex, ref count);
		else
			simplex[0].weight = 1.0f;
		for (int i = 0; i < count; i++)
		{
			pointA += simplex[i].a * simplex[i].weight;
			pointB += simplex[i].b * simplex[i].weight;
		}
		return (pointA - pointB).LengthSquared <= CoreEpsilon * CoreEpsilon;
	}

	private static void SolveEdge(ref Vertex[3] simplex, ref int count)
	{
		Vector2D a = simplex[0].w;
		Vector2D edge = simplex[1].w - a;
		float lengthSquared = edge.LengthSquared;
		float t = lengthSquared > 0.0f ? -Vector2D.Dot(a, edge) / lengthSquared : 0.0f;
		if (t <= 0.0f)
		{
			simplex[0].weight = 1.0f;
			count = 1;
		}
		else if (t >= 1.0f)
		{
			simplex[0] = simplex[1];
			simplex[0].weight = 1.0f;
			count = 1;
		}
		else
		{
			simplex[0].weight = 1.0f - t;
			simplex[1].weight = t;
			count = 2;
		}
	}

	// Keeps the triangle (count 3) when it contains the origin, else its closest edge.
	private static void SolveTriangle(ref Vertex[3] simplex, ref int count)
	{
		Vector2D a = simplex[0].w;
		Vector2D b = simplex[1].w;
		Vector2D c = simplex[2].w;
		float area = Vector2D.Cross(b - a, c - a);
		if (area != 0.0f
			&& Vector2D.Cross(b - a, -a) * area >= 0.0f
			&& Vector2D.Cross(c - b, -b) * area >= 0.0f
			&& Vector2D.Cross(a - c, -c) * area >= 0.0f)
			return;

		Vertex[3] best = default;
		int bestCount = 0;
		float bestSquared = float.MaxValue;
		for (int i = 0; i < 3; i++)
		{
			Vertex[3] edge = default;
			edge[0] = simplex[i];
			edge[1] = simplex[(i + 1) % 3];
			int edgeCount = 2;
			SolveEdge(ref edge, ref edgeCount);
			Vector2D closest = edge[0].w * edge[0].weight;
			if (edgeCount == 2)
				closest += edge[1].w * edge[1].weight;
			if (closest.LengthSquared < bestSquared)
			{
				bestSquared = closest.LengthSquared;
				best = edge;
				bestCount = edgeCount;
			}
		}
		simplex = best;
		count = bestCount;
	}

	// Penetration of overlapping cores: grow a polytope inside B - A until its
	// edge nearest the origin lies on the boundary.
	private static void Epa(ConvexProxy* proxyA, Vector2D offsetA, ConvexProxy* proxyB,
		out Vector2D normal, out float depth, out Vector2D pointA, out Vector2D pointB)
	{
		Vertex[MaxPolytope] polytope = default;
		polytope[0] = Support(proxyA, offsetA, proxyB, .(1.0f, 0.0f));
		polytope[1] = Support(proxyA, offsetA, proxyB, .(-1.0f, 0.0f));
		if ((polytope[1].w - polytope[0].w).LengthSquared <= CoreEpsilon * CoreEpsilon)
			polytope[1] = Support(proxyA, offsetA, proxyB, .(0.0f, 1.0f));
		if ((polytope[1].w - polytope[0].w).LengthSquared <= CoreEpsilon * CoreEpsilon)
			polytope[1] = Support(proxyA, offsetA, proxyB, .(0.0f, -1.0f));

		Vector2D line = polytope[1].w - polytope[0].w;
		Vector2D side = line.LengthSquared > 0.0f ? line.Perp.Normalized : Vector2D(0.0f, 1.0f);
		polytope[2] = Support(proxyA, offsetA, proxyB, side);
		if (Math.Abs(Vector2D.Dot(polytope[2].w - polytope[0].w, side)) <= CoreEpsilon)
			polytope[2] = Support(proxyA, offsetA, proxyB, -side);

		float height = Vector2D.Dot(polytope[2].w - polytope[0].w, side);
		if (line.LengthSquared == 0.0f || Math.Abs(height) <= CoreEpsilon)
		{
			// Flat difference (point or collinear segments): the cores only touch.
			normal = side;
			depth = 0.0f;
			pointA = polytope[0].a;
			pointB = polytope[0].b;
			float lengthSquared = line.LengthSquared;
			if (lengthSquared > 0.0f)
			{
				float s = Math.Clamp(-Vector2D.Dot(polytope[0].w, line) / lengthSquared, 0.0f, 1.0f);
				pointA += (polytope[1].a - polytope[0].a) * s;
				pointB += (polytope[1].b - polytope[0].b) * s;
			}
			return;
		}

		int count = 3;
		if (height < 0.0f) // wind counter-clockwise
		{
			Vertex swap = polytope[1];
			polytope[1] = polytope[2];
			polytope[2] = swap;
		}

		int bestEdge = 0;
		while (true)
		{
			depth = float.MaxValue;
			normal = side;
			for (int i = 0; i < count; i++)
			{
				Vector2D edge = polytope[(i + 1) % count].w - polytope[i].w;
				Vector2D outward = Vector2D(edge.y, -edge.x).Normalized;
				if (outward.LengthSquared == 0.0f)
					continue;
				float distance = Vector2D.Dot(outward, polytope[i].w);
				if (distance < depth)
				{
					depth = distance;
					normal = outward;
					bestEdge = i;
				}
			}

			if (count == MaxPolytope)
				break;
			Vertex next = Support(proxyA, offsetA, proxyB, normal);
			if (Vector2D.Dot(next.w, normal) - depth <= CoreEpsilon)
				break;

			for (int i = count; i > bestEdge + 1; i--)
				polytope[i] = polytope[i - 1];
			polytope[bestEdge + 1] = next;
			count++;
		}

		Vertex from = polytope[bestEdge];
		Vertex to = polytope[(bestEdge + 1) % count];
		Vector2D span = to.w - from.w;
		float t = Math.Clamp(-Vector2D.Dot(from.w, span) / span.LengthSquared, 0.0f, 1.0f);
		pointA = from.a + (to.a - from.a) * t;
		pointB = from.b + (to.b - from.b) * t;
		depth = Math.Max(depth, 0.0f);
	}
}


// ---------------------------------------------------------------------------
// src/Queries/PairEvents.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

// Pair transitions. The touching collider pairs are carried from tick to tick
// (snapshotted and hashed); each Step and RefreshContacts diffs the narrowphase
// result against them. A pair the broadphase skips because nothing in it is
// awake stays touching. A fast body that enters and leaves a sensor within one
// tick gives a start and a stop (found by the continuous sweep, so under its
// rules; shortcut: at the start-of-tick orientation, rotation is not swept).
extension PhysicsWorld
{
	private struct SweptSensor
	{
		public PairState pair;
		public float time;
		public int shapeA; // On the sweeping body
		public int shapeB;

		public static bool operator<(SweptSensor a, SweptSensor b) => a.pair < b.pair;
	}

	private List<PairState> pairStates = new .() ~ delete _; // Sorted
	private List<PairState> nextPairStates = new .() ~ delete _;
	private List<PairState> observedPairs = new .() ~ delete _;
	private List<SweptSensor> sweptSensors = new .() ~ delete _;

	// Transitions of the last Step plus any RefreshContacts since; reading does
	// not consume them. Writes the first output.Length and returns the total.
	public int PairEvents(Span<PairEvent> output)
	{
		using (syncMonitor.Enter())
		{
			for (int i = 0; i < Math.Min(eventBuffer.pairEvents.Count, output.Length); i++)
				output[i] = eventBuffer.pairEvents[i];
			return eventBuffer.pairEvents.Count;
		}
	}

	// Whether any collider pair of the two bodies (by token, either order) with
	// this sensor flag is currently carried as touching.
	public bool PairTouching(uint32 bodyA, uint32 bodyB, bool sensor)
	{
		using (syncMonitor.Enter())
		{
			for (let pair in pairStates)
			{
				if (pair.isSensor == sensor && ((pair.tokenA == bodyA && pair.tokenB == bodyB)
					|| (pair.tokenA == bodyB && pair.tokenB == bodyA)))
					return true;
			}
			return false;
		}
	}

	private PairState MakePair(int indexA, int shapeA, int indexB, int shapeB, bool isSensor)
	{
		bool swap = indexA > indexB;
		int low = swap ? indexB : indexA;
		int high = swap ? indexA : indexB;

		PairState pair = .();
		pair.slotA = (uint32)low;
		pair.generationA = storage.generations[low];
		pair.colliderA = (int32)shapes.metas[swap ? shapeB : shapeA].colliderIndex;
		pair.tokenA = storage.tokens[low];
		pair.slotB = (uint32)high;
		pair.generationB = storage.generations[high];
		pair.colliderB = (int32)shapes.metas[swap ? shapeA : shapeB].colliderIndex;
		pair.tokenB = storage.tokens[high];
		pair.isSensor = isSensor;
		return pair;
	}

	// Diffs workerManifolds against the carried pairs. awakeAtMerge must describe
	// the bodies as the broadphase saw them.
	private void UpdatePairStates(int sliceCount)
	{
		observedPairs.Clear();
		for (int slice = 0; slice < sliceCount; slice++)
		{
			for (let manifold in workerManifolds[slice])
			{
				int indexA;
				int indexB;
				if (manifold.pointCount > 0 && !manifold.IsSpeculative && storage.TryGetIndex(manifold.bodyA, out indexA) && storage.TryGetIndex(manifold.bodyB, out indexB))
					observedPairs.Add(MakePair(indexA, manifold.shapeA, indexB, manifold.shapeB, manifold.isSensor));
			}
		}
		BroadphaseTree.HeapSort<PairState>(observedPairs);

		nextPairStates.Clear();
		int old = 0;
		int seen = 0;
		while (old < pairStates.Count || seen < observedPairs.Count)
		{
			// Chain segments repeat their collider pair.
			if (seen > 0 && seen < observedPairs.Count && !(observedPairs[seen - 1] < observedPairs[seen]))
			{
				seen++;
				continue;
			}

			if (seen >= observedPairs.Count || (old < pairStates.Count && pairStates[old] < observedPairs[seen]))
			{
				PairState gone = pairStates[old++];
				bool removed = !PairExists(gone);
				if (!removed && StaysUnexamined(gone))
					nextPairStates.Add(gone);
				else
					AddPairEvent(gone, false, removed);
				continue;
			}

			PairState current = observedPairs[seen++];
			if (old >= pairStates.Count || current < pairStates[old])
				AddPairEvent(current, true, false);
			else if (pairStates[old++].isSensor != current.isSensor)
			{
				AddPairEvent(pairStates[old - 1], false, false);
				AddPairEvent(current, true, false);
			}
			nextPairStates.Add(current);
		}
		Swap!(pairStates, nextPairStates);
	}

	private bool PairExists(PairState pair)
	{
		return BodyColliderExists(pair.slotA, pair.generationA, pair.colliderA)
			&& BodyColliderExists(pair.slotB, pair.generationB, pair.colliderB);
	}

	private bool BodyColliderExists(uint32 slot, uint32 generation, int32 collider)
	{
		int index = (int)slot;
		return index < storage.generations.Count && storage.active[index] && storage.generations[index] == generation
			&& shapes.FindCollider(index, collider).IsValid;
	}

	// Both sides asleep or fixed (but not both fixed): the broadphase did not look.
	private bool StaysUnexamined(PairState pair)
	{
		int a = (int)pair.slotA;
		int b = (int)pair.slotB;
		return !awakeAtMerge[a] && !awakeAtMerge[b] && !NeverCollide(storage, a, b)
			&& storage.bodyAABBs[a].Expanded(PhysicsSettings.BroadphaseMargin).Overlaps(storage.bodyAABBs[b]);
	}

	private void AddPairEvent(PairState pair, bool started, bool removed)
	{
		bool swap = pair.tokenA > pair.tokenB;
		PairEvent event = .();
		event.bodyA = swap ? pair.tokenB : pair.tokenA;
		event.bodyB = swap ? pair.tokenA : pair.tokenB;
		event.colliderA = swap ? pair.colliderB : pair.colliderA;
		event.colliderB = swap ? pair.colliderA : pair.colliderB;
		event.started = started;
		event.removed = removed;
		event.isSensor = pair.isSensor;
		eventBuffer.pairEvents.Add(event);
	}

	// Notes a sensor collider pair the sweep enters from outside; whether it also
	// leaves is decided once every body's travel has been cut.
	private void SweepSensorPair(int indexA, int shapeA, int indexB, int shapeB, float halfWidthA)
	{
		CcdBody a = ccdBodies[indexA];
		CcdBody b = ccdBodies[indexB];
		float first = float.MaxValue;
		ConvexProxy proxyA = default;
		ConvexProxy proxyB = default;
		Vector2D frontA, frontB;
		for (int partA = 0; partA < PartCount(shapeA); partA++)
		{
			for (int partB = 0; partB < PartCount(shapeB); partB++)
			{
				BuildShapeProxyAt(shapeA, partA, .Zero, a.startRotation, ref proxyA, out frontA);
				BuildShapeProxyAt(shapeB, partB, b.start - a.start, b.startRotation, ref proxyB, out frontB);
				if (ConvexDistance.Compute(&proxyA, .Zero, &proxyB).distance <= 0.0f)
					return;

				float time;
				// The distance test rejects an unconverged near miss.
				if (TimeOfImpact(shapeA, partA, a, shapeB, partB, b, halfWidthA, out time)
					&& ConvexDistance.Compute(&proxyA, (a.move - b.move) * time, &proxyB).distance <= 0.0f)
					first = Math.Min(first, time);
			}
		}
		if (first == float.MaxValue)
			return;

		SweptSensor swept = .();
		swept.pair = MakePair(indexA, shapeA, indexB, shapeB, true);
		swept.time = first;
		swept.shapeA = shapeA;
		swept.shapeB = shapeB;
		sweptSensors.Add(swept);
	}

	// After the travel cuts: pairs reached before either body stopped, and left
	// again at the final positions, report a start and a stop.
	private void EmitSweptSensors()
	{
		BroadphaseTree.HeapSort<SweptSensor>(sweptSensors);
		// Both bodies of a dynamic pair may have swept it.
		PairState last = default;
		bool hasLast = false;
		for (let swept in sweptSensors)
		{
			if (hasLast && !(last < swept.pair))
				continue;

			int indexA = shapes.metas[swept.shapeA].bodyIndex;
			int indexB = shapes.metas[swept.shapeB].bodyIndex;
			if ((IsCcdMover(indexA) && swept.time > ccdBodies[indexA].toi)
				|| (IsCcdMover(indexB) && swept.time > ccdBodies[indexB].toi)
				|| IsCarried(swept.pair) || StillOverlaps(indexA, swept.shapeA, indexB, swept.shapeB))
				continue;

			last = swept.pair;
			hasLast = true;
			AddPairEvent(swept.pair, true, false);
			AddPairEvent(swept.pair, false, false);
		}
		sweptSensors.Clear();
	}

	private bool IsCarried(PairState pair)
	{
		int low = 0;
		int high = pairStates.Count;
		while (low < high)
		{
			int middle = (low + high) / 2;
			if (pairStates[middle] < pair)
				low = middle + 1;
			else
				high = middle;
		}
		return low < pairStates.Count && !(pair < pairStates[low]);
	}

	private bool StillOverlaps(int indexA, int shapeA, int indexB, int shapeB)
	{
		CcdBody a = ccdBodies[indexA];
		CcdBody b = ccdBodies[indexB];
		Vector2D travel = (storage.positions[indexA] - a.start) - (storage.positions[indexB] - b.start);
		ConvexProxy proxyA = default;
		ConvexProxy proxyB = default;
		Vector2D frontA, frontB;
		for (int partA = 0; partA < PartCount(shapeA); partA++)
		{
			for (int partB = 0; partB < PartCount(shapeB); partB++)
			{
				BuildShapeProxyAt(shapeA, partA, .Zero, a.startRotation, ref proxyA, out frontA);
				BuildShapeProxyAt(shapeB, partB, b.start - a.start, b.startRotation, ref proxyB, out frontB);
				if (ConvexDistance.Compute(&proxyA, travel, &proxyB).distance <= 0.0f)
					return true;
			}
		}
		return false;
	}
}


// ---------------------------------------------------------------------------
// src/Queries/RayQueries.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

public struct RayHit
{
	public uint32 bodyToken;
	public int colliderIndex;
	public Vector2D point;
	// Outward surface normal; for an origin inside a solid shape, -direction.
	public Vector2D normal;
	public float distance;
	public bool isSensor;

	// Result order: distance, then body token, then collider index.
	public bool IsBefore(RayHit other)
	{
		if (distance != other.distance)
			return distance < other.distance;
		if (bodyToken != other.bodyToken)
			return bodyToken < other.bodyToken;
		return colliderIndex < other.colliderIndex;
	}
}

// Analytic ray tests in body-local space. direction is unit length; distance
// and normal are the nearest hit so far and only ever get closer.
static class RayGeometry
{
	public static void Circle(Vector2D origin, Vector2D direction, Vector2D center, float radius, ref float distance, ref Vector2D normal)
	{
		Vector2D offset = origin - center;
		float c = offset.LengthSquared - radius * radius;
		if (c <= 0.0f)
		{
			distance = 0.0f;
			normal = -direction;
			return;
		}

		float b = Vector2D.Dot(offset, direction);
		if (b > 0.0f)
			return;

		// Perpendicular form of b*b - c: stays accurate for far origins.
		Vector2D perpendicular = offset - direction * b;
		float discriminant = radius * radius - perpendicular.LengthSquared;
		if (discriminant < 0.0f)
			return;

		float t = Math.Max(-b - PhysicsMath.Sqrt(discriminant), 0.0f);
		if (t < distance)
		{
			distance = t;
			normal = (offset + direction * t).Normalized;
		}
	}

	// The front face is the left of a -> b; one-sided segments ignore the back.
	public static void Segment(Vector2D origin, Vector2D direction, Vector2D a, Vector2D b, bool twoSided, ref float distance, ref Vector2D normal)
	{
		Vector2D edge = b - a;
		float denominator = Vector2D.Cross(direction, edge);
		// Positive when the ray travels against the front normal.
		if (denominator == 0.0f || (!twoSided && denominator < 0.0f))
			return;

		Vector2D toStart = a - origin;
		float t = Vector2D.Cross(toStart, edge) / denominator;
		float s = Vector2D.Cross(toStart, direction) / denominator;
		if (t < 0.0f || t >= distance || s < 0.0f || s > 1.0f)
			return;

		distance = t;
		Vector2D front = edge.Perp.Normalized;
		normal = denominator > 0.0f ? front : -front;
	}

	// A solid convex core (CCW; two vertices for a capsule) inflated by radius.
	public static void Convex(Vector2D origin, Vector2D direction, Span<Vector2D> vertices, float radius, ref float distance, ref Vector2D normal)
	{
		int count = vertices.Length;
		bool inside = count >= 3;
		for (int i = 0; i < count; i++)
		{
			Vector2D a = vertices[i];
			Vector2D b = vertices[(i + 1) % count];
			Vector2D edge = b - a;
			if (Vector2D.Cross(edge, origin - a) < 0.0f)
				inside = false;

			if (radius > 0.0f)
			{
				float lengthSquared = edge.LengthSquared;
				float s = lengthSquared > 0.0f ? Math.Clamp(Vector2D.Dot(origin - a, edge) / lengthSquared, 0.0f, 1.0f) : 0.0f;
				if ((origin - (a + edge * s)).LengthSquared <= radius * radius)
				{
					distance = 0.0f;
					normal = -direction;
					return;
				}
				Circle(origin, direction, a, radius, ref distance, ref normal);
			}

			// Reversed endpoints put the segment's front on the outward side.
			Vector2D shift = Vector2D(edge.y, -edge.x).Normalized * radius;
			Segment(origin, direction, b + shift, a + shift, false, ref distance, ref normal);
		}

		if (inside)
		{
			distance = 0.0f;
			normal = -direction;
		}
	}
}

extension PhysicsWorld
{
	private List<int> queryCandidates = new .() ~ delete _;
	private bool queryTreeStale = true;

	// Closest hit within distance. Returns 1 (hit written), 0 (miss) or -1
	// (invalid input); hit is only written when the result is 1.
	// Queries read the state between steps and see no still-queued commands.
	public int Raycast(Vector2D origin, Vector2D direction, float distance, ref RayHit hit,
		uint32 mask = 0xFFFFFFFF, uint32 exclude = 0, bool sensors = false)
	{
		RayHit[1] closest = default;
		int total = RaycastAll(origin, direction, distance, .(&closest[0], 1), mask, exclude, sensors);
		if (total <= 0)
			return total;
		hit = closest[0];
		return 1;
	}

	// One hit per collider, sorted by distance, body token, collider index.
	// Writes the first hits.Length of them and returns the total count (an empty
	// span only counts), or -1 for invalid input with hits untouched. mask
	// selects collider category bits, ignoring the physical pair filter; exclude
	// is a body token (0 = none).
	public int RaycastAll(Vector2D origin, Vector2D direction, float distance, Span<RayHit> hits,
		uint32 mask = 0xFFFFFFFF, uint32 exclude = 0, bool sensors = false)
	{
		// Written so that NaN fails every test.
		if (!(Math.Abs(origin.x) <= float.MaxValue && Math.Abs(origin.y) <= float.MaxValue
			&& Math.Abs(direction.x) <= float.MaxValue && Math.Abs(direction.y) <= float.MaxValue
			&& distance >= 0.0f && distance <= float.MaxValue))
			return -1;

		// Pre-scale so squaring a huge or tiny direction cannot overflow.
		float scale = Math.Max(Math.Abs(direction.x), Math.Abs(direction.y));
		if (scale == 0.0f)
			return -1;
		Vector2D unit = Vector2D(direction.x / scale, direction.y / scale).Normalized;

		using (syncMonitor.Enter())
		{
			SyncQueryTree();

			// shortcut: the tree segment is capped so its separating-axis products
			// stay finite; raise it if a world ever spans more than 1e15 m.
			Vector2D end = origin + unit * Math.Min(distance, 1e15f);
			treeBroadphase.QueryRay(origin, end, queryCandidates);

			int total = 0;
			for (int slot in queryCandidates)
			{
				uint32 token = storage.tokens[slot];
				if (token == exclude && exclude != 0)
					continue;

				Vector2D position = storage.positions[slot];
				float rotation = storage.rotations[slot];
				Vector2D localOrigin = (origin - position).InvRotate(rotation);
				Vector2D localDirection = unit.InvRotate(rotation);

				for (int shape = shapes.GetFirstShapeIndex(slot); shape >= 0; shape = shapes.GetNextShapeIndex(shape))
				{
					var meta = ref shapes.metas[shape];
					if ((meta.filter.Normalized.categoryBits & mask) == 0 || (meta.isSensor && !sensors))
						continue;

					float t = float.MaxValue;
					Vector2D normal = .Zero;
					CastShape(shape, localOrigin, localDirection, ref t, ref normal);
					if (t == float.MaxValue || t > distance)
						continue;

					RayHit hit = .();
					hit.bodyToken = token;
					hit.colliderIndex = meta.colliderIndex;
					hit.distance = t;
					hit.point = origin + unit * t;
					hit.normal = normal.Rotate(rotation);
					hit.isSensor = meta.isSensor;

					InsertHit(hits, total, hit);
					total++;
				}
			}
			return total;
		}
	}

	// Bounded insertion keeps the first hits.Length without scratch memory; total
	// is the number of hits offered before this one.
	private static void InsertHit(Span<RayHit> hits, int total, RayHit hit)
	{
		int place = Math.Min(total, hits.Length);
		while (place > 0 && hit.IsBefore(hits[place - 1]))
		{
			if (place < hits.Length)
				hits[place] = hits[place - 1];
			place--;
		}
		if (place < hits.Length)
			hits[place] = hit;
	}

	// shortcut: any step, restore or shape change costs one O(bodies) refresh on
	// the next query; track moved bodies if that shows up in profiles.
	private void SyncQueryTree()
	{
		if (!queryTreeStale && !shapes.geometryChanged)
			return;

		storage.UpdateAABBs();
		treeBroadphase.Sync(storage);
		queryTreeStale = false;
		shapes.geometryChanged = false;
	}

	private void CastShape(int shapeIndex, Vector2D origin, Vector2D direction, ref float distance, ref Vector2D normal)
	{
		var meta = ref shapes.metas[shapeIndex];
		switch (meta.type)
		{
		case .Circle:
			CircleShape circle = shapes.circles[meta.poolIndex];
			RayGeometry.Circle(origin, direction, circle.offset, circle.radius, ref distance, ref normal);
		case .Box:
			BoxShape boxShape = shapes.boxes[meta.poolIndex];
			Vector2D half = boxShape.halfExtents;
			Vector2D center = boxShape.offset;
			Vector2D[4] corners = .(center - half, center + .(half.x, -half.y), center + half, center + .(-half.x, half.y));
			RayGeometry.Convex(origin, direction, .(&corners[0], 4), 0.0f, ref distance, ref normal);
		case .Capsule:
			CapsuleShape capsule = shapes.capsules[meta.poolIndex];
			Vector2D[2] ends = .(capsule.p1, capsule.p2);
			RayGeometry.Convex(origin, direction, .(&ends[0], 2), capsule.radius, ref distance, ref normal);
		case .Polygon:
			var polygon = ref shapes.polygons[meta.poolIndex];
			RayGeometry.Convex(origin, direction, .(&polygon.vertices[0], polygon.count), polygon.radius, ref distance, ref normal);
		case .Segment:
			SegmentShape segment = shapes.segments[meta.poolIndex];
			RayGeometry.Segment(origin, direction, segment.p1, segment.p2, !segment.isOneSided, ref distance, ref normal);
		case .Chain:
			ChainShape chain = shapes.chains[meta.poolIndex];
			for (int i = 0; i < chain.SegmentCount; i++)
				RayGeometry.Segment(origin, direction, chain.GetSegmentStart(i), chain.GetSegmentEnd(i), chain.isTwoSided, ref distance, ref normal);
		default:
		}
	}
}


// ---------------------------------------------------------------------------
// src/Queries/ShapeQueries.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

public struct ShapeDistance
{
	// Surface separation; negative is penetration depth.
	public float distance;
	public Vector2D pointA;
	public Vector2D pointB;
	// Unit, from B toward A.
	public Vector2D normal;
}

// Shape casts and overlap tests. Hits reuse RayHit: distance is the travel along
// the unit direction at impact, point lies on the hit collider and normal points
// from it toward the query shape. All queries share RaycastAll's rules: one hit
// per collider, sorted by distance, body token, collider index; the first
// hits.Length are written and the total returned (an empty span only counts);
// -1 for invalid input with hits untouched.
extension PhysicsWorld
{
	// Shapes within this separation count as touching.
	private const float TouchTolerance = 0.0001f;
	// shortcut: a near-tangent cast that has not converged by then is a miss.
	private const int MaxCastIterations = 64;

	// Sweeps desc, placed at centre and angle, by distance along direction.
	// distance 0 is a pure overlap test and ignores direction. A shape already
	// overlapping at the start hits at distance 0, with the minimum-translation
	// normal. One-sided segments and chains stop only casts hitting their front.
	public int QueryShape(ColliderDesc desc, Vector2D centre, float angle, Vector2D direction, float distance,
		Span<RayHit> hits, uint32 mask = 0xFFFFFFFF, uint32 exclude = 0, bool sensors = false)
	{
		if (!IsFinite(centre) || !(Math.Abs(angle) <= float.MaxValue) || !(distance >= 0.0f && distance <= float.MaxValue))
			return -1;

		Vector2D unit = .Zero;
		if (distance > 0.0f)
		{
			float scale = Math.Max(Math.Abs(direction.x), Math.Abs(direction.y));
			if (!IsFinite(direction) || scale == 0.0f)
				return -1;
			unit = Vector2D(direction.x / scale, direction.y / scale).Normalized;
		}

		ConvexProxy query = default;
		if (!BuildQueryProxy(desc, angle, ref query))
			return -1;

		return QueryProxy(&query, centre, unit, distance, hits, mask, exclude, sensors);
	}

	// Colliders containing point (boundary included).
	public int OverlapPoint(Vector2D point, Span<RayHit> hits, uint32 mask = 0xFFFFFFFF, uint32 exclude = 0, bool sensors = false)
	{
		if (!IsFinite(point))
			return -1;

		ConvexProxy query = default;
		query.Add(.Zero);
		return QueryProxy(&query, point, .Zero, 0.0f, hits, mask, exclude, sensors);
	}

	// Colliders whose geometry (not just bounds) overlaps region.
	public int OverlapAABB(AABB region, Span<RayHit> hits, uint32 mask = 0xFFFFFFFF, uint32 exclude = 0, bool sensors = false)
	{
		if (!IsFinite(region.min) || !IsFinite(region.max) || !region.IsValid)
			return -1;

		Vector2D centre = region.Center;
		Vector2D half = region.Extents;
		ConvexProxy query = default;
		query.Add(.(-half.x, -half.y));
		query.Add(.(half.x, -half.y));
		query.Add(.(half.x, half.y));
		query.Add(.(-half.x, half.y));
		return QueryProxy(&query, centre, .Zero, 0.0f, hits, mask, exclude, sensors);
	}

	// Closest point of a solid shape to point (point itself when inside). False
	// for a stale shape or non-finite point.
	public bool ClosestPoint(ShapeId shape, Vector2D point, out Vector2D closest)
	{
		closest = .Zero;
		if (!IsFinite(point))
			return false;

		using (syncMonitor.Enter())
		{
			int index;
			if (!shapes.TryGetMeta(shape, out index))
				return false;

			ConvexProxy query = default;
			query.Add(.Zero);
			ConvexProxy part = default;
			ProxyDistance best = default;
			best.distance = float.MaxValue;
			for (int i = 0; i < PartCount(index); i++)
			{
				Vector2D front;
				BuildShapeProxy(index, i, point, ref part, out front);
				ProxyDistance current = ConvexDistance.Compute(&query, .Zero, &part);
				if (current.distance < best.distance)
					best = current;
			}
			closest = best.distance <= 0.0f ? point : point + best.pointB;
			return true;
		}
	}

	// Separation between two colliders (chains: the closest or deepest link).
	// False for a stale shape.
	public bool Distance(ShapeId shapeA, ShapeId shapeB, out ShapeDistance result)
	{
		result = default;
		using (syncMonitor.Enter())
		{
			int indexA, indexB;
			bool validA = shapes.TryGetMeta(shapeA, out indexA);
			bool validB = shapes.TryGetMeta(shapeB, out indexB);
			if (!validA || !validB)
				return false;

			Vector2D origin = storage.positions[shapes.metas[indexA].bodyIndex];
			ConvexProxy a = default;
			ConvexProxy b = default;
			ProxyDistance best = default;
			best.distance = float.MaxValue;
			Vector2D front;
			for (int i = 0; i < PartCount(indexA); i++)
			{
				BuildShapeProxy(indexA, i, origin, ref a, out front);
				for (int j = 0; j < PartCount(indexB); j++)
				{
					BuildShapeProxy(indexB, j, origin, ref b, out front);
					ProxyDistance current = ConvexDistance.Compute(&a, .Zero, &b);
					if (current.distance < best.distance)
						best = current;
				}
			}

			result.distance = best.distance;
			result.pointA = origin + best.pointA;
			result.pointB = origin + best.pointB;
			result.normal = best.normal;
			return true;
		}
	}

	private static bool IsFinite(Vector2D v) => Math.Abs(v.x) <= float.MaxValue && Math.Abs(v.y) <= float.MaxValue;

	// Rotated core points of desc relative to its centre; false for bad dimensions.
	private static bool BuildQueryProxy(ColliderDesc desc, float angle, ref ConvexProxy proxy)
	{
		// Written so that NaN fails every test.
		switch (desc.type)
		{
		case .Circle:
			if (!(desc.radius > 0.0f && desc.radius <= float.MaxValue))
				return false;
			proxy.radius = desc.radius;
			proxy.Add(.Zero);
		case .Box:
			Vector2D half = desc.halfExtents;
			if (!(half.x > 0.0f && half.y > 0.0f) || !IsFinite(half))
				return false;
			proxy.Add(Vector2D(-half.x, -half.y).Rotate(angle));
			proxy.Add(Vector2D(half.x, -half.y).Rotate(angle));
			proxy.Add(Vector2D(half.x, half.y).Rotate(angle));
			proxy.Add(Vector2D(-half.x, half.y).Rotate(angle));
		case .Capsule:
			if (!(desc.radius > 0.0f && desc.radius <= float.MaxValue && desc.halfLength >= 0.0f && desc.halfLength <= float.MaxValue))
				return false;
			proxy.radius = desc.radius;
			proxy.Add(Vector2D(-desc.halfLength, 0.0f).Rotate(angle));
			proxy.Add(Vector2D(desc.halfLength, 0.0f).Rotate(angle));
		case .Polygon:
			if (desc.vertexCount < PolygonShape.MinVertices || desc.vertexCount > PolygonShape.MaxVertices
				|| !(desc.radius >= 0.0f && desc.radius <= float.MaxValue))
				return false;
			var vertices = desc.vertices;
			for (int i = 0; i < desc.vertexCount; i++)
			{
				if (!IsFinite(vertices[i]))
					return false;
			}
			PolygonShape polygon;
			if (!PolygonShape.TryCreate(.(&vertices[0], desc.vertexCount), out polygon))
				return false;
			proxy.radius = desc.radius;
			for (int i = 0; i < polygon.count; i++)
				proxy.Add(polygon.vertices[i].Rotate(angle));
		default:
			return false;
		}
		return true;
	}

	// A chain is queried link by link; every other shape is one convex part.
	// shortcut: a query core crossing a chain seam may get that link's along-chain
	// normal; use ghost vertices as the narrowphase does if that matters.
	private int PartCount(int shapeIndex)
	{
		var meta = ref shapes.metas[shapeIndex];
		return meta.type == .Chain ? shapes.chains[meta.poolIndex].SegmentCount : 1;
	}

	// World-space core of one part relative to origin. front is the blocking side
	// of a one-sided segment or chain link, zero for every other shape.
	private void BuildShapeProxy(int shapeIndex, int part, Vector2D origin, ref ConvexProxy proxy, out Vector2D front)
	{
		int body = shapes.metas[shapeIndex].bodyIndex;
		BuildShapeProxyAt(shapeIndex, part, storage.positions[body] - origin, storage.rotations[body], ref proxy, out front);
	}

	// The same for an arbitrary body pose.
	private void BuildShapeProxyAt(int shapeIndex, int part, Vector2D position, float rotation, ref ConvexProxy proxy, out Vector2D front)
	{
		var meta = ref shapes.metas[shapeIndex];
		proxy.count = 0;
		proxy.radius = 0.0f;
		front = .Zero;

		switch (meta.type)
		{
		case .Circle:
			CircleShape circle = shapes.circles[meta.poolIndex];
			proxy.radius = circle.radius;
			proxy.Add(position + circle.offset.Rotate(rotation));
		case .Box:
			BoxShape boxShape = shapes.boxes[meta.poolIndex];
			Vector2D half = boxShape.halfExtents;
			Vector2D offset = boxShape.offset;
			proxy.Add(position + (offset + .(-half.x, -half.y)).Rotate(rotation));
			proxy.Add(position + (offset + .(half.x, -half.y)).Rotate(rotation));
			proxy.Add(position + (offset + .(half.x, half.y)).Rotate(rotation));
			proxy.Add(position + (offset + .(-half.x, half.y)).Rotate(rotation));
		case .Capsule:
			CapsuleShape capsule = shapes.capsules[meta.poolIndex];
			proxy.radius = capsule.radius;
			proxy.Add(position + capsule.p1.Rotate(rotation));
			proxy.Add(position + capsule.p2.Rotate(rotation));
		case .Polygon:
			var polygon = ref shapes.polygons[meta.poolIndex];
			proxy.radius = polygon.radius;
			for (int i = 0; i < polygon.count; i++)
				proxy.Add(position + polygon.vertices[i].Rotate(rotation));
		case .Segment:
			SegmentShape segment = shapes.segments[meta.poolIndex];
			proxy.Add(position + segment.p1.Rotate(rotation));
			proxy.Add(position + segment.p2.Rotate(rotation));
			if (segment.isOneSided)
				front = (proxy.points[1] - proxy.points[0]).Perp.Normalized;
		case .Chain:
			ChainShape chain = shapes.chains[meta.poolIndex];
			proxy.Add(position + chain.GetSegmentStart(part).Rotate(rotation));
			proxy.Add(position + chain.GetSegmentEnd(part).Rotate(rotation));
			if (!chain.isTwoSided)
				front = (proxy.points[1] - proxy.points[0]).Perp.Normalized;
		default:
			proxy.Add(position);
		}
	}

	// Conservative advancement: step by the separation over the closing speed,
	// which for convex shapes can never pass the first contact.
	private static bool Sweep(ConvexProxy* query, Vector2D unit, float distance, ConvexProxy* target, Vector2D front,
		out float time, out ProxyDistance contact)
	{
		time = 0.0f;
		for (int iteration = 0; iteration < MaxCastIterations; iteration++)
		{
			contact = ConvexDistance.Compute(query, unit * time, target);
			if (contact.distance <= TouchTolerance)
				return time == 0.0f || front == .Zero || Vector2D.Dot(unit, front) < 0.0f;

			float closing = -Vector2D.Dot(unit, contact.normal);
			if (distance == 0.0f || closing <= 0.0f)
				return false;

			// Aim inside the tolerance so the final normal is still well defined.
			float next = time + (contact.distance - TouchTolerance * 0.5f) / closing;
			if (next > distance + TouchTolerance || time >= distance)
				return false;
			time = Math.Min(next, distance);
		}
		contact = default;
		return false;
	}

	// query points are relative to centre; so is all the math, for far-away worlds.
	private int QueryProxy(ConvexProxy* query, Vector2D centre, Vector2D unit, float distance,
		Span<RayHit> hits, uint32 mask, uint32 exclude, bool sensors)
	{
		using (syncMonitor.Enter())
		{
			SyncQueryTree();

			Vector2D min = query.points[0];
			Vector2D max = query.points[0];
			for (int i = 1; i < query.count; i++)
			{
				min = Vector2D.Min(min, query.points[i]);
				max = Vector2D.Max(max, query.points[i]);
			}
			float margin = query.radius + TouchTolerance;
			AABB start = .(centre + min - .(margin, margin), centre + max + .(margin, margin));
			// shortcut: one AABB around the whole sweep (capped like the ray segment);
			// walk the tree along the path if long diagonal casts get expensive.
			Vector2D travel = unit * Math.Min(distance, 1e15f);
			treeBroadphase.QueryAABB(start.Combined(.(start.min + travel, start.max + travel)), queryCandidates);

			ConvexProxy target = default;
			int total = 0;
			for (int slot in queryCandidates)
			{
				uint32 token = storage.tokens[slot];
				if (token == exclude && exclude != 0)
					continue;

				for (int shape = shapes.GetFirstShapeIndex(slot); shape >= 0; shape = shapes.GetNextShapeIndex(shape))
				{
					var meta = ref shapes.metas[shape];
					if ((meta.filter.Normalized.categoryBits & mask) == 0 || (meta.isSensor && !sensors))
						continue;

					// Per collider: earliest link, then the deepest at that time.
					bool found = false;
					float bestTime = 0.0f;
					ProxyDistance best = default;
					for (int part = 0; part < PartCount(shape); part++)
					{
						Vector2D front;
						BuildShapeProxy(shape, part, centre, ref target, out front);
						float time;
						ProxyDistance contact;
						if (!Sweep(query, unit, distance, &target, front, out time, out contact))
							continue;
						if (!found || time < bestTime || (time == bestTime && contact.distance < best.distance))
						{
							found = true;
							bestTime = time;
							best = contact;
						}
					}
					if (!found)
						continue;

					RayHit hit = .();
					hit.bodyToken = token;
					hit.colliderIndex = meta.colliderIndex;
					hit.distance = bestTime;
					hit.point = centre + best.pointB;
					hit.normal = best.normal;
					hit.isSensor = meta.isSensor;
					InsertHit(hits, total, hit);
					total++;
				}
			}
			return total;
		}
	}
}


// ---------------------------------------------------------------------------
// src/Ropes/Rope.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Ropes;

// Builds a rope as a chain of capsule links pinned end-to-end by revolute joints.
// The first link is pinned to a fixed world point, so the rope hangs and swings
// like a rope while every link still collides with the rest of the world. All
// links share one negative collision group, so the links themselves never collide
// with each other (a rope folding onto itself would otherwise jitter).
public static class Rope
{
	// Creates `linkCount` links spanning `start` to `end`. `links` receives each
	// link body in order; `joints` receives the pin joints (joints[0] pins the
	// first link to the world, joints[i] pins link i-1 to link i). Either list may
	// be null when the caller does not need the handles. `groupIndex` must be
	// negative; pass a distinct value per rope if separate ropes must also not
	// collide with one another. Returns the number of links created.
	public static int Build(PhysicsWorld world, Vector2D start, Vector2D end, int linkCount,
		float radius = 0.08f, float linkMass = 0.2f,
		List<Rigidbody> links = null, List<JointId> joints = null, int32 groupIndex = -1,
		float restitution = 0.1f, float friction = 0.8f)
	{
		if (links != null)
			links.Clear();
		if (joints != null)
			joints.Clear();
		if (world == null || linkCount <= 0)
			return 0;

		Vector2D delta = end - start;
		float totalLength = delta.Length;
		if (totalLength <= 0.0001f)
			return 0;

		Vector2D direction = delta / totalLength;
		float angle = PhysicsMath.Atan2(direction.y, direction.x);
		float linkLength = totalLength / (float)linkCount;
		float halfLength = linkLength * 0.5f;
		CollisionFilter filter = CollisionFilter.Default;
		filter.groupIndex = groupIndex;

		BodyId previous = BodyId.Invalid;
		for (int i = 0; i < linkCount; i++)
		{
			Vector2D center = start + direction * (linkLength * ((float)i + 0.5f));
			Rigidbody link = world.AddBody(center, linkMass);
			// The rotation command applies immediately, so the pin joints below see
			// the oriented capsule and store the correct body-local anchors.
			link.rotation = angle;
			link.AddCapsuleShape(halfLength, radius, restitution, friction, .Zero, filter);
			if (links != null)
				links.Add(link);

			JointId joint;
			if (i == 0)
				joint = world.AddRevoluteJoint(link.id, start);
			else
				joint = world.AddRevoluteJoint(previous, link.id, start + direction * (linkLength * (float)i));
			if (joints != null)
				joints.Add(joint);

			previous = link.id;
		}

		return linkCount;
	}
}


// ---------------------------------------------------------------------------
// src/Serialization/PhysicsSnapshot.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Serialization;

// Binary snapshot of every piece of state a rollback needs: the per-slot
// BodyStorage arrays (including previous transforms, force accumulators and rest
// timers), the whole ShapeStorage (typed pools, metadata, body shape lists and
// free lists), the world tick count, and the warm-start impulse cache. Values
// are written little-endian and floats are stored as their IEEE-754 bit pattern,
// so a snapshot saved by one process restores bit-for-bit in another.
//
// The byte buffer belongs to the caller and is reused across saves: Clear() keeps
// the capacity, so a steady-state rollback loop does not allocate.
public static class PhysicsSnapshot
{
	public const uint32 Magic = 0x32444850; // "PHD2" in little-endian bytes
	public const uint32 FormatVersion = 25;

	public static void Save(BodyStorage storage, ShapeStorage shapes, JointStorage joints, uint64 tickCount, List<WarmStartImpulse> warmStart, List<PairState> pairs, List<uint8> buffer)
	{
		Writer writer = .(buffer);
		writer.WriteU32(Magic);
		writer.WriteU32(FormatVersion);
		writer.WriteU64(tickCount);

		int slotCount = storage.positions.Count;
		writer.WriteI32(slotCount);
		for (int i = 0; i < slotCount; i++)
		{
			writer.WriteBool(storage.active[i]);
			writer.WriteU32(storage.generations[i]);
			writer.WriteU8((uint8)storage.flags[i]);
			writer.WriteU8((uint8)storage.massModes[i]);
			writer.WriteU8((uint8)storage.motions[i]);
			writer.WriteBool(storage.hasTargets[i]);
			writer.WriteVector(storage.targetPositions[i]);
			writer.WriteFloat(storage.targetRotations[i]);
			writer.WriteI32((int32)storage.colliderTypes[i]);

			writer.WriteVector(storage.positions[i]);
			writer.WriteVector(storage.prevPositions[i]);
			writer.WriteVector(storage.velocities[i]);
			writer.WriteFloat(storage.rotations[i]);
			writer.WriteFloat(storage.prevRotations[i]);
			writer.WriteFloat(storage.angularVelocities[i]);

			writer.WriteFloat(storage.masses[i]);
			writer.WriteFloat(storage.invMasses[i]);
			writer.WriteFloat(storage.inertias[i]);
			writer.WriteFloat(storage.invInertias[i]);
			writer.WriteVector(storage.centersOfMass[i]);
			writer.WriteFloat(storage.gravityScales[i]);
			writer.WriteFloat(storage.linearDampings[i]);
			writer.WriteFloat(storage.angularDampings[i]);
			writer.WriteFloat(storage.extras[i].additionalMass);
			writer.WriteFloat(storage.extras[i].maxLinearSpeed);
			writer.WriteFloat(storage.extras[i].maxAngularSpeed);
			writer.WriteI32((int32)storage.extras[i].massOverrides);
			writer.WriteI32(storage.extras[i].disallowSleep ? 1 : 0);
			writer.WriteFloat(storage.extras[i].sleepLinearSpeed);
			writer.WriteFloat(storage.extras[i].sleepAngularSpeed);
			writer.WriteFloat(storage.extras[i].sleepTime);
			writer.WriteU32(storage.extras[i].ignoredEffectors);
			writer.WriteU32((uint32)storage.extras[i].targetDelay);
			writer.WriteBool(storage.teleported[i]);

			writer.WriteVector(storage.forces[i]);
			writer.WriteFloat(storage.torques[i]);
			writer.WriteFloat(storage.sleepTimers[i]);
			writer.WriteAABB(storage.bodyAABBs[i]);
			writer.WriteTransform(storage.frontBuffer[i]);
			writer.WriteTransform(storage.backBuffer[i]);
		}

		writer.WriteI32List(storage.freeSlots);
		writer.WriteI32List(storage.firstJointIndices);

		writer.WriteI32(shapes.circles.Count);
		for (int i = 0; i < shapes.circles.Count; i++)
		{
			var circle = ref shapes.circles[i];
			writer.WriteFloat(circle.radius);
			writer.WriteVector(circle.offset);
			writer.WriteFloat(circle.restitution);
			writer.WriteFloat(circle.friction);
		}

		writer.WriteI32(shapes.boxes.Count);
		for (int i = 0; i < shapes.boxes.Count; i++)
		{
			var shape = ref shapes.boxes[i];
			writer.WriteVector(shape.halfExtents);
			writer.WriteVector(shape.offset);
			writer.WriteFloat(shape.restitution);
			writer.WriteFloat(shape.friction);
		}

		writer.WriteI32(shapes.capsules.Count);
		for (int i = 0; i < shapes.capsules.Count; i++)
		{
			var capsule = ref shapes.capsules[i];
			writer.WriteVector(capsule.p1);
			writer.WriteVector(capsule.p2);
			writer.WriteFloat(capsule.radius);
			writer.WriteFloat(capsule.restitution);
			writer.WriteFloat(capsule.friction);
		}

		writer.WriteI32(shapes.polygons.Count);
		for (int i = 0; i < shapes.polygons.Count; i++)
		{
			var polygon = ref shapes.polygons[i];
			writer.WriteI32(polygon.count);
			for (int v = 0; v < polygon.count && v < PolygonShape.MaxVertices; v++)
			{
				writer.WriteVector(polygon.vertices[v]);
				writer.WriteVector(polygon.normals[v]);
			}
			writer.WriteFloat(polygon.restitution);
			writer.WriteFloat(polygon.friction);
			writer.WriteFloat(polygon.radius);
		}

		writer.WriteI32(shapes.segments.Count);
		for (int i = 0; i < shapes.segments.Count; i++)
		{
			var segment = ref shapes.segments[i];
			writer.WriteVector(segment.p1);
			writer.WriteVector(segment.p2);
			writer.WriteVector(segment.ghostPrev);
			writer.WriteVector(segment.ghostNext);
			writer.WriteBool(segment.hasGhostVertices);
			writer.WriteBool(segment.isOneSided);
			writer.WriteFloat(segment.restitution);
			writer.WriteFloat(segment.friction);
		}

		writer.WriteI32(shapes.chains.Count);
		for (int i = 0; i < shapes.chains.Count; i++)
		{
			var chain = ref shapes.chains[i];
			writer.WriteI32(chain.start);
			writer.WriteI32(chain.count);
			writer.WriteBool(chain.loop);
			writer.WriteBool(chain.isTwoSided);
			writer.WriteFloat(chain.restitution);
			writer.WriteFloat(chain.friction);
		}

		writer.WriteI32(shapes.metas.Count);
		for (int i = 0; i < shapes.metas.Count; i++)
		{
			var meta = ref shapes.metas[i];
			writer.WriteI32((int32)meta.type);
			writer.WriteU32(meta.filter.categoryBits);
			writer.WriteU32(meta.filter.maskBits);
			writer.WriteI32(meta.filter.groupIndex);
			writer.WriteFloat(meta.restitution);
			writer.WriteFloat(meta.friction);
			writer.WriteFloat(meta.density);
			writer.WriteI32(meta.bodyIndex);
			writer.WriteI32(meta.nextShapeIndex);
			writer.WriteI32(meta.poolIndex);
			writer.WriteU32(meta.generation);
			writer.WriteBool(meta.active);
			writer.WriteBool(meta.isSensor);
			writer.WriteI32(meta.colliderIndex);
			writer.WriteFloat(meta.localRotation);
			writer.WriteI32((int32)meta.frictionCombine);
			writer.WriteI32((int32)meta.restitutionCombine);
			writer.WriteBool(meta.reportContacts);
			writer.WriteFloat(meta.forceThreshold);
			writer.WriteVector(meta.oneWayDirection);
			writer.WriteFloat(meta.oneWayCos);
			writer.WriteFloat(meta.surfaceSpeed);
			writer.WriteU8((uint8)meta.effector.type);
			writer.WriteU32(meta.effector.layers);
			writer.WriteVector(meta.effector.vector);
			writer.WriteFloat(meta.effector.strength);
			writer.WriteU8((uint8)meta.effector.falloff);
			writer.WriteFloat(meta.effector.distance);
			writer.WriteBool(meta.effector.massIndependent);
			writer.WriteFloat(meta.effector.linearDrag);
			writer.WriteFloat(meta.effector.angularDrag);
			writer.WriteFloat(meta.effector.surfaceLevel);
		}

		writer.WriteI32List(shapes.firstShapeIndices);
		writer.WriteI32List(shapes.nextColliderIndices);
		writer.WriteI32(shapes.chainVertices.Count);
		for (int i = 0; i < shapes.chainVertices.Count; i++)
			writer.WriteVector(shapes.chainVertices[i]);

		writer.WriteI32List(shapes.freeMetas);
		writer.WriteI32List(shapes.freeCircles);
		writer.WriteI32List(shapes.freeBoxes);
		writer.WriteI32List(shapes.freeCapsules);
		writer.WriteI32List(shapes.freePolygons);
		writer.WriteI32List(shapes.freeSegments);
		writer.WriteI32List(shapes.freeChains);
		writer.WriteI32List(shapes.freeChainStarts);
		writer.WriteI32List(shapes.freeChainCounts);

		// Joint section (v11): metadata, the Distance/Revolute/Prismatic/Wheel/
		// Mouse/Aux/Weld/Friction/Motor/Pulley/Gear/Groove/Ratchet/Generic typed
		// pools (including accumulated warm-start impulses) and every free list.
		writer.WriteI32(joints.metas.Count);
		for (int i = 0; i < joints.metas.Count; i++)
		{
			var meta = ref joints.metas[i];
			writer.WriteU8((uint8)meta.type);
			writer.WriteU32(meta.bodyA.index);
			writer.WriteU32(meta.bodyA.generation);
			writer.WriteU32(meta.bodyB.index);
			writer.WriteU32(meta.bodyB.generation);
			writer.WriteI32(meta.poolIndex);
			writer.WriteI32(meta.nextJointIndexA);
			writer.WriteI32(meta.nextJointIndexB);
			writer.WriteU32(meta.generation);
			writer.WriteBool(meta.active);
			writer.WriteU32((uint32)(uint16)meta.flags);
			writer.WriteFloat(meta.breakForce);
			writer.WriteFloat(meta.breakTorque);
			writer.WriteFloat(meta.reactionForce);
			writer.WriteFloat(meta.reactionTorque);
		}

		writer.WriteI32(joints.distanceJoints.Count);
		for (int i = 0; i < joints.distanceJoints.Count; i++)
		{
			var joint = ref joints.distanceJoints[i];
			writer.WriteVector(joint.localAnchorA);
			writer.WriteVector(joint.localAnchorB);
			writer.WriteVector(joint.worldAnchorB);
			writer.WriteFloat(joint.minLength);
			writer.WriteFloat(joint.maxLength);
			writer.WriteFloat(joint.restLength);
			writer.WriteFloat(joint.frequency);
			writer.WriteFloat(joint.dampingRatio);
			writer.WriteFloat(joint.impulse);
			writer.WriteFloat(joint.reactionImpulse);
			writer.WriteFloat(joint.stiffness);
			writer.WriteFloat(joint.damping);
		}

		writer.WriteI32(joints.revoluteJoints.Count);
		for (int i = 0; i < joints.revoluteJoints.Count; i++)
		{
			var joint = ref joints.revoluteJoints[i];
			writer.WriteVector(joint.localAnchorA);
			writer.WriteVector(joint.localAnchorB);
			writer.WriteVector(joint.worldAnchorB);
			writer.WriteFloat(joint.referenceAngle);
			writer.WriteFloat(joint.lowerAngle);
			writer.WriteFloat(joint.upperAngle);
			writer.WriteFloat(joint.motorSpeed);
			writer.WriteFloat(joint.maxMotorTorque);
			writer.WriteFloat(joint.frequency);
			writer.WriteFloat(joint.dampingRatio);
			writer.WriteVector(joint.pointImpulse);
			writer.WriteFloat(joint.lowerImpulse);
			writer.WriteFloat(joint.upperImpulse);
			writer.WriteFloat(joint.motorImpulse);
			writer.WriteFloat(joint.reactionImpulse);
			writer.WriteFloat(joint.reactionTorqueImpulse);
			writer.WriteFloat(joint.motorStiffness);
			writer.WriteFloat(joint.motorDamping);
			writer.WriteFloat(joint.motorTarget);
		}

		writer.WriteI32(joints.prismaticJoints.Count);
		for (int i = 0; i < joints.prismaticJoints.Count; i++)
		{
			var joint = ref joints.prismaticJoints[i];
			writer.WriteVector(joint.localAnchorA);
			writer.WriteVector(joint.localAnchorB);
			writer.WriteVector(joint.worldAnchorB);
			writer.WriteVector(joint.localAxisA);
			writer.WriteFloat(joint.referenceAngle);
			writer.WriteFloat(joint.lowerTranslation);
			writer.WriteFloat(joint.upperTranslation);
			writer.WriteFloat(joint.motorSpeed);
			writer.WriteFloat(joint.maxMotorForce);
			writer.WriteFloat(joint.perpImpulse);
			writer.WriteFloat(joint.angularImpulse);
			writer.WriteFloat(joint.lowerImpulse);
			writer.WriteFloat(joint.upperImpulse);
			writer.WriteFloat(joint.motorImpulse);
			writer.WriteFloat(joint.reactionImpulse);
			writer.WriteFloat(joint.reactionTorqueImpulse);
			writer.WriteFloat(joint.motorStiffness);
			writer.WriteFloat(joint.motorDamping);
			writer.WriteFloat(joint.motorTarget);
		}

		writer.WriteI32(joints.wheelJoints.Count);
		for (int i = 0; i < joints.wheelJoints.Count; i++)
		{
			var joint = ref joints.wheelJoints[i];
			writer.WriteVector(joint.localAnchorA);
			writer.WriteVector(joint.localAnchorB);
			writer.WriteVector(joint.worldAnchorB);
			writer.WriteVector(joint.localAxisA);
			writer.WriteFloat(joint.frequency);
			writer.WriteFloat(joint.dampingRatio);
			writer.WriteFloat(joint.motorSpeed);
			writer.WriteFloat(joint.maxMotorTorque);
			writer.WriteFloat(joint.perpImpulse);
			writer.WriteFloat(joint.springImpulse);
			writer.WriteFloat(joint.motorImpulse);
			writer.WriteFloat(joint.reactionImpulse);
			writer.WriteFloat(joint.reactionTorqueImpulse);
		}

		writer.WriteI32(joints.mouseJoints.Count);
		for (int i = 0; i < joints.mouseJoints.Count; i++)
		{
			var joint = ref joints.mouseJoints[i];
			writer.WriteVector(joint.localAnchorA);
			writer.WriteVector(joint.target);
			writer.WriteFloat(joint.maxForce);
			writer.WriteFloat(joint.frequency);
			writer.WriteFloat(joint.dampingRatio);
			writer.WriteVector(joint.pointImpulse);
			writer.WriteFloat(joint.reactionImpulse);
		}

		writer.WriteI32(joints.auxJoints.Count);
		for (int i = 0; i < joints.auxJoints.Count; i++)
		{
			var joint = ref joints.auxJoints[i];
			writer.WriteFloat(joint.referenceAngle);
			writer.WriteFloat(joint.restAngle);
			writer.WriteFloat(joint.lowerAngle);
			writer.WriteFloat(joint.upperAngle);
			writer.WriteFloat(joint.motorSpeed);
			writer.WriteFloat(joint.maxMotorTorque);
			writer.WriteFloat(joint.frequency);
			writer.WriteFloat(joint.dampingRatio);
			writer.WriteFloat(joint.springImpulse);
			writer.WriteFloat(joint.lowerImpulse);
			writer.WriteFloat(joint.upperImpulse);
			writer.WriteFloat(joint.motorImpulse);
			writer.WriteFloat(joint.reactionTorqueImpulse);
		}

		writer.WriteI32(joints.weldJoints.Count);
		for (int i = 0; i < joints.weldJoints.Count; i++)
		{
			var joint = ref joints.weldJoints[i];
			writer.WriteVector(joint.localAnchorA);
			writer.WriteVector(joint.localAnchorB);
			writer.WriteVector(joint.worldAnchorB);
			writer.WriteFloat(joint.referenceAngle);
			writer.WriteFloat(joint.stiffness);
			writer.WriteFloat(joint.damping);
			writer.WriteVector(joint.pointImpulse);
			writer.WriteFloat(joint.angularImpulse);
			writer.WriteFloat(joint.reactionImpulse);
			writer.WriteFloat(joint.reactionTorqueImpulse);
		}

		writer.WriteI32(joints.frictionJoints.Count);
		for (int i = 0; i < joints.frictionJoints.Count; i++)
		{
			var joint = ref joints.frictionJoints[i];
			writer.WriteVector(joint.localAnchorA);
			writer.WriteVector(joint.localAnchorB);
			writer.WriteVector(joint.worldAnchorB);
			writer.WriteFloat(joint.maxForce);
			writer.WriteFloat(joint.maxTorque);
			writer.WriteVector(joint.linearImpulse);
			writer.WriteFloat(joint.angularImpulse);
			writer.WriteFloat(joint.reactionImpulse);
			writer.WriteFloat(joint.reactionTorqueImpulse);
		}

		writer.WriteI32(joints.motorJoints.Count);
		for (int i = 0; i < joints.motorJoints.Count; i++)
		{
			var joint = ref joints.motorJoints[i];
			writer.WriteVector(joint.linearOffset);
			writer.WriteFloat(joint.angularOffset);
			writer.WriteFloat(joint.correctionFactor);
			writer.WriteFloat(joint.maxForce);
			writer.WriteFloat(joint.maxTorque);
			writer.WriteVector(joint.linearImpulse);
			writer.WriteFloat(joint.angularImpulse);
			writer.WriteFloat(joint.reactionImpulse);
			writer.WriteFloat(joint.reactionTorqueImpulse);
		}

		writer.WriteI32(joints.pulleyJoints.Count);
		for (int i = 0; i < joints.pulleyJoints.Count; i++)
		{
			var joint = ref joints.pulleyJoints[i];
			writer.WriteVector(joint.groundAnchorA);
			writer.WriteVector(joint.groundAnchorB);
			writer.WriteVector(joint.localAnchorA);
			writer.WriteVector(joint.localAnchorB);
			writer.WriteFloat(joint.lengthA);
			writer.WriteFloat(joint.lengthB);
			writer.WriteFloat(joint.ratio);
			writer.WriteFloat(joint.constant);
			writer.WriteFloat(joint.impulse);
			writer.WriteFloat(joint.reactionImpulse);
		}

		// Gear references are serialized as full JointIds (index + generation), so
		// a restored gear names exactly the same two joints.
		writer.WriteI32(joints.gearJoints.Count);
		for (int i = 0; i < joints.gearJoints.Count; i++)
		{
			var joint = ref joints.gearJoints[i];
			writer.WriteU32(joint.jointA.index);
			writer.WriteU32(joint.jointA.generation);
			writer.WriteU32(joint.jointB.index);
			writer.WriteU32(joint.jointB.generation);
			writer.WriteFloat(joint.ratio);
			writer.WriteFloat(joint.constant);
			writer.WriteFloat(joint.impulse);
			writer.WriteFloat(joint.reactionImpulse);
		}

		writer.WriteI32(joints.grooveJoints.Count);
		for (int i = 0; i < joints.grooveJoints.Count; i++)
		{
			var joint = ref joints.grooveJoints[i];
			writer.WriteVector(joint.localAnchorA);
			writer.WriteVector(joint.localGrooveB);
			writer.WriteVector(joint.localAnchorB);
			writer.WriteVector(joint.worldAnchorB);
			writer.WriteFloat(joint.perpImpulse);
			writer.WriteFloat(joint.axialImpulse);
			writer.WriteFloat(joint.reactionImpulse);
		}

		// The latched tooth is solver state, so it is serialized with the tuning
		// values to keep rollback bit-exact.
		writer.WriteI32(joints.ratchetJoints.Count);
		for (int i = 0; i < joints.ratchetJoints.Count; i++)
		{
			var joint = ref joints.ratchetJoints[i];
			writer.WriteFloat(joint.referenceAngle);
			writer.WriteFloat(joint.pitch);
			writer.WriteFloat(joint.phase);
			writer.WriteFloat(joint.toothAngle);
			writer.WriteFloat(joint.impulse);
			writer.WriteFloat(joint.reactionTorqueImpulse);
		}

		writer.WriteI32(joints.genericJoints.Count);
		for (int i = 0; i < joints.genericJoints.Count; i++)
		{
			var joint = ref joints.genericJoints[i];
			writer.WriteVector(joint.localAnchorA);
			writer.WriteVector(joint.localAnchorB);
			writer.WriteVector(joint.worldAnchorB);
			writer.WriteFloat(joint.referenceAngle);
			WriteGenericAxis(writer, joint.linearX);
			WriteGenericAxis(writer, joint.linearY);
			WriteGenericAxis(writer, joint.angular);
			writer.WriteVector(joint.linearImpulse);
			writer.WriteFloat(joint.angularImpulse);
			writer.WriteFloat(joint.reactionImpulse);
			writer.WriteFloat(joint.reactionTorqueImpulse);
		}

		writer.WriteI32List(joints.freeMetas);
		writer.WriteI32List(joints.freeDistanceJoints);
		writer.WriteI32List(joints.freeRevoluteJoints);
		writer.WriteI32List(joints.freePrismaticJoints);
		writer.WriteI32List(joints.freeWheelJoints);
		writer.WriteI32List(joints.freeMouseJoints);
		writer.WriteI32List(joints.freeAuxJoints);
		writer.WriteI32List(joints.freeWeldJoints);
		writer.WriteI32List(joints.freeFrictionJoints);
		writer.WriteI32List(joints.freeMotorJoints);
		writer.WriteI32List(joints.freePulleyJoints);
		writer.WriteI32List(joints.freeGearJoints);
		writer.WriteI32List(joints.freeGrooveJoints);
		writer.WriteI32List(joints.freeRatchetJoints);
		writer.WriteI32List(joints.freeGenericJoints);

		writer.WriteI32(warmStart.Count);
		for (int i = 0; i < warmStart.Count; i++)
		{
			writer.WriteU64(warmStart[i].pairKey);
			writer.WriteU64(warmStart[i].subKey);
			writer.WriteU32(warmStart[i].featureId);
			writer.WriteVector(warmStart[i].position);
			writer.WriteFloat(warmStart[i].normalImpulse);
			writer.WriteFloat(warmStart[i].tangentImpulse);
		}

		writer.WriteI32((int32)pairs.Count);
		for (let pair in pairs)
		{
			writer.WriteU32(pair.slotA);
			writer.WriteU32(pair.generationA);
			writer.WriteI32(pair.colliderA);
			writer.WriteU32(pair.tokenA);
			writer.WriteU32(pair.slotB);
			writer.WriteU32(pair.generationB);
			writer.WriteI32(pair.colliderB);
			writer.WriteU32(pair.tokenB);
			writer.WriteBool(pair.isSensor);
		}

		// Identity tokens ride along so handles keep their tokens across restore.
		for (uint32 token in storage.tokens)
			writer.WriteU32(token);
		for (uint32 token in shapes.tokens)
			writer.WriteU32(token);
		for (uint32 token in joints.tokens)
			writer.WriteU32(token);
	}

	public static bool Restore(BodyStorage storage, ShapeStorage shapes, JointStorage joints, out uint64 tickCount, List<WarmStartImpulse> warmStart, List<PairState> pairs, Span<uint8> buffer)
	{
		tickCount = 0;

		Reader reader = .(buffer);

		uint32 magic;
		if (!reader.ReadU32(out magic) || magic != Magic)
			return false;

		uint32 version;
		if (!reader.ReadU32(out version) || version != FormatVersion)
			return false;

		if (!reader.ReadU64(out tickCount))
			return false;

		int slotCount;
		if (!reader.ReadI32(out slotCount) || slotCount < 0)
			return false;

		storage.ResizeSlotCount(slotCount);
		for (int i = 0; i < slotCount; i++)
		{
			bool active;
			uint32 generation;
			uint8 flags;
			uint8 massMode;
			uint8 motion;
			bool hasTarget;
			Vector2D targetPosition;
			float targetRotation;
			int colliderType;
			Vector2D position;
			Vector2D prevPosition;
			Vector2D velocity;
			float rotation;
			float prevRotation;
			float angularVelocity;
			float mass;
			float invMass;
			float inertia;
			float invInertia;
			Vector2D centerOfMass;
			float gravityScale;
			float linearDamping;
			float angularDamping;
			BodyExtras extra = .();
			int extraOverrides;
			Vector2D force;
			float torque;
			float sleepTimer;
			AABB bodyAABB;
			BodyTransform front;
			BodyTransform back;

			if (!reader.ReadBool(out active))
				return false;
			if (!reader.ReadU32(out generation))
				return false;
			if (!reader.ReadU8(out flags))
				return false;
			if (!reader.ReadU8(out massMode))
				return false;
			if (!reader.ReadU8(out motion))
				return false;
			if (!reader.ReadBool(out hasTarget))
				return false;
			if (!reader.ReadVector(out targetPosition))
				return false;
			if (!reader.ReadFloat(out targetRotation))
				return false;
			if (!reader.ReadI32(out colliderType))
				return false;
			if (!reader.ReadVector(out position))
				return false;
			if (!reader.ReadVector(out prevPosition))
				return false;
			if (!reader.ReadVector(out velocity))
				return false;
			if (!reader.ReadFloat(out rotation))
				return false;
			if (!reader.ReadFloat(out prevRotation))
				return false;
			if (!reader.ReadFloat(out angularVelocity))
				return false;
			if (!reader.ReadFloat(out mass))
				return false;
			if (!reader.ReadFloat(out invMass))
				return false;
			if (!reader.ReadFloat(out inertia))
				return false;
			if (!reader.ReadFloat(out invInertia))
				return false;
			if (!reader.ReadVector(out centerOfMass))
				return false;
			if (!reader.ReadFloat(out gravityScale))
				return false;
			if (!reader.ReadFloat(out linearDamping))
				return false;
			if (!reader.ReadFloat(out angularDamping))
				return false;
			if (!reader.ReadFloat(out extra.additionalMass))
				return false;
			if (!reader.ReadFloat(out extra.maxLinearSpeed))
				return false;
			if (!reader.ReadFloat(out extra.maxAngularSpeed))
				return false;
			if (!reader.ReadI32(out extraOverrides))
				return false;
			extra.massOverrides = (uint8)extraOverrides;
			int disallowSleep;
			if (!reader.ReadI32(out disallowSleep))
				return false;
			extra.disallowSleep = disallowSleep != 0;
			if (!reader.ReadFloat(out extra.sleepLinearSpeed))
				return false;
			if (!reader.ReadFloat(out extra.sleepAngularSpeed))
				return false;
			if (!reader.ReadFloat(out extra.sleepTime))
				return false;
			if (!reader.ReadU32(out extra.ignoredEffectors))
				return false;
			uint32 targetDelay;
			if (!reader.ReadU32(out targetDelay))
				return false;
			extra.targetDelay = (int32)targetDelay;
			bool teleported;
			if (!reader.ReadBool(out teleported))
				return false;
			if (!reader.ReadVector(out force))
				return false;
			if (!reader.ReadFloat(out torque))
				return false;
			if (!reader.ReadFloat(out sleepTimer))
				return false;
			if (!reader.ReadAABB(out bodyAABB))
				return false;
			if (!reader.ReadTransform(out front))
				return false;
			if (!reader.ReadTransform(out back))
				return false;

			storage.active[i] = active;
			storage.generations[i] = generation;
			storage.flags[i] = (BodyFlags)flags;
			storage.massModes[i] = (MassMode)massMode;
			storage.motions[i] = (BodyMotion)motion;
			storage.hasTargets[i] = hasTarget;
			storage.targetPositions[i] = targetPosition;
			storage.targetRotations[i] = targetRotation;
			storage.colliderTypes[i] = (ColliderType)colliderType;
			storage.positions[i] = position;
			storage.prevPositions[i] = prevPosition;
			storage.velocities[i] = velocity;
			storage.rotations[i] = rotation;
			storage.prevRotations[i] = prevRotation;
			storage.angularVelocities[i] = angularVelocity;
			storage.masses[i] = mass;
			storage.invMasses[i] = invMass;
			storage.inertias[i] = inertia;
			storage.invInertias[i] = invInertia;
			storage.centersOfMass[i] = centerOfMass;
			storage.gravityScales[i] = gravityScale;
			storage.linearDampings[i] = linearDamping;
			storage.angularDampings[i] = angularDamping;
			storage.extras[i] = extra;
			storage.forces[i] = force;
			storage.torques[i] = torque;
			storage.sleepTimers[i] = sleepTimer;
			storage.bodyAABBs[i] = bodyAABB;
			storage.frontBuffer[i] = front;
			storage.backBuffer[i] = back;
			storage.teleported[i] = teleported;
		}

		if (!ReadI32List(ref reader, storage.freeSlots))
			return false;
		if (!ReadI32List(ref reader, storage.firstJointIndices))
			return false;

		int circleCount;
		if (!reader.ReadI32(out circleCount) || circleCount < 0)
			return false;
		shapes.circles.Resize(circleCount);
		for (int i = 0; i < circleCount; i++)
		{
			float radius;
			Vector2D offset;
			float restitution;
			float friction;
			if (!reader.ReadFloat(out radius))
				return false;
			if (!reader.ReadVector(out offset))
				return false;
			if (!reader.ReadFloat(out restitution))
				return false;
			if (!reader.ReadFloat(out friction))
				return false;

			CircleShape circle = .(0.0f);
			circle.radius = radius;
			circle.offset = offset;
			circle.restitution = restitution;
			circle.friction = friction;
			shapes.circles[i] = circle;
		}

		int boxCount;
		if (!reader.ReadI32(out boxCount) || boxCount < 0)
			return false;
		shapes.boxes.Resize(boxCount);
		for (int i = 0; i < boxCount; i++)
		{
			Vector2D halfExtents;
			Vector2D offset;
			float restitution;
			float friction;
			if (!reader.ReadVector(out halfExtents))
				return false;
			if (!reader.ReadVector(out offset))
				return false;
			if (!reader.ReadFloat(out restitution))
				return false;
			if (!reader.ReadFloat(out friction))
				return false;

			BoxShape shape = .(0.0f, 0.0f);
			shape.halfExtents = halfExtents;
			shape.offset = offset;
			shape.restitution = restitution;
			shape.friction = friction;
			shapes.boxes[i] = shape;
		}

		int capsuleCount;
		if (!reader.ReadI32(out capsuleCount) || capsuleCount < 0)
			return false;
		shapes.capsules.Resize(capsuleCount);
		for (int i = 0; i < capsuleCount; i++)
		{
			Vector2D p1;
			Vector2D p2;
			float radius;
			float restitution;
			float friction;
			if (!reader.ReadVector(out p1))
				return false;
			if (!reader.ReadVector(out p2))
				return false;
			if (!reader.ReadFloat(out radius))
				return false;
			if (!reader.ReadFloat(out restitution))
				return false;
			if (!reader.ReadFloat(out friction))
				return false;

			CapsuleShape capsule = .(p1, p2, radius, restitution, friction);
			shapes.capsules[i] = capsule;
		}

		int polygonShapeCount;
		if (!reader.ReadI32(out polygonShapeCount) || polygonShapeCount < 0)
			return false;
		shapes.polygons.Resize(polygonShapeCount);
		for (int i = 0; i < polygonShapeCount; i++)
		{
			int vertexCount;
			if (!reader.ReadI32(out vertexCount) || vertexCount < 0 || vertexCount > PolygonShape.MaxVertices)
				return false;

			PolygonShape polygon = default;
			polygon.count = vertexCount;
			for (int v = 0; v < vertexCount; v++)
			{
				Vector2D vertex;
				Vector2D normal;
				if (!reader.ReadVector(out vertex))
					return false;
				if (!reader.ReadVector(out normal))
					return false;
				polygon.vertices[v] = vertex;
				polygon.normals[v] = normal;
			}

			float restitution;
			float friction;
			if (!reader.ReadFloat(out restitution))
				return false;
			if (!reader.ReadFloat(out friction))
				return false;
			float polygonRadius;
			if (!reader.ReadFloat(out polygonRadius))
				return false;
			polygon.restitution = restitution;
			polygon.friction = friction;
			polygon.radius = polygonRadius;
			shapes.polygons[i] = polygon;
		}

		int segmentCount;
		if (!reader.ReadI32(out segmentCount) || segmentCount < 0)
			return false;
		shapes.segments.Resize(segmentCount);
		for (int i = 0; i < segmentCount; i++)
		{
			Vector2D p1;
			Vector2D p2;
			Vector2D ghostPrev;
			Vector2D ghostNext;
			bool hasGhostVertices;
			bool isOneSided;
			float restitution;
			float friction;
			if (!reader.ReadVector(out p1))
				return false;
			if (!reader.ReadVector(out p2))
				return false;
			if (!reader.ReadVector(out ghostPrev))
				return false;
			if (!reader.ReadVector(out ghostNext))
				return false;
			if (!reader.ReadBool(out hasGhostVertices))
				return false;
			if (!reader.ReadBool(out isOneSided))
				return false;
			if (!reader.ReadFloat(out restitution))
				return false;
			if (!reader.ReadFloat(out friction))
				return false;

			SegmentShape segment = .(p1, p2, restitution, friction, isOneSided, hasGhostVertices, ghostPrev, ghostNext);
			shapes.segments[i] = segment;
		}

		int chainCount;
		if (!reader.ReadI32(out chainCount) || chainCount < 0)
			return false;
		shapes.chains.Resize(chainCount);
		for (int i = 0; i < chainCount; i++)
		{
			int start;
			int count;
			bool loop;
			bool isTwoSided;
			float restitution;
			float friction;
			if (!reader.ReadI32(out start))
				return false;
			if (!reader.ReadI32(out count))
				return false;
			if (!reader.ReadBool(out loop))
				return false;
			if (!reader.ReadBool(out isTwoSided))
				return false;
			if (!reader.ReadFloat(out restitution))
				return false;
			if (!reader.ReadFloat(out friction))
				return false;

			ChainShape chain = default;
			chain.vertices = shapes.chainVertices;
			chain.start = start;
			chain.count = count;
			chain.loop = loop;
			chain.isTwoSided = isTwoSided;
			chain.restitution = restitution;
			chain.friction = friction;
			shapes.chains[i] = chain;
		}

		int metaCount;
		if (!reader.ReadI32(out metaCount) || metaCount < 0)
			return false;
		shapes.metas.Resize(metaCount);
		for (int i = 0; i < metaCount; i++)
		{
			int type;
			uint32 categoryBits;
			uint32 maskBits;
			int groupIndex;
			float restitution;
			float friction;
			float density;
			int bodyIndex;
			int nextShapeIndex;
			int poolIndex;
			uint32 generation;
			bool active;
			bool isSensor;
			int colliderIndex;
			float localRotation;
			int frictionCombine;
			int restitutionCombine;
			bool reportContacts;
			float forceThreshold;

			if (!reader.ReadI32(out type))
				return false;
			if (!reader.ReadU32(out categoryBits))
				return false;
			if (!reader.ReadU32(out maskBits))
				return false;
			if (!reader.ReadI32(out groupIndex))
				return false;
			if (!reader.ReadFloat(out restitution))
				return false;
			if (!reader.ReadFloat(out friction))
				return false;
			if (!reader.ReadFloat(out density))
				return false;
			if (!reader.ReadI32(out bodyIndex))
				return false;
			if (!reader.ReadI32(out nextShapeIndex))
				return false;
			if (!reader.ReadI32(out poolIndex))
				return false;
			if (!reader.ReadU32(out generation))
				return false;
			if (!reader.ReadBool(out active))
				return false;
			if (!reader.ReadBool(out isSensor))
				return false;
			if (!reader.ReadI32(out colliderIndex))
				return false;
			if (!reader.ReadFloat(out localRotation))
				return false;
			if (!reader.ReadI32(out frictionCombine))
				return false;
			if (!reader.ReadI32(out restitutionCombine))
				return false;
			if (frictionCombine < 0 || frictionCombine > 3 || restitutionCombine < 0 || restitutionCombine > 3)
				return false;
			if (!reader.ReadBool(out reportContacts))
				return false;
			if (!reader.ReadFloat(out forceThreshold))
				return false;
			Vector2D oneWayDirection;
			float oneWayCos;
			float surfaceSpeed;
			if (!reader.ReadVector(out oneWayDirection))
				return false;
			if (!reader.ReadFloat(out oneWayCos))
				return false;
			if (!reader.ReadFloat(out surfaceSpeed))
				return false;
			Effector2D effector = .();
			uint8 effectorType;
			uint8 effectorFalloff;
			if (!reader.ReadU8(out effectorType) || effectorType > (uint8)EffectorType.Fluid)
				return false;
			if (!reader.ReadU32(out effector.layers) || !reader.ReadVector(out effector.vector) || !reader.ReadFloat(out effector.strength))
				return false;
			if (!reader.ReadU8(out effectorFalloff) || effectorFalloff > (uint8)EffectorFalloff.InverseSquare)
				return false;
			if (!reader.ReadFloat(out effector.distance) || !reader.ReadBool(out effector.massIndependent))
				return false;
			if (!reader.ReadFloat(out effector.linearDrag) || !reader.ReadFloat(out effector.angularDrag) || !reader.ReadFloat(out effector.surfaceLevel))
				return false;
			effector.type = (EffectorType)effectorType;
			effector.falloff = (EffectorFalloff)effectorFalloff;

			var meta = ref shapes.metas[i];
			meta.frictionCombine = (CombineRule)frictionCombine;
			meta.restitutionCombine = (CombineRule)restitutionCombine;
			meta.colliderIndex = colliderIndex;
			meta.reportContacts = reportContacts;
			meta.forceThreshold = forceThreshold;
			meta.oneWayDirection = oneWayDirection;
			meta.oneWayCos = oneWayCos;
			meta.surfaceSpeed = surfaceSpeed;
			meta.effector = effector;
			meta.localRotation = localRotation;
			meta.type = (ColliderType)type;
			meta.filter = .(categoryBits, maskBits, (int32)groupIndex);
			meta.restitution = restitution;
			meta.friction = friction;
			meta.density = density;
			meta.bodyIndex = bodyIndex;
			meta.nextShapeIndex = nextShapeIndex;
			meta.poolIndex = poolIndex;
			meta.generation = generation;
			meta.active = active;
			meta.isSensor = isSensor;
		}

		if (!ReadI32List(ref reader, shapes.firstShapeIndices))
			return false;
		if (!ReadI32List(ref reader, shapes.nextColliderIndices))
			return false;

		int chainVertexCount;
		if (!reader.ReadI32(out chainVertexCount) || chainVertexCount < 0)
			return false;
		shapes.chainVertices.Resize(chainVertexCount);
		for (int i = 0; i < chainVertexCount; i++)
		{
			Vector2D vertex;
			if (!reader.ReadVector(out vertex))
				return false;
			shapes.chainVertices[i] = vertex;
		}

		if (!ReadI32List(ref reader, shapes.freeMetas))
			return false;
		if (!ReadI32List(ref reader, shapes.freeCircles))
			return false;
		if (!ReadI32List(ref reader, shapes.freeBoxes))
			return false;
		if (!ReadI32List(ref reader, shapes.freeCapsules))
			return false;
		if (!ReadI32List(ref reader, shapes.freePolygons))
			return false;
		if (!ReadI32List(ref reader, shapes.freeSegments))
			return false;
		if (!ReadI32List(ref reader, shapes.freeChains))
			return false;
		if (!ReadI32List(ref reader, shapes.freeChainStarts))
			return false;
		if (!ReadI32List(ref reader, shapes.freeChainCounts))
			return false;

		int jointMetaCount;
		if (!reader.ReadI32(out jointMetaCount) || jointMetaCount < 0)
			return false;
		joints.metas.Resize(jointMetaCount);
		for (int i = 0; i < jointMetaCount; i++)
		{
			uint8 type;
			uint32 bodyAIndex;
			uint32 bodyAGeneration;
			uint32 bodyBIndex;
			uint32 bodyBGeneration;
			int poolIndex;
			int nextJointIndexA;
			int nextJointIndexB;
			uint32 generation;
			bool active;
			uint32 flags;
			float breakForce;
			float breakTorque;
			float reactionForce;
			float reactionTorque;

			if (!reader.ReadU8(out type))
				return false;
			if (!reader.ReadU32(out bodyAIndex))
				return false;
			if (!reader.ReadU32(out bodyAGeneration))
				return false;
			if (!reader.ReadU32(out bodyBIndex))
				return false;
			if (!reader.ReadU32(out bodyBGeneration))
				return false;
			if (!reader.ReadI32(out poolIndex))
				return false;
			if (!reader.ReadI32(out nextJointIndexA))
				return false;
			if (!reader.ReadI32(out nextJointIndexB))
				return false;
			if (!reader.ReadU32(out generation))
				return false;
			if (!reader.ReadBool(out active))
				return false;
			if (!reader.ReadU32(out flags))
				return false;
			if (!reader.ReadFloat(out breakForce))
				return false;
			if (!reader.ReadFloat(out breakTorque))
				return false;
			if (!reader.ReadFloat(out reactionForce))
				return false;
			if (!reader.ReadFloat(out reactionTorque))
				return false;

			var meta = ref joints.metas[i];
			meta.type = (JointType)type;
			meta.bodyA = .(bodyAIndex, bodyAGeneration);
			meta.bodyB = .(bodyBIndex, bodyBGeneration);
			meta.poolIndex = poolIndex;
			meta.nextJointIndexA = nextJointIndexA;
			meta.nextJointIndexB = nextJointIndexB;
			meta.generation = generation;
			meta.active = active;
			meta.flags = (JointFlags)(uint16)flags;
			meta.breakForce = breakForce;
			meta.breakTorque = breakTorque;
			meta.reactionForce = reactionForce;
			meta.reactionTorque = reactionTorque;
		}

		int distanceCount;
		if (!reader.ReadI32(out distanceCount) || distanceCount < 0)
			return false;
		joints.distanceJoints.Resize(distanceCount);
		for (int i = 0; i < distanceCount; i++)
		{
			Vector2D localAnchorA;
			Vector2D localAnchorB;
			Vector2D worldAnchorB;
			float minLength;
			float maxLength;
			float restLength;
			float frequency;
			float dampingRatio;
			float impulse;
			float reactionImpulse;

			if (!reader.ReadVector(out localAnchorA))
				return false;
			if (!reader.ReadVector(out localAnchorB))
				return false;
			if (!reader.ReadVector(out worldAnchorB))
				return false;
			if (!reader.ReadFloat(out minLength))
				return false;
			if (!reader.ReadFloat(out maxLength))
				return false;
			if (!reader.ReadFloat(out restLength))
				return false;
			if (!reader.ReadFloat(out frequency))
				return false;
			if (!reader.ReadFloat(out dampingRatio))
				return false;
			if (!reader.ReadFloat(out impulse))
				return false;
			if (!reader.ReadFloat(out reactionImpulse))
				return false;

			DistanceJoint joint = default;
			joint.localAnchorA = localAnchorA;
			joint.localAnchorB = localAnchorB;
			joint.worldAnchorB = worldAnchorB;
			joint.minLength = minLength;
			joint.maxLength = maxLength;
			joint.restLength = restLength;
			joint.frequency = frequency;
			joint.dampingRatio = dampingRatio;
			joint.impulse = impulse;
			joint.reactionImpulse = reactionImpulse;
			if (!reader.ReadFloat(out joint.stiffness) || !reader.ReadFloat(out joint.damping))
				return false;
			joints.distanceJoints[i] = joint;
		}

		int revoluteCount;
		if (!reader.ReadI32(out revoluteCount) || revoluteCount < 0)
			return false;
		joints.revoluteJoints.Resize(revoluteCount);
		for (int i = 0; i < revoluteCount; i++)
		{
			Vector2D localAnchorA;
			Vector2D localAnchorB;
			Vector2D worldAnchorB;
			float referenceAngle;
			float lowerAngle;
			float upperAngle;
			float motorSpeed;
			float maxMotorTorque;
			float frequency;
			float dampingRatio;
			Vector2D pointImpulse;
			float lowerImpulse;
			float upperImpulse;
			float motorImpulse;
			float reactionImpulse;
			float reactionTorqueImpulse;

			if (!reader.ReadVector(out localAnchorA))
				return false;
			if (!reader.ReadVector(out localAnchorB))
				return false;
			if (!reader.ReadVector(out worldAnchorB))
				return false;
			if (!reader.ReadFloat(out referenceAngle))
				return false;
			if (!reader.ReadFloat(out lowerAngle))
				return false;
			if (!reader.ReadFloat(out upperAngle))
				return false;
			if (!reader.ReadFloat(out motorSpeed))
				return false;
			if (!reader.ReadFloat(out maxMotorTorque))
				return false;
			if (!reader.ReadFloat(out frequency))
				return false;
			if (!reader.ReadFloat(out dampingRatio))
				return false;
			if (!reader.ReadVector(out pointImpulse))
				return false;
			if (!reader.ReadFloat(out lowerImpulse))
				return false;
			if (!reader.ReadFloat(out upperImpulse))
				return false;
			if (!reader.ReadFloat(out motorImpulse))
				return false;
			if (!reader.ReadFloat(out reactionImpulse))
				return false;
			if (!reader.ReadFloat(out reactionTorqueImpulse))
				return false;

			RevoluteJoint joint = default;
			joint.localAnchorA = localAnchorA;
			joint.localAnchorB = localAnchorB;
			joint.worldAnchorB = worldAnchorB;
			joint.referenceAngle = referenceAngle;
			joint.lowerAngle = lowerAngle;
			joint.upperAngle = upperAngle;
			joint.motorSpeed = motorSpeed;
			joint.maxMotorTorque = maxMotorTorque;
			joint.frequency = frequency;
			joint.dampingRatio = dampingRatio;
			joint.pointImpulse = pointImpulse;
			joint.lowerImpulse = lowerImpulse;
			joint.upperImpulse = upperImpulse;
			joint.motorImpulse = motorImpulse;
			joint.reactionImpulse = reactionImpulse;
			joint.reactionTorqueImpulse = reactionTorqueImpulse;
			if (!reader.ReadFloat(out joint.motorStiffness) || !reader.ReadFloat(out joint.motorDamping) || !reader.ReadFloat(out joint.motorTarget))
				return false;
			joints.revoluteJoints[i] = joint;
		}

		int prismaticCount;
		if (!reader.ReadI32(out prismaticCount) || prismaticCount < 0)
			return false;
		joints.prismaticJoints.Resize(prismaticCount);
		for (int i = 0; i < prismaticCount; i++)
		{
			Vector2D localAnchorA;
			Vector2D localAnchorB;
			Vector2D worldAnchorB;
			Vector2D localAxisA;
			float referenceAngle;
			float lowerTranslation;
			float upperTranslation;
			float motorSpeed;
			float maxMotorForce;
			float perpImpulse;
			float angularImpulse;
			float lowerImpulse;
			float upperImpulse;
			float motorImpulse;
			float reactionImpulse;
			float reactionTorqueImpulse;

			if (!reader.ReadVector(out localAnchorA))
				return false;
			if (!reader.ReadVector(out localAnchorB))
				return false;
			if (!reader.ReadVector(out worldAnchorB))
				return false;
			if (!reader.ReadVector(out localAxisA))
				return false;
			if (!reader.ReadFloat(out referenceAngle))
				return false;
			if (!reader.ReadFloat(out lowerTranslation))
				return false;
			if (!reader.ReadFloat(out upperTranslation))
				return false;
			if (!reader.ReadFloat(out motorSpeed))
				return false;
			if (!reader.ReadFloat(out maxMotorForce))
				return false;
			if (!reader.ReadFloat(out perpImpulse))
				return false;
			if (!reader.ReadFloat(out angularImpulse))
				return false;
			if (!reader.ReadFloat(out lowerImpulse))
				return false;
			if (!reader.ReadFloat(out upperImpulse))
				return false;
			if (!reader.ReadFloat(out motorImpulse))
				return false;
			if (!reader.ReadFloat(out reactionImpulse))
				return false;
			if (!reader.ReadFloat(out reactionTorqueImpulse))
				return false;

			PrismaticJoint joint = default;
			joint.localAnchorA = localAnchorA;
			joint.localAnchorB = localAnchorB;
			joint.worldAnchorB = worldAnchorB;
			joint.localAxisA = localAxisA;
			joint.referenceAngle = referenceAngle;
			joint.lowerTranslation = lowerTranslation;
			joint.upperTranslation = upperTranslation;
			joint.motorSpeed = motorSpeed;
			joint.maxMotorForce = maxMotorForce;
			joint.perpImpulse = perpImpulse;
			joint.angularImpulse = angularImpulse;
			joint.lowerImpulse = lowerImpulse;
			joint.upperImpulse = upperImpulse;
			joint.motorImpulse = motorImpulse;
			joint.reactionImpulse = reactionImpulse;
			joint.reactionTorqueImpulse = reactionTorqueImpulse;
			if (!reader.ReadFloat(out joint.motorStiffness) || !reader.ReadFloat(out joint.motorDamping) || !reader.ReadFloat(out joint.motorTarget))
				return false;
			joints.prismaticJoints[i] = joint;
		}

		int wheelCount;
		if (!reader.ReadI32(out wheelCount) || wheelCount < 0)
			return false;
		joints.wheelJoints.Resize(wheelCount);
		for (int i = 0; i < wheelCount; i++)
		{
			Vector2D localAnchorA;
			Vector2D localAnchorB;
			Vector2D worldAnchorB;
			Vector2D localAxisA;
			float frequency;
			float dampingRatio;
			float motorSpeed;
			float maxMotorTorque;
			float perpImpulse;
			float springImpulse;
			float motorImpulse;
			float reactionImpulse;
			float reactionTorqueImpulse;

			if (!reader.ReadVector(out localAnchorA))
				return false;
			if (!reader.ReadVector(out localAnchorB))
				return false;
			if (!reader.ReadVector(out worldAnchorB))
				return false;
			if (!reader.ReadVector(out localAxisA))
				return false;
			if (!reader.ReadFloat(out frequency))
				return false;
			if (!reader.ReadFloat(out dampingRatio))
				return false;
			if (!reader.ReadFloat(out motorSpeed))
				return false;
			if (!reader.ReadFloat(out maxMotorTorque))
				return false;
			if (!reader.ReadFloat(out perpImpulse))
				return false;
			if (!reader.ReadFloat(out springImpulse))
				return false;
			if (!reader.ReadFloat(out motorImpulse))
				return false;
			if (!reader.ReadFloat(out reactionImpulse))
				return false;
			if (!reader.ReadFloat(out reactionTorqueImpulse))
				return false;

			WheelJoint joint = default;
			joint.localAnchorA = localAnchorA;
			joint.localAnchorB = localAnchorB;
			joint.worldAnchorB = worldAnchorB;
			joint.localAxisA = localAxisA;
			joint.frequency = frequency;
			joint.dampingRatio = dampingRatio;
			joint.motorSpeed = motorSpeed;
			joint.maxMotorTorque = maxMotorTorque;
			joint.perpImpulse = perpImpulse;
			joint.springImpulse = springImpulse;
			joint.motorImpulse = motorImpulse;
			joint.reactionImpulse = reactionImpulse;
			joint.reactionTorqueImpulse = reactionTorqueImpulse;
			joints.wheelJoints[i] = joint;
		}

		int mouseCount;
		if (!reader.ReadI32(out mouseCount) || mouseCount < 0)
			return false;
		joints.mouseJoints.Resize(mouseCount);
		for (int i = 0; i < mouseCount; i++)
		{
			Vector2D localAnchorA;
			Vector2D target;
			float maxForce;
			float frequency;
			float dampingRatio;
			Vector2D pointImpulse;
			float reactionImpulse;

			if (!reader.ReadVector(out localAnchorA))
				return false;
			if (!reader.ReadVector(out target))
				return false;
			if (!reader.ReadFloat(out maxForce))
				return false;
			if (!reader.ReadFloat(out frequency))
				return false;
			if (!reader.ReadFloat(out dampingRatio))
				return false;
			if (!reader.ReadVector(out pointImpulse))
				return false;
			if (!reader.ReadFloat(out reactionImpulse))
				return false;

			MouseJoint joint = default;
			joint.localAnchorA = localAnchorA;
			joint.target = target;
			joint.maxForce = maxForce;
			joint.frequency = frequency;
			joint.dampingRatio = dampingRatio;
			joint.pointImpulse = pointImpulse;
			joint.reactionImpulse = reactionImpulse;
			joints.mouseJoints[i] = joint;
		}

		int auxCount;
		if (!reader.ReadI32(out auxCount) || auxCount < 0)
			return false;
		joints.auxJoints.Resize(auxCount);
		for (int i = 0; i < auxCount; i++)
		{
			float referenceAngle;
			float restAngle;
			float lowerAngle;
			float upperAngle;
			float motorSpeed;
			float maxMotorTorque;
			float frequency;
			float dampingRatio;
			float springImpulse;
			float lowerImpulse;
			float upperImpulse;
			float motorImpulse;
			float reactionTorqueImpulse;

			if (!reader.ReadFloat(out referenceAngle))
				return false;
			if (!reader.ReadFloat(out restAngle))
				return false;
			if (!reader.ReadFloat(out lowerAngle))
				return false;
			if (!reader.ReadFloat(out upperAngle))
				return false;
			if (!reader.ReadFloat(out motorSpeed))
				return false;
			if (!reader.ReadFloat(out maxMotorTorque))
				return false;
			if (!reader.ReadFloat(out frequency))
				return false;
			if (!reader.ReadFloat(out dampingRatio))
				return false;
			if (!reader.ReadFloat(out springImpulse))
				return false;
			if (!reader.ReadFloat(out lowerImpulse))
				return false;
			if (!reader.ReadFloat(out upperImpulse))
				return false;
			if (!reader.ReadFloat(out motorImpulse))
				return false;
			if (!reader.ReadFloat(out reactionTorqueImpulse))
				return false;

			AuxJoint joint = default;
			joint.referenceAngle = referenceAngle;
			joint.restAngle = restAngle;
			joint.lowerAngle = lowerAngle;
			joint.upperAngle = upperAngle;
			joint.motorSpeed = motorSpeed;
			joint.maxMotorTorque = maxMotorTorque;
			joint.frequency = frequency;
			joint.dampingRatio = dampingRatio;
			joint.springImpulse = springImpulse;
			joint.lowerImpulse = lowerImpulse;
			joint.upperImpulse = upperImpulse;
			joint.motorImpulse = motorImpulse;
			joint.reactionTorqueImpulse = reactionTorqueImpulse;
			joints.auxJoints[i] = joint;
		}

		int weldCount;
		if (!reader.ReadI32(out weldCount) || weldCount < 0)
			return false;
		joints.weldJoints.Resize(weldCount);
		for (int i = 0; i < weldCount; i++)
		{
			Vector2D localAnchorA;
			Vector2D localAnchorB;
			Vector2D worldAnchorB;
			float referenceAngle;
			float stiffness;
			float damping;
			Vector2D pointImpulse;
			float angularImpulse;
			float reactionImpulse;
			float reactionTorqueImpulse;

			if (!reader.ReadVector(out localAnchorA))
				return false;
			if (!reader.ReadVector(out localAnchorB))
				return false;
			if (!reader.ReadVector(out worldAnchorB))
				return false;
			if (!reader.ReadFloat(out referenceAngle))
				return false;
			if (!reader.ReadFloat(out stiffness))
				return false;
			if (!reader.ReadFloat(out damping))
				return false;
			if (!reader.ReadVector(out pointImpulse))
				return false;
			if (!reader.ReadFloat(out angularImpulse))
				return false;
			if (!reader.ReadFloat(out reactionImpulse))
				return false;
			if (!reader.ReadFloat(out reactionTorqueImpulse))
				return false;

			WeldJoint joint = default;
			joint.localAnchorA = localAnchorA;
			joint.localAnchorB = localAnchorB;
			joint.worldAnchorB = worldAnchorB;
			joint.referenceAngle = referenceAngle;
			joint.stiffness = stiffness;
			joint.damping = damping;
			joint.pointImpulse = pointImpulse;
			joint.angularImpulse = angularImpulse;
			joint.reactionImpulse = reactionImpulse;
			joint.reactionTorqueImpulse = reactionTorqueImpulse;
			joints.weldJoints[i] = joint;
		}

		int frictionCount;
		if (!reader.ReadI32(out frictionCount) || frictionCount < 0)
			return false;
		joints.frictionJoints.Resize(frictionCount);
		for (int i = 0; i < frictionCount; i++)
		{
			Vector2D localAnchorA;
			Vector2D localAnchorB;
			Vector2D worldAnchorB;
			float maxForce;
			float maxTorque;
			Vector2D linearImpulse;
			float angularImpulse;
			float reactionImpulse;
			float reactionTorqueImpulse;

			if (!reader.ReadVector(out localAnchorA))
				return false;
			if (!reader.ReadVector(out localAnchorB))
				return false;
			if (!reader.ReadVector(out worldAnchorB))
				return false;
			if (!reader.ReadFloat(out maxForce))
				return false;
			if (!reader.ReadFloat(out maxTorque))
				return false;
			if (!reader.ReadVector(out linearImpulse))
				return false;
			if (!reader.ReadFloat(out angularImpulse))
				return false;
			if (!reader.ReadFloat(out reactionImpulse))
				return false;
			if (!reader.ReadFloat(out reactionTorqueImpulse))
				return false;

			FrictionJoint joint = default;
			joint.localAnchorA = localAnchorA;
			joint.localAnchorB = localAnchorB;
			joint.worldAnchorB = worldAnchorB;
			joint.maxForce = maxForce;
			joint.maxTorque = maxTorque;
			joint.linearImpulse = linearImpulse;
			joint.angularImpulse = angularImpulse;
			joint.reactionImpulse = reactionImpulse;
			joint.reactionTorqueImpulse = reactionTorqueImpulse;
			joints.frictionJoints[i] = joint;
		}

		int motorCount;
		if (!reader.ReadI32(out motorCount) || motorCount < 0)
			return false;
		joints.motorJoints.Resize(motorCount);
		for (int i = 0; i < motorCount; i++)
		{
			Vector2D linearOffset;
			float angularOffset;
			float correctionFactor;
			float maxForce;
			float maxTorque;
			Vector2D linearImpulse;
			float angularImpulse;
			float reactionImpulse;
			float reactionTorqueImpulse;

			if (!reader.ReadVector(out linearOffset))
				return false;
			if (!reader.ReadFloat(out angularOffset))
				return false;
			if (!reader.ReadFloat(out correctionFactor))
				return false;
			if (!reader.ReadFloat(out maxForce))
				return false;
			if (!reader.ReadFloat(out maxTorque))
				return false;
			if (!reader.ReadVector(out linearImpulse))
				return false;
			if (!reader.ReadFloat(out angularImpulse))
				return false;
			if (!reader.ReadFloat(out reactionImpulse))
				return false;
			if (!reader.ReadFloat(out reactionTorqueImpulse))
				return false;

			MotorJoint joint = default;
			joint.linearOffset = linearOffset;
			joint.angularOffset = angularOffset;
			joint.correctionFactor = correctionFactor;
			joint.maxForce = maxForce;
			joint.maxTorque = maxTorque;
			joint.linearImpulse = linearImpulse;
			joint.angularImpulse = angularImpulse;
			joint.reactionImpulse = reactionImpulse;
			joint.reactionTorqueImpulse = reactionTorqueImpulse;
			joints.motorJoints[i] = joint;
		}

		int pulleyCount;
		if (!reader.ReadI32(out pulleyCount) || pulleyCount < 0)
			return false;
		joints.pulleyJoints.Resize(pulleyCount);
		for (int i = 0; i < pulleyCount; i++)
		{
			Vector2D groundAnchorA;
			Vector2D groundAnchorB;
			Vector2D localAnchorA;
			Vector2D localAnchorB;
			float lengthA;
			float lengthB;
			float ratio;
			float constant;
			float impulse;
			float reactionImpulse;

			if (!reader.ReadVector(out groundAnchorA))
				return false;
			if (!reader.ReadVector(out groundAnchorB))
				return false;
			if (!reader.ReadVector(out localAnchorA))
				return false;
			if (!reader.ReadVector(out localAnchorB))
				return false;
			if (!reader.ReadFloat(out lengthA))
				return false;
			if (!reader.ReadFloat(out lengthB))
				return false;
			if (!reader.ReadFloat(out ratio))
				return false;
			if (!reader.ReadFloat(out constant))
				return false;
			if (!reader.ReadFloat(out impulse))
				return false;
			if (!reader.ReadFloat(out reactionImpulse))
				return false;

			PulleyJoint joint = default;
			joint.groundAnchorA = groundAnchorA;
			joint.groundAnchorB = groundAnchorB;
			joint.localAnchorA = localAnchorA;
			joint.localAnchorB = localAnchorB;
			joint.lengthA = lengthA;
			joint.lengthB = lengthB;
			joint.ratio = ratio;
			joint.constant = constant;
			joint.impulse = impulse;
			joint.reactionImpulse = reactionImpulse;
			joints.pulleyJoints[i] = joint;
		}

		int gearCount;
		if (!reader.ReadI32(out gearCount) || gearCount < 0)
			return false;
		joints.gearJoints.Resize(gearCount);
		for (int i = 0; i < gearCount; i++)
		{
			uint32 jointAIndex;
			uint32 jointAGeneration;
			uint32 jointBIndex;
			uint32 jointBGeneration;
			float ratio;
			float constant;
			float impulse;
			float reactionImpulse;

			if (!reader.ReadU32(out jointAIndex))
				return false;
			if (!reader.ReadU32(out jointAGeneration))
				return false;
			if (!reader.ReadU32(out jointBIndex))
				return false;
			if (!reader.ReadU32(out jointBGeneration))
				return false;
			if (!reader.ReadFloat(out ratio))
				return false;
			if (!reader.ReadFloat(out constant))
				return false;
			if (!reader.ReadFloat(out impulse))
				return false;
			if (!reader.ReadFloat(out reactionImpulse))
				return false;

			GearJoint joint = default;
			joint.jointA = .(jointAIndex, jointAGeneration);
			joint.jointB = .(jointBIndex, jointBGeneration);
			joint.ratio = ratio;
			joint.constant = constant;
			joint.impulse = impulse;
			joint.reactionImpulse = reactionImpulse;
			joints.gearJoints[i] = joint;
		}

		int grooveCount;
		if (!reader.ReadI32(out grooveCount) || grooveCount < 0)
			return false;
		joints.grooveJoints.Resize(grooveCount);
		for (int i = 0; i < grooveCount; i++)
		{
			Vector2D localAnchorA;
			Vector2D localGrooveB;
			Vector2D localAnchorB;
			Vector2D worldAnchorB;
			float perpImpulse;
			float axialImpulse;
			float reactionImpulse;

			if (!reader.ReadVector(out localAnchorA))
				return false;
			if (!reader.ReadVector(out localGrooveB))
				return false;
			if (!reader.ReadVector(out localAnchorB))
				return false;
			if (!reader.ReadVector(out worldAnchorB))
				return false;
			if (!reader.ReadFloat(out perpImpulse))
				return false;
			if (!reader.ReadFloat(out axialImpulse))
				return false;
			if (!reader.ReadFloat(out reactionImpulse))
				return false;

			GrooveJoint joint = default;
			joint.localAnchorA = localAnchorA;
			joint.localGrooveB = localGrooveB;
			joint.localAnchorB = localAnchorB;
			joint.worldAnchorB = worldAnchorB;
			joint.perpImpulse = perpImpulse;
			joint.axialImpulse = axialImpulse;
			joint.reactionImpulse = reactionImpulse;
			joints.grooveJoints[i] = joint;
		}

		int ratchetCount;
		if (!reader.ReadI32(out ratchetCount) || ratchetCount < 0)
			return false;
		joints.ratchetJoints.Resize(ratchetCount);
		for (int i = 0; i < ratchetCount; i++)
		{
			float referenceAngle;
			float pitch;
			float phase;
			float toothAngle;
			float impulse;
			float reactionTorqueImpulse;

			if (!reader.ReadFloat(out referenceAngle))
				return false;
			if (!reader.ReadFloat(out pitch))
				return false;
			if (!reader.ReadFloat(out phase))
				return false;
			if (!reader.ReadFloat(out toothAngle))
				return false;
			if (!reader.ReadFloat(out impulse))
				return false;
			if (!reader.ReadFloat(out reactionTorqueImpulse))
				return false;

			RatchetJoint joint = default;
			joint.referenceAngle = referenceAngle;
			joint.pitch = pitch;
			joint.phase = phase;
			joint.toothAngle = toothAngle;
			joint.impulse = impulse;
			joint.reactionTorqueImpulse = reactionTorqueImpulse;
			joints.ratchetJoints[i] = joint;
		}

		int genericCount;
		if (!reader.ReadI32(out genericCount) || genericCount < 0)
			return false;
		joints.genericJoints.Resize(genericCount);
		for (int i = 0; i < genericCount; i++)
		{
			Vector2D localAnchorA;
			Vector2D localAnchorB;
			Vector2D worldAnchorB;
			float referenceAngle;
			GenericAxis linearX;
			GenericAxis linearY;
			GenericAxis angular;
			Vector2D linearImpulse;
			float angularImpulse;
			float reactionImpulse;
			float reactionTorqueImpulse;

			if (!reader.ReadVector(out localAnchorA))
				return false;
			if (!reader.ReadVector(out localAnchorB))
				return false;
			if (!reader.ReadVector(out worldAnchorB))
				return false;
			if (!reader.ReadFloat(out referenceAngle))
				return false;
			if (!ReadGenericAxis(ref reader, out linearX))
				return false;
			if (!ReadGenericAxis(ref reader, out linearY))
				return false;
			if (!ReadGenericAxis(ref reader, out angular))
				return false;
			if (!reader.ReadVector(out linearImpulse))
				return false;
			if (!reader.ReadFloat(out angularImpulse))
				return false;
			if (!reader.ReadFloat(out reactionImpulse))
				return false;
			if (!reader.ReadFloat(out reactionTorqueImpulse))
				return false;

			GenericJoint joint = default;
			joint.localAnchorA = localAnchorA;
			joint.localAnchorB = localAnchorB;
			joint.worldAnchorB = worldAnchorB;
			joint.referenceAngle = referenceAngle;
			joint.linearX = linearX;
			joint.linearY = linearY;
			joint.angular = angular;
			joint.linearImpulse = linearImpulse;
			joint.angularImpulse = angularImpulse;
			joint.reactionImpulse = reactionImpulse;
			joint.reactionTorqueImpulse = reactionTorqueImpulse;
			joints.genericJoints[i] = joint;
		}

		if (!ReadI32List(ref reader, joints.freeMetas))
			return false;
		if (!ReadI32List(ref reader, joints.freeDistanceJoints))
			return false;
		if (!ReadI32List(ref reader, joints.freeRevoluteJoints))
			return false;
		if (!ReadI32List(ref reader, joints.freePrismaticJoints))
			return false;
		if (!ReadI32List(ref reader, joints.freeWheelJoints))
			return false;
		if (!ReadI32List(ref reader, joints.freeMouseJoints))
			return false;
		if (!ReadI32List(ref reader, joints.freeAuxJoints))
			return false;
		if (!ReadI32List(ref reader, joints.freeWeldJoints))
			return false;
		if (!ReadI32List(ref reader, joints.freeFrictionJoints))
			return false;
		if (!ReadI32List(ref reader, joints.freeMotorJoints))
			return false;
		if (!ReadI32List(ref reader, joints.freePulleyJoints))
			return false;
		if (!ReadI32List(ref reader, joints.freeGearJoints))
			return false;
		if (!ReadI32List(ref reader, joints.freeGrooveJoints))
			return false;
		if (!ReadI32List(ref reader, joints.freeRatchetJoints))
			return false;
		if (!ReadI32List(ref reader, joints.freeGenericJoints))
			return false;

		int warmStartCount;
		if (!reader.ReadI32(out warmStartCount) || warmStartCount < 0)
			return false;
		warmStart.Resize(warmStartCount);
		for (int i = 0; i < warmStartCount; i++)
		{
			uint64 pairKey;
			uint64 subKey;
			uint32 featureId;
			Vector2D position;
			float normalImpulse;
			float tangentImpulse;
			if (!reader.ReadU64(out pairKey))
				return false;
			if (!reader.ReadU64(out subKey))
				return false;
			if (!reader.ReadU32(out featureId))
				return false;
			if (!reader.ReadVector(out position))
				return false;
			if (!reader.ReadFloat(out normalImpulse))
				return false;
			if (!reader.ReadFloat(out tangentImpulse))
				return false;
			warmStart[i] = .(pairKey, subKey, featureId, position, normalImpulse, tangentImpulse);
		}

		int pairCount;
		if (!reader.ReadI32(out pairCount) || pairCount < 0)
			return false;
		pairs.Clear();
		for (int i = 0; i < pairCount; i++)
		{
			PairState pair = .();
			int colliderA = 0;
			int colliderB = 0;
			if (!reader.ReadU32(out pair.slotA) || !reader.ReadU32(out pair.generationA)
				|| !reader.ReadI32(out colliderA) || !reader.ReadU32(out pair.tokenA)
				|| !reader.ReadU32(out pair.slotB) || !reader.ReadU32(out pair.generationB)
				|| !reader.ReadI32(out colliderB) || !reader.ReadU32(out pair.tokenB)
				|| !reader.ReadBool(out pair.isSensor))
				return false;
			pair.colliderA = (int32)colliderA;
			pair.colliderB = (int32)colliderB;
			pairs.Add(pair);
		}

		storage.tokens.Resize(slotCount);
		shapes.tokens.Resize(shapes.metas.Count);
		joints.tokens.Resize(joints.metas.Count);
		for (int i = 0; i < storage.tokens.Count; i++)
			if (!reader.ReadU32(out storage.tokens[i]))
				return false;
		for (int i = 0; i < shapes.tokens.Count; i++)
			if (!reader.ReadU32(out shapes.tokens[i]))
				return false;
		for (int i = 0; i < joints.tokens.Count; i++)
			if (!reader.ReadU32(out joints.tokens[i]))
				return false;

		if (reader.failed || reader.position != buffer.Length)
			return false;

		return true;
	}

	private static void WriteGenericAxis(Writer writer, GenericAxis axis)
	{
		writer.WriteU8((uint8)axis.mode);
		writer.WriteFloat(axis.lower);
		writer.WriteFloat(axis.upper);
		writer.WriteFloat(axis.stiffness);
		writer.WriteFloat(axis.damping);
		writer.WriteFloat(axis.motorSpeed);
		writer.WriteFloat(axis.maxMotorForce);
	}

	private static bool ReadGenericAxis(ref Reader reader, out GenericAxis axis)
	{
		axis = default;

		uint8 mode;
		float lower;
		float upper;
		float stiffness;
		float damping;
		float motorSpeed;
		float maxMotorForce;

		if (!reader.ReadU8(out mode))
			return false;
		if (!reader.ReadFloat(out lower))
			return false;
		if (!reader.ReadFloat(out upper))
			return false;
		if (!reader.ReadFloat(out stiffness))
			return false;
		if (!reader.ReadFloat(out damping))
			return false;
		if (!reader.ReadFloat(out motorSpeed))
			return false;
		if (!reader.ReadFloat(out maxMotorForce))
			return false;

		if (mode > (uint8)JointDofMode.Motor)
			return false;

		axis.mode = (JointDofMode)mode;
		axis.lower = lower;
		axis.upper = upper;
		axis.stiffness = stiffness;
		axis.damping = damping;
		axis.motorSpeed = motorSpeed;
		axis.maxMotorForce = maxMotorForce;
		return true;
	}

	private static bool ReadI32List(ref Reader reader, List<int> values)
	{
		int count;
		if (!reader.ReadI32(out count) || count < 0)
			return false;

		values.Resize(count);
		for (int i = 0; i < count; i++)
		{
			int value;
			if (!reader.ReadI32(out value))
				return false;
			values[i] = value;
		}
		return true;
	}

	// Sequential little-endian writer over a caller-owned reusable buffer.
	public struct Writer
	{
		private List<uint8> buffer;

		public this(List<uint8> buffer, bool clear = true)
		{
			this.buffer = buffer;
			if (clear)
				buffer.Clear();
		}

		public void WriteU8(uint8 value)
		{
			buffer.Add(value);
		}

		public void WriteBool(bool value)
		{
			buffer.Add(value ? 1 : 0);
		}

		public void WriteU32(uint32 value)
		{
			buffer.Add((uint8)(value & 0xFF));
			buffer.Add((uint8)((value >> 8) & 0xFF));
			buffer.Add((uint8)((value >> 16) & 0xFF));
			buffer.Add((uint8)((value >> 24) & 0xFF));
		}

		public void WriteI32(int value)
		{
			WriteU32((uint32)value);
		}

		public void WriteU64(uint64 value)
		{
			WriteU32((uint32)value);
			WriteU32((uint32)(value >> 32));
		}

		public void WriteFloat(float value)
		{
			WriteU32(BitConverter.Convert<float, uint32>(value));
		}

		public void WriteVector(Vector2D value)
		{
			WriteFloat(value.x);
			WriteFloat(value.y);
		}

		public void WriteAABB(AABB value)
		{
			WriteVector(value.min);
			WriteVector(value.max);
		}

		public void WriteTransform(BodyTransform value)
		{
			WriteVector(value.position);
			WriteFloat(value.rotation);
		}

		public void WriteI32List(List<int> values)
		{
			WriteI32(values.Count);
			for (int i = 0; i < values.Count; i++)
				WriteI32(values[i]);
		}
	}

	// Sequential little-endian reader. Every read reports failure instead of
	// trapping, so a truncated or foreign buffer cannot corrupt the world.
	public struct Reader
	{
		private Span<uint8> buffer;
		public int position;
		public bool failed;

		public this(Span<uint8> buffer)
		{
			this.buffer = buffer;
			this.position = 0;
			this.failed = false;
		}

		public bool ReadU8(out uint8 value) mut
		{
			if (position < 0 || position >= buffer.Length)
			{
				failed = true;
				value = 0;
				return false;
			}

			value = buffer[position];
			position++;
			return true;
		}

		public bool ReadBool(out bool value) mut
		{
			uint8 raw;
			if (!ReadU8(out raw))
			{
				value = false;
				return false;
			}

			value = raw != 0;
			return true;
		}

		public bool ReadU32(out uint32 value) mut
		{
			value = 0;
			for (int i = 0; i < 4; i++)
			{
				uint8 chunk;
				if (!ReadU8(out chunk))
					return false;
				value |= (uint32)chunk << (i * 8);
			}
			return true;
		}

		public bool ReadI32(out int value) mut
		{
			uint32 raw;
			if (!ReadU32(out raw))
			{
				value = 0;
				return false;
			}

			// Sign-extend through int32: native int is 64-bit, so a plain (int)raw
			// would turn serialized -1 sentinels into 4294967295.
			value = (int)(int32)raw;
			return true;
		}

		public bool ReadU64(out uint64 value) mut
		{
			value = 0;
			uint32 low;
			uint32 high;
			if (!ReadU32(out low))
				return false;
			if (!ReadU32(out high))
				return false;
			value = (uint64)low | ((uint64)high << 32);
			return true;
		}

		public bool ReadFloat(out float value) mut
		{
			uint32 bits;
			if (!ReadU32(out bits))
			{
				value = 0.0f;
				return false;
			}

			value = BitConverter.Convert<uint32, float>(bits);
			return true;
		}

		public bool ReadVector(out Vector2D value) mut
		{
			float x;
			float y;
			if (!ReadFloat(out x))
			{
				value = .Zero;
				return false;
			}
			if (!ReadFloat(out y))
			{
				value = .Zero;
				return false;
			}

			value = .(x, y);
			return true;
		}

		public bool ReadAABB(out AABB value) mut
		{
			Vector2D min;
			Vector2D max;
			if (!ReadVector(out min))
			{
				value = .(.Zero, .Zero);
				return false;
			}
			if (!ReadVector(out max))
			{
				value = .(.Zero, .Zero);
				return false;
			}

			value = .(min, max);
			return true;
		}

		public bool ReadTransform(out BodyTransform value) mut
		{
			Vector2D position;
			float rotation;
			if (!ReadVector(out position))
			{
				value = .(.Zero, 0.0f);
				return false;
			}
			if (!ReadFloat(out rotation))
			{
				value = .(.Zero, 0.0f);
				return false;
			}

			value = .(position, rotation);
			return true;
		}
	}
}


// ---------------------------------------------------------------------------
// src/Serialization/ProviderState.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

public enum ProviderCapabilities
{
	None = 0,
	// Same state + same commands give the same hashes (verified on linux-x64).
	DeterministicStep = 1,
	// RestoreState resumes bit-for-bit. The contact filter delegate and queued,
	// not yet applied commands are host-owned and not part of the state.
	ExactState = 2,
	// BodyId / ShapeId / JointId and existing tokens survive a restore. Objects
	// spawned after one get fresh tokens: tokens are never reused.
	FixedIds = 4
}

// Byte-span state for rollback and lockstep hosts. Layout (little-endian):
//   magic u32, version u32, total length u32, FNV-1a64 of the rest,
//   PhysicsSnapshot bytes, then a fixed-size world settings trailer.
// shortcut: the checksum catches truncation and corruption, not a crafted
// payload; validate counts and indices before loading state from untrusted peers.
extension PhysicsWorld
{
	public const uint32 StateMagic = 0x53324850; // "PH2S"
	// Bump when the header or trailer changes; PhysicsSnapshot versions itself.
	public const uint32 StateVersion = 1;
	private const int StateHeaderSize = 20;
	private const int StateTrailerSize = 83;

	private List<uint8> stateBuffer = new .() ~ delete _;

	public ProviderCapabilities Capabilities => .DeterministicStep | .ExactState | .FixedIds;

	// Exact byte size SaveState needs right now. Costs one serialization.
	public int StateSize
	{
		get
		{
			using (syncMonitor.Enter())
			{
				BuildState();
				return StateHeaderSize + stateBuffer.Count;
			}
		}
	}

	// Grows the scratch buffer once so later saves of up to byteCount do not allocate.
	public void ReserveState(int byteCount)
	{
		using (syncMonitor.Enter())
			stateBuffer.Reserve(byteCount);
	}

	// Returns the bytes written, or -1 (output untouched) when output is too small.
	public int SaveState(Span<uint8> output)
	{
		using (syncMonitor.Enter())
		{
			BuildState();
			int size = StateHeaderSize + stateBuffer.Count;
			if (output.Length < size)
				return -1;

			Span<uint8> body = stateBuffer;
			body.CopyTo(output.Slice(StateHeaderSize));
			WriteLittle(output, 0, StateMagic, 4);
			WriteLittle(output, 4, StateVersion, 4);
			WriteLittle(output, 8, (uint64)size, 4);
			WriteLittle(output, 12, Checksum(body), 8);
			return size;
		}
	}

	// data must be exactly the bytes SaveState wrote. False leaves the world as it was.
	public bool RestoreState(Span<uint8> data)
	{
		using (syncMonitor.Enter())
		{
			if (data.Length < StateHeaderSize + StateTrailerSize
				|| ReadLittle(data, 0, 4) != StateMagic || ReadLittle(data, 4, 4) != StateVersion
				|| ReadLittle(data, 8, 4) != (uint64)data.Length)
				return false;
			Span<uint8> body = data.Slice(StateHeaderSize);
			if (ReadLittle(data, 12, 8) != Checksum(body))
				return false;

			return RestoreBody(body);
		}
	}

	// Snapshot plus settings trailer, as BuildState wrote it. Caller holds syncMonitor.
	private bool RestoreBody(Span<uint8> body)
	{
		int snapshotLength = body.Length - StateTrailerSize;
		PhysicsSnapshot.Reader reader = .(body.Slice(snapshotLength));
		Vector2D gravityValue = default;
		float deltaTime = default;
		AABB bounds = default;
		bool useBounds = default;
		uint8 boundsMode = default;
		float limit = default;
		SolverSettings settings = .();
		uint32 lastToken = default;
		if (!reader.ReadVector(out gravityValue) || !reader.ReadFloat(out deltaTime)
			|| !reader.ReadAABB(out bounds) || !reader.ReadBool(out useBounds)
			|| !reader.ReadU8(out boundsMode) || !reader.ReadFloat(out limit)
			|| !reader.ReadI32(out settings.velocityIterations) || !reader.ReadI32(out settings.positionIterations)
			|| !reader.ReadI32(out settings.subSteps) || !reader.ReadFloat(out settings.contactHertz)
			|| !reader.ReadFloat(out settings.contactDampingRatio) || !reader.ReadFloat(out settings.maxCorrection)
			|| !reader.ReadFloat(out settings.restitutionThreshold) || !reader.ReadFloat(out settings.jointRecovery)
			|| !reader.ReadFloat(out settings.linearSleepThreshold) || !reader.ReadFloat(out settings.angularSleepThreshold)
			|| !reader.ReadFloat(out settings.speculativeDistance) || !reader.ReadBool(out settings.internalEdgeRemoval)
			|| !reader.ReadU32(out lastToken))
			return false;
		if (!settings.IsValid || !(deltaTime > 0.0f) || boundsMode > (uint8)WorldBoundsMode.Unbounded)
			return false;

		// Checks its own magic and version before touching the world.
		uint64 restoredTick;
		if (!PhysicsSnapshot.Restore(storage, shapes, joints, out restoredTick, warmStartImpulses, pairStates, body.Slice(0, snapshotLength)))
			return false;

		worldGravity = gravityValue;
		stepDeltaTime = deltaTime;
		worldBounds = bounds;
		useWorldBounds = useBounds;
		worldBoundsMode = (WorldBoundsMode)boundsMode;
		maxCoordinate = limit;
		solverTunables = settings;
		TokenSource.AdvanceTo(lastToken);
		FinishRestore(restoredTick);
		return true;
	}

	private void BuildState()
	{
		PhysicsSnapshot.Save(storage, shapes, joints, tickCount, warmStartImpulses, pairStates, stateBuffer);

		PhysicsSnapshot.Writer writer = .(stateBuffer, false);
		writer.WriteVector(worldGravity);
		writer.WriteFloat(stepDeltaTime);
		writer.WriteAABB(worldBounds);
		writer.WriteBool(useWorldBounds);
		writer.WriteU8((uint8)worldBoundsMode);
		writer.WriteFloat(maxCoordinate);
		writer.WriteI32(solverTunables.velocityIterations);
		writer.WriteI32(solverTunables.positionIterations);
		writer.WriteI32(solverTunables.subSteps);
		writer.WriteFloat(solverTunables.contactHertz);
		writer.WriteFloat(solverTunables.contactDampingRatio);
		writer.WriteFloat(solverTunables.maxCorrection);
		writer.WriteFloat(solverTunables.restitutionThreshold);
		writer.WriteFloat(solverTunables.jointRecovery);
		writer.WriteFloat(solverTunables.linearSleepThreshold);
		writer.WriteFloat(solverTunables.angularSleepThreshold);
		writer.WriteFloat(solverTunables.speculativeDistance);
		writer.WriteBool(solverTunables.internalEdgeRemoval);
		writer.WriteU32(TokenSource.Last);
	}

	private static void WriteLittle(Span<uint8> output, int offset, uint64 value, int byteCount)
	{
		for (int i < byteCount)
			output[offset + i] = (uint8)(value >> (i * 8));
	}

	private static uint64 ReadLittle(Span<uint8> data, int offset, int byteCount)
	{
		uint64 value = 0;
		for (int i < byteCount)
			value |= (uint64)data[offset + i] << (i * 8);
		return value;
	}

	private static uint64 Checksum(Span<uint8> data)
	{
		uint64 hash = 0xCBF29CE484222325UL;
		for (uint8 value in data)
			hash = (hash ^ value) &* 0x100000001B3UL;
		return hash;
	}
}


// ---------------------------------------------------------------------------
// src/Serialization/SnapshotRing.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

// The last `capacity` states, for rollback. Only the newest is held in full; each
// older one keeps just the blocks that differ from the next newer one, so bodies,
// shapes and joints that did not change (sleeping islands, static geometry) cost
// no memory.
// shortcut: Save still serializes and compares the whole world (O(world) time);
// track dirty slots if save time, not memory, becomes the budget problem.
public class SnapshotRing
{
	private const int BlockSize = 64;

	private class Entry
	{
		public uint64 tick;
		public int length;
		public List<int32> blocks = new .() ~ delete _;
		public List<uint8> bytes = new .() ~ delete _;
	}

	private Entry[] entries ~ DeleteContainerAndItems!(_);
	private List<uint8> newest = new .() ~ delete _;
	private int head;
	private int count;

	public this(int capacity)
	{
		entries = new Entry[Math.Max(capacity, 1)];
		for (int i < entries.Count)
			entries[i] = new Entry();
	}

	public int Capacity => entries.Count;
	public int Count => count;
	public uint64 NewestTick => count > 0 ? entries[head].tick : 0;
	public uint64 OldestTick => count > 0 ? entries[Index(count - 1)].tick : 0;

	// Payload bytes held now: one full state plus the older deltas.
	public int StoredBytes
	{
		get
		{
			if (count == 0)
				return 0;
			int total = newest.Count;
			for (int age = 1; age < count; age++)
			{
				Entry entry = entries[Index(age)];
				total += entry.bytes.Count + entry.blocks.Count * sizeof(int32);
			}
			return total;
		}
	}

	// Call once per tick, between steps. Saving a tick that is already held (or
	// older) replaces it and everything newer.
	public void Save(PhysicsWorld world)
	{
		using (world.[Friend]syncMonitor.Enter())
		{
			world.[Friend]BuildState();
			List<uint8> state = world.[Friend]stateBuffer;
			uint64 tick = world.[Friend]tickCount;

			while (count > 0 && entries[head].tick >= tick)
				DropNewest();
			if (count > 0)
				MakeDelta(entries[head], newest, state);

			head = (head + 1) % entries.Count;
			count = Math.Min(count + 1, entries.Count);
			Entry entry = entries[head];
			entry.tick = tick;
			entry.blocks.Clear();
			entry.bytes.Clear();
			newest.Clear();
			newest.AddRange(state);
		}
	}

	// Rewinds the world to `tick` and forgets newer entries. False (nothing
	// changed) if the tick is not held. Pending commands are left alone: follow
	// with CommandLog.Replay.
	public bool Restore(PhysicsWorld world, uint64 tick)
	{
		using (world.[Friend]syncMonitor.Enter())
		{
			int age = Find(tick);
			if (age < 0)
				return false;
			for (int i < age)
				DropNewest();
			return world.[Friend]RestoreBody(newest);
		}
	}

	// The full state held for `tick`: what SaveState wrote then, without its header.
	public bool CopyState(uint64 tick, List<uint8> output)
	{
		int age = Find(tick);
		if (age < 0)
			return false;
		output.Clear();
		output.AddRange(newest);
		for (int i = 1; i <= age; i++)
			Apply(entries[Index(i)], output);
		return true;
	}

	private int Index(int age) => (head - age + entries.Count) % entries.Count;

	private int Find(uint64 tick)
	{
		for (int age < count)
			if (entries[Index(age)].tick == tick)
				return age;
		return -1;
	}

	private void DropNewest()
	{
		head = Index(1);
		count--;
		if (count > 0)
			Apply(entries[head], newest);
	}

	private static void MakeDelta(Entry entry, List<uint8> older, List<uint8> newer)
	{
		entry.length = older.Count;
		entry.blocks.Clear();
		entry.bytes.Clear();
		for (int start = 0; start < older.Count; start += BlockSize)
		{
			int size = Math.Min(BlockSize, older.Count - start);
			if (start + size <= newer.Count && Internal.MemCmp(older.Ptr + start, newer.Ptr + start, size) == 0)
				continue;
			entry.blocks.Add((int32)(start / BlockSize));
			entry.bytes.AddRange(Span<uint8>(older.Ptr + start, size));
		}
	}

	private static void Apply(Entry entry, List<uint8> state)
	{
		state.Resize(entry.length);
		int read = 0;
		for (int32 block in entry.blocks)
		{
			int start = (int)block * BlockSize;
			int size = Math.Min(BlockSize, entry.length - start);
			Internal.MemCpy(state.Ptr + start, entry.bytes.Ptr + read, size);
			read += size;
		}
	}
}

// Records host commands so a rollback can apply them again. Only commands are
// recorded: bodies and shapes added or removed directly are the host's to redo.
public class CommandLog
{
	private List<PhysicsCommand> commands = new .() ~ delete _;

	public int Count => commands.Count;

	// QueueCommand, remembering the command with the tick it will really run on.
	public void Queue(PhysicsWorld world, PhysicsCommand command)
	{
		var recorded = command;
		recorded.targetTick = Math.Max(command.targetTick, world.TickCount);
		commands.Add(recorded);
		world.QueueCommand(recorded);
	}

	// Replaces the world's pending host commands with every recorded command due
	// at `fromTick` or later, in the order recorded.
	public void Replay(PhysicsWorld world, uint64 fromTick)
	{
		using (world.[Friend]syncMonitor.Enter())
		{
			world.[Friend]commands.RemoveHostCommands();
			for (let command in commands)
				if (command.targetTick >= fromTick)
					world.QueueCommand(command);
		}
	}

	// Forgets commands no rollback can reach any more (pass the ring's OldestTick).
	public void DiscardBefore(uint64 tick)
	{
		int write = 0;
		for (let command in commands)
			if (command.targetTick >= tick)
				commands[write++] = command;
		commands.Resize(write);
	}
}


// ---------------------------------------------------------------------------
// src/Serialization/StateDiff.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

// One hash per part of the state, to narrow down a desync before DiffState.
public struct SubsystemHashes
{
	public uint64 bodies;
	public uint64 shapes;
	public uint64 joints;
	// Touching pairs and warm-start impulses.
	public uint64 pairs;
	// Pending commands; not part of ComputeStateHash.
	public uint64 queue;
}

public enum StateDiffKind
{
	Same,
	// Either input is not a loadable state.
	Invalid,
	Tick,
	// index = body slot.
	Body,
	// index = shape slot, or the element of the pool named by field.
	Shape,
	// index = joint slot.
	Joint,
	Contact,
	Pair,
	Settings
}

extension PhysicsWorld
{
	public SubsystemHashes ComputeSubsystemHashes()
	{
		using (syncMonitor.Enter())
		{
			SubsystemHashes hashes;
			hashes.bodies = StateHasher.ComputeBodies(storage, tickCount);
			hashes.shapes = StateHasher.ComputeShapes(shapes);
			hashes.joints = StateHasher.ComputeJoints(joints);
			hashes.pairs = StateHasher.ComputePairs(warmStartImpulses, pairStates);
			hashes.queue = commands.ComputeHash();
			return hashes;
		}
	}

	// First difference between two SaveState outputs, bit for bit. `field` is
	// replaced with its name; index is -1 where there is no slot. Identity tokens
	// are ignored (the hash ignores them too). Diagnostics only: builds two worlds.
	public static StateDiffKind DiffState(Span<uint8> first, Span<uint8> second, String field, out int index)
	{
		field.Clear();
		index = -1;
		PhysicsWorld a = scope .(0);
		PhysicsWorld b = scope .(0);
		if (!a.RestoreState(first) || !b.RestoreState(second))
			return .Invalid;

		if (a.tickCount != b.tickCount)
		{
			field.Set("tickCount");
			return .Tick;
		}

		if (a.storage.positions.Count != b.storage.positions.Count)
		{
			field.Set("positions.Count");
			return .Body;
		}
		for (int i < a.storage.positions.Count)
		{
			index = i;
			if (Differs(&a.storage.positions[i], &b.storage.positions[i], "positions", field))
				return .Body;
			if (Differs(&a.storage.rotations[i], &b.storage.rotations[i], "rotations", field))
				return .Body;
			if (Differs(&a.storage.velocities[i], &b.storage.velocities[i], "velocities", field))
				return .Body;
			if (Differs(&a.storage.angularVelocities[i], &b.storage.angularVelocities[i], "angularVelocities", field))
				return .Body;
			if (Differs(&a.storage.prevPositions[i], &b.storage.prevPositions[i], "prevPositions", field))
				return .Body;
			if (Differs(&a.storage.prevRotations[i], &b.storage.prevRotations[i], "prevRotations", field))
				return .Body;
			if (Differs(&a.storage.active[i], &b.storage.active[i], "active", field))
				return .Body;
			if (Differs(&a.storage.generations[i], &b.storage.generations[i], "generations", field))
				return .Body;
			if (Differs(&a.storage.flags[i], &b.storage.flags[i], "flags", field))
				return .Body;
			if (Differs(&a.storage.massModes[i], &b.storage.massModes[i], "massModes", field))
				return .Body;
			if (Differs(&a.storage.motions[i], &b.storage.motions[i], "motions", field))
				return .Body;
			if (Differs(&a.storage.hasTargets[i], &b.storage.hasTargets[i], "hasTargets", field))
				return .Body;
			if (Differs(&a.storage.targetPositions[i], &b.storage.targetPositions[i], "targetPositions", field))
				return .Body;
			if (Differs(&a.storage.targetRotations[i], &b.storage.targetRotations[i], "targetRotations", field))
				return .Body;
			if (Differs(&a.storage.colliderTypes[i], &b.storage.colliderTypes[i], "colliderTypes", field))
				return .Body;
			if (Differs(&a.storage.masses[i], &b.storage.masses[i], "masses", field))
				return .Body;
			if (Differs(&a.storage.invMasses[i], &b.storage.invMasses[i], "invMasses", field))
				return .Body;
			if (Differs(&a.storage.inertias[i], &b.storage.inertias[i], "inertias", field))
				return .Body;
			if (Differs(&a.storage.invInertias[i], &b.storage.invInertias[i], "invInertias", field))
				return .Body;
			if (Differs(&a.storage.centersOfMass[i], &b.storage.centersOfMass[i], "centersOfMass", field))
				return .Body;
			if (Differs(&a.storage.gravityScales[i], &b.storage.gravityScales[i], "gravityScales", field))
				return .Body;
			if (Differs(&a.storage.linearDampings[i], &b.storage.linearDampings[i], "linearDampings", field))
				return .Body;
			if (Differs(&a.storage.angularDampings[i], &b.storage.angularDampings[i], "angularDampings", field))
				return .Body;
			if (Differs(&a.storage.extras[i], &b.storage.extras[i], "extras", field))
				return .Body;
			if (Differs(&a.storage.forces[i], &b.storage.forces[i], "forces", field))
				return .Body;
			if (Differs(&a.storage.torques[i], &b.storage.torques[i], "torques", field))
				return .Body;
			if (Differs(&a.storage.sleepTimers[i], &b.storage.sleepTimers[i], "sleepTimers", field))
				return .Body;
			if (Differs(&a.storage.bodyAABBs[i], &b.storage.bodyAABBs[i], "bodyAABBs", field))
				return .Body;
			if (Differs(&a.storage.frontBuffer[i], &b.storage.frontBuffer[i], "frontBuffer", field))
				return .Body;
			if (Differs(&a.storage.backBuffer[i], &b.storage.backBuffer[i], "backBuffer", field))
				return .Body;
			if (Differs(&a.storage.teleported[i], &b.storage.teleported[i], "teleported", field))
				return .Body;
		}
		if (ListDiffers(a.storage.freeSlots, b.storage.freeSlots, "freeSlots", field, out index))
			return .Body;
		if (ListDiffers(a.storage.firstJointIndices, b.storage.firstJointIndices, "firstJointIndices", field, out index))
			return .Body;
		if (ListDiffers(a.shapes.metas, b.shapes.metas, "metas", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.circles, b.shapes.circles, "circles", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.boxes, b.shapes.boxes, "boxes", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.capsules, b.shapes.capsules, "capsules", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.polygons, b.shapes.polygons, "polygons", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.segments, b.shapes.segments, "segments", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.chains, b.shapes.chains, "chains", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.chainVertices, b.shapes.chainVertices, "chainVertices", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.firstShapeIndices, b.shapes.firstShapeIndices, "firstShapeIndices", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.nextColliderIndices, b.shapes.nextColliderIndices, "nextColliderIndices", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.freeMetas, b.shapes.freeMetas, "freeMetas", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.freeCircles, b.shapes.freeCircles, "freeCircles", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.freeBoxes, b.shapes.freeBoxes, "freeBoxes", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.freeCapsules, b.shapes.freeCapsules, "freeCapsules", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.freePolygons, b.shapes.freePolygons, "freePolygons", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.freeSegments, b.shapes.freeSegments, "freeSegments", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.freeChains, b.shapes.freeChains, "freeChains", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.freeChainStarts, b.shapes.freeChainStarts, "freeChainStarts", field, out index))
			return .Shape;
		if (ListDiffers(a.shapes.freeChainCounts, b.shapes.freeChainCounts, "freeChainCounts", field, out index))
			return .Shape;
		if (ListDiffers(a.joints.metas, b.joints.metas, "metas", field, out index))
			return .Joint;
		if (ListDiffers(a.joints.distanceJoints, b.joints.distanceJoints, "distanceJoints", field, out index))
		{
			// Report the joint slot that owns the pool element.
			for (int slot < a.joints.metas.Count)
			{
				var meta = ref a.joints.metas[slot];
				if (meta.active && meta.poolIndex == index)
				{
					switch (meta.type)
					{
					case .Distance:
						index = slot;
						return .Joint;
					default:
					}
				}
			}
			return .Joint;
		}
		if (ListDiffers(a.joints.revoluteJoints, b.joints.revoluteJoints, "revoluteJoints", field, out index))
		{
			// Report the joint slot that owns the pool element.
			for (int slot < a.joints.metas.Count)
			{
				var meta = ref a.joints.metas[slot];
				if (meta.active && meta.poolIndex == index)
				{
					switch (meta.type)
					{
					case .Revolute:
						index = slot;
						return .Joint;
					default:
					}
				}
			}
			return .Joint;
		}
		if (ListDiffers(a.joints.prismaticJoints, b.joints.prismaticJoints, "prismaticJoints", field, out index))
		{
			// Report the joint slot that owns the pool element.
			for (int slot < a.joints.metas.Count)
			{
				var meta = ref a.joints.metas[slot];
				if (meta.active && meta.poolIndex == index)
				{
					switch (meta.type)
					{
					case .Prismatic:
						index = slot;
						return .Joint;
					default:
					}
				}
			}
			return .Joint;
		}
		if (ListDiffers(a.joints.wheelJoints, b.joints.wheelJoints, "wheelJoints", field, out index))
		{
			// Report the joint slot that owns the pool element.
			for (int slot < a.joints.metas.Count)
			{
				var meta = ref a.joints.metas[slot];
				if (meta.active && meta.poolIndex == index)
				{
					switch (meta.type)
					{
					case .Wheel:
						index = slot;
						return .Joint;
					default:
					}
				}
			}
			return .Joint;
		}
		if (ListDiffers(a.joints.mouseJoints, b.joints.mouseJoints, "mouseJoints", field, out index))
		{
			// Report the joint slot that owns the pool element.
			for (int slot < a.joints.metas.Count)
			{
				var meta = ref a.joints.metas[slot];
				if (meta.active && meta.poolIndex == index)
				{
					switch (meta.type)
					{
					case .Mouse:
						index = slot;
						return .Joint;
					default:
					}
				}
			}
			return .Joint;
		}
		if (ListDiffers(a.joints.auxJoints, b.joints.auxJoints, "auxJoints", field, out index))
		{
			// Report the joint slot that owns the pool element.
			for (int slot < a.joints.metas.Count)
			{
				var meta = ref a.joints.metas[slot];
				if (meta.active && meta.poolIndex == index)
				{
					switch (meta.type)
					{
					case .DampedRotarySpring, .RotaryLimit, .SimpleMotor:
						index = slot;
						return .Joint;
					default:
					}
				}
			}
			return .Joint;
		}
		if (ListDiffers(a.joints.weldJoints, b.joints.weldJoints, "weldJoints", field, out index))
		{
			// Report the joint slot that owns the pool element.
			for (int slot < a.joints.metas.Count)
			{
				var meta = ref a.joints.metas[slot];
				if (meta.active && meta.poolIndex == index)
				{
					switch (meta.type)
					{
					case .Weld:
						index = slot;
						return .Joint;
					default:
					}
				}
			}
			return .Joint;
		}
		if (ListDiffers(a.joints.frictionJoints, b.joints.frictionJoints, "frictionJoints", field, out index))
		{
			// Report the joint slot that owns the pool element.
			for (int slot < a.joints.metas.Count)
			{
				var meta = ref a.joints.metas[slot];
				if (meta.active && meta.poolIndex == index)
				{
					switch (meta.type)
					{
					case .Friction:
						index = slot;
						return .Joint;
					default:
					}
				}
			}
			return .Joint;
		}
		if (ListDiffers(a.joints.motorJoints, b.joints.motorJoints, "motorJoints", field, out index))
		{
			// Report the joint slot that owns the pool element.
			for (int slot < a.joints.metas.Count)
			{
				var meta = ref a.joints.metas[slot];
				if (meta.active && meta.poolIndex == index)
				{
					switch (meta.type)
					{
					case .Motor:
						index = slot;
						return .Joint;
					default:
					}
				}
			}
			return .Joint;
		}
		if (ListDiffers(a.joints.pulleyJoints, b.joints.pulleyJoints, "pulleyJoints", field, out index))
		{
			// Report the joint slot that owns the pool element.
			for (int slot < a.joints.metas.Count)
			{
				var meta = ref a.joints.metas[slot];
				if (meta.active && meta.poolIndex == index)
				{
					switch (meta.type)
					{
					case .Pulley:
						index = slot;
						return .Joint;
					default:
					}
				}
			}
			return .Joint;
		}
		if (ListDiffers(a.joints.gearJoints, b.joints.gearJoints, "gearJoints", field, out index))
		{
			// Report the joint slot that owns the pool element.
			for (int slot < a.joints.metas.Count)
			{
				var meta = ref a.joints.metas[slot];
				if (meta.active && meta.poolIndex == index)
				{
					switch (meta.type)
					{
					case .Gear:
						index = slot;
						return .Joint;
					default:
					}
				}
			}
			return .Joint;
		}
		if (ListDiffers(a.joints.grooveJoints, b.joints.grooveJoints, "grooveJoints", field, out index))
		{
			// Report the joint slot that owns the pool element.
			for (int slot < a.joints.metas.Count)
			{
				var meta = ref a.joints.metas[slot];
				if (meta.active && meta.poolIndex == index)
				{
					switch (meta.type)
					{
					case .Groove:
						index = slot;
						return .Joint;
					default:
					}
				}
			}
			return .Joint;
		}
		if (ListDiffers(a.joints.ratchetJoints, b.joints.ratchetJoints, "ratchetJoints", field, out index))
		{
			// Report the joint slot that owns the pool element.
			for (int slot < a.joints.metas.Count)
			{
				var meta = ref a.joints.metas[slot];
				if (meta.active && meta.poolIndex == index)
				{
					switch (meta.type)
					{
					case .Ratchet:
						index = slot;
						return .Joint;
					default:
					}
				}
			}
			return .Joint;
		}
		if (ListDiffers(a.joints.genericJoints, b.joints.genericJoints, "genericJoints", field, out index))
		{
			// Report the joint slot that owns the pool element.
			for (int slot < a.joints.metas.Count)
			{
				var meta = ref a.joints.metas[slot];
				if (meta.active && meta.poolIndex == index)
				{
					switch (meta.type)
					{
					case .Generic:
						index = slot;
						return .Joint;
					default:
					}
				}
			}
			return .Joint;
		}
		if (ListDiffers(a.joints.freeMetas, b.joints.freeMetas, "freeMetas", field, out index))
			return .Joint;
		if (ListDiffers(a.joints.freeDistanceJoints, b.joints.freeDistanceJoints, "freeDistanceJoints", field, out index))
			return .Joint;
		if (ListDiffers(a.joints.freeRevoluteJoints, b.joints.freeRevoluteJoints, "freeRevoluteJoints", field, out index))
			return .Joint;
		if (ListDiffers(a.joints.freePrismaticJoints, b.joints.freePrismaticJoints, "freePrismaticJoints", field, out index))
			return .Joint;
		if (ListDiffers(a.joints.freeWheelJoints, b.joints.freeWheelJoints, "freeWheelJoints", field, out index))
			return .Joint;
		if (ListDiffers(a.joints.freeMouseJoints, b.joints.freeMouseJoints, "freeMouseJoints", field, out index))
			return .Joint;
		if (ListDiffers(a.joints.freeAuxJoints, b.joints.freeAuxJoints, "freeAuxJoints", field, out index))
			return .Joint;
		if (ListDiffers(a.joints.freeWeldJoints, b.joints.freeWeldJoints, "freeWeldJoints", field, out index))
			return .Joint;
		if (ListDiffers(a.joints.freeFrictionJoints, b.joints.freeFrictionJoints, "freeFrictionJoints", field, out index))
			return .Joint;
		if (ListDiffers(a.joints.freeMotorJoints, b.joints.freeMotorJoints, "freeMotorJoints", field, out index))
			return .Joint;
		if (ListDiffers(a.joints.freePulleyJoints, b.joints.freePulleyJoints, "freePulleyJoints", field, out index))
			return .Joint;
		if (ListDiffers(a.joints.freeGearJoints, b.joints.freeGearJoints, "freeGearJoints", field, out index))
			return .Joint;
		if (ListDiffers(a.joints.freeGrooveJoints, b.joints.freeGrooveJoints, "freeGrooveJoints", field, out index))
			return .Joint;
		if (ListDiffers(a.joints.freeRatchetJoints, b.joints.freeRatchetJoints, "freeRatchetJoints", field, out index))
			return .Joint;
		if (ListDiffers(a.joints.freeGenericJoints, b.joints.freeGenericJoints, "freeGenericJoints", field, out index))
			return .Joint;
		if (ListDiffers(a.warmStartImpulses, b.warmStartImpulses, "warmStartImpulses", field, out index))
			return .Contact;
		if (a.pairStates.Count != b.pairStates.Count)
		{
			field.Set("pairStates.Count");
			index = -1;
			return .Pair;
		}
		for (int i < a.pairStates.Count)
		{
			PairState left = a.pairStates[i];
			PairState right = b.pairStates[i];
			right.tokenA = left.tokenA;
			right.tokenB = left.tokenB;
			index = i;
			if (Differs(&left, &right, "pairStates", field))
				return .Pair;
		}

		index = -1;
		if (Differs(&a.worldGravity, &b.worldGravity, "worldGravity", field))
			return .Settings;
		if (Differs(&a.stepDeltaTime, &b.stepDeltaTime, "stepDeltaTime", field))
			return .Settings;
		if (Differs(&a.worldBounds, &b.worldBounds, "worldBounds", field))
			return .Settings;
		if (Differs(&a.useWorldBounds, &b.useWorldBounds, "useWorldBounds", field))
			return .Settings;
		if (Differs(&a.worldBoundsMode, &b.worldBoundsMode, "worldBoundsMode", field))
			return .Settings;
		if (Differs(&a.maxCoordinate, &b.maxCoordinate, "maxCoordinate", field))
			return .Settings;
		if (Differs(&a.solverTunables.velocityIterations, &b.solverTunables.velocityIterations, "velocityIterations", field))
			return .Settings;
		if (Differs(&a.solverTunables.positionIterations, &b.solverTunables.positionIterations, "positionIterations", field))
			return .Settings;
		if (Differs(&a.solverTunables.subSteps, &b.solverTunables.subSteps, "subSteps", field))
			return .Settings;
		if (Differs(&a.solverTunables.contactHertz, &b.solverTunables.contactHertz, "contactHertz", field))
			return .Settings;
		if (Differs(&a.solverTunables.contactDampingRatio, &b.solverTunables.contactDampingRatio, "contactDampingRatio", field))
			return .Settings;
		if (Differs(&a.solverTunables.maxCorrection, &b.solverTunables.maxCorrection, "maxCorrection", field))
			return .Settings;
		if (Differs(&a.solverTunables.restitutionThreshold, &b.solverTunables.restitutionThreshold, "restitutionThreshold", field))
			return .Settings;
		if (Differs(&a.solverTunables.jointRecovery, &b.solverTunables.jointRecovery, "jointRecovery", field))
			return .Settings;
		if (Differs(&a.solverTunables.linearSleepThreshold, &b.solverTunables.linearSleepThreshold, "linearSleepThreshold", field))
			return .Settings;
		if (Differs(&a.solverTunables.angularSleepThreshold, &b.solverTunables.angularSleepThreshold, "angularSleepThreshold", field))
			return .Settings;
		if (Differs(&a.solverTunables.speculativeDistance, &b.solverTunables.speculativeDistance, "speculativeDistance", field))
			return .Settings;
		if (Differs(&a.solverTunables.internalEdgeRemoval, &b.solverTunables.internalEdgeRemoval, "internalEdgeRemoval", field))
			return .Settings;
		return .Same;
	}

	private static bool ListDiffers<T>(List<T> a, List<T> b, StringView name, String field, out int index)
	{
		for (index = 0; index < Math.Min(a.Count, b.Count); index++)
			if (Differs(a.Ptr + index, b.Ptr + index, name, field))
				return true;
		if (a.Count == b.Count)
		{
			index = -1;
			return false;
		}
		field.Set(name);
		field.Append(".Count");
		return true;
	}

	private static bool Differs<T>(T* a, T* b, StringView name, String field)
	{
		field.Set(name);
		if (MemberDiffers(typeof(T), (uint8*)a, (uint8*)b, field))
			return true;
		field.Clear();
		return false;
	}

	// Walks [Reflect] structs member by member (so padding is never
	// compared and the member can be named); anything else is compared as bytes.
	private static bool MemberDiffers(Type type, uint8* a, uint8* b, String path)
	{
		if (type.IsStruct && !type.IsPrimitive && !type.IsEnum)
		{
			if (let instance = type as TypeInstance)
			{
				bool reflected = false;
				for (let member in instance.GetFields())
				{
					if (member.IsStatic || member.IsConst)
						continue;
					reflected = true;
					int length = path.Length;
					path.Append('.');
					path.Append(member.Name);
					if (MemberDiffers(member.FieldType, a + member.MemberOffset, b + member.MemberOffset, path))
						return true;
					path.RemoveToEnd(length);
				}
				if (reflected)
					return false;
			}
		}
		return Internal.MemCmp(a, b, type.Size) != 0;
	}
}


// ---------------------------------------------------------------------------
// src/Serialization/StateHasher.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Serialization;

// Deterministic FNV-1a state hash. Bodies are visited in slot index order and
// inactive slots contribute a single marker, so the hash depends only on the
// simulation state and never on container iteration order. Float fields are
// hashed through their canonical IEEE-754 bit pattern (with -0.0 folded to
// +0.0f), which makes two bit-identical simulations hash identically.
public static class StateHasher
{
	public static uint64 Compute(BodyStorage storage, ShapeStorage shapes, JointStorage joints, uint64 tickCount, List<WarmStartImpulse> warmStart, List<PairState> pairs)
	{
		uint64 hash = ComputeBodies(storage, tickCount);
		HashShapes(ref hash, shapes);
		HashJoints(ref hash, joints);
		HashWarmStart(ref hash, warmStart);
		HashPairs(ref hash, pairs);
		return hash;
	}

	// Joint configuration, accumulated warm-start impulses and reaction state are
	// rollback state: two worlds with different joint impulses diverge next tick.
	private static void HashJoints(ref uint64 hash, JointStorage joints)
	{
		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.metas.Count);
		for (int i = 0; i < joints.metas.Count; i++)
		{
			var meta = ref joints.metas[i];
			hash = PhysicsMath.Fnv1aHash(hash, (uint8)meta.type);
			hash = PhysicsMath.Fnv1aHash(hash, meta.bodyA.index);
			hash = PhysicsMath.Fnv1aHash(hash, meta.bodyA.generation);
			hash = PhysicsMath.Fnv1aHash(hash, meta.bodyB.index);
			hash = PhysicsMath.Fnv1aHash(hash, meta.bodyB.generation);
			hash = PhysicsMath.Fnv1aHash(hash, meta.poolIndex);
			hash = PhysicsMath.Fnv1aHash(hash, meta.nextJointIndexA);
			hash = PhysicsMath.Fnv1aHash(hash, meta.nextJointIndexB);
			hash = PhysicsMath.Fnv1aHash(hash, meta.generation);
			hash = PhysicsMath.Fnv1aHash(hash, meta.active ? (uint8)1 : (uint8)0);
			hash = PhysicsMath.Fnv1aHash(hash, (uint32)(uint16)meta.flags);
			hash = PhysicsMath.Fnv1aHash(hash, meta.breakForce);
			hash = PhysicsMath.Fnv1aHash(hash, meta.breakTorque);
			hash = PhysicsMath.Fnv1aHash(hash, meta.reactionForce);
			hash = PhysicsMath.Fnv1aHash(hash, meta.reactionTorque);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.distanceJoints.Count);
		for (int i = 0; i < joints.distanceJoints.Count; i++)
		{
			var joint = ref joints.distanceJoints[i];
			hash = HashVector(hash, joint.localAnchorA);
			hash = HashVector(hash, joint.localAnchorB);
			hash = HashVector(hash, joint.worldAnchorB);
			hash = PhysicsMath.Fnv1aHash(hash, joint.minLength);
			hash = PhysicsMath.Fnv1aHash(hash, joint.maxLength);
			hash = PhysicsMath.Fnv1aHash(hash, joint.restLength);
			hash = PhysicsMath.Fnv1aHash(hash, joint.frequency);
			hash = PhysicsMath.Fnv1aHash(hash, joint.dampingRatio);
			hash = PhysicsMath.Fnv1aHash(hash, joint.impulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionImpulse);
			// Hashed only when set, so older joint scenes keep their hash.
			if (joint.stiffness != 0.0f || joint.damping != 0.0f)
			{
				hash = PhysicsMath.Fnv1aHash(hash, joint.stiffness);
				hash = PhysicsMath.Fnv1aHash(hash, joint.damping);
			}
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.revoluteJoints.Count);
		for (int i = 0; i < joints.revoluteJoints.Count; i++)
		{
			var joint = ref joints.revoluteJoints[i];
			hash = HashVector(hash, joint.localAnchorA);
			hash = HashVector(hash, joint.localAnchorB);
			hash = HashVector(hash, joint.worldAnchorB);
			hash = PhysicsMath.Fnv1aHash(hash, joint.referenceAngle);
			hash = PhysicsMath.Fnv1aHash(hash, joint.lowerAngle);
			hash = PhysicsMath.Fnv1aHash(hash, joint.upperAngle);
			hash = PhysicsMath.Fnv1aHash(hash, joint.motorSpeed);
			hash = PhysicsMath.Fnv1aHash(hash, joint.maxMotorTorque);
			hash = PhysicsMath.Fnv1aHash(hash, joint.frequency);
			hash = PhysicsMath.Fnv1aHash(hash, joint.dampingRatio);
			hash = HashVector(hash, joint.pointImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.lowerImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.upperImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.motorImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionTorqueImpulse);
			if (joint.motorStiffness != 0.0f || joint.motorDamping != 0.0f || joint.motorTarget != 0.0f)
			{
				hash = PhysicsMath.Fnv1aHash(hash, joint.motorStiffness);
				hash = PhysicsMath.Fnv1aHash(hash, joint.motorDamping);
				hash = PhysicsMath.Fnv1aHash(hash, joint.motorTarget);
			}
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.prismaticJoints.Count);
		for (int i = 0; i < joints.prismaticJoints.Count; i++)
		{
			var joint = ref joints.prismaticJoints[i];
			hash = HashVector(hash, joint.localAnchorA);
			hash = HashVector(hash, joint.localAnchorB);
			hash = HashVector(hash, joint.worldAnchorB);
			hash = HashVector(hash, joint.localAxisA);
			hash = PhysicsMath.Fnv1aHash(hash, joint.referenceAngle);
			hash = PhysicsMath.Fnv1aHash(hash, joint.lowerTranslation);
			hash = PhysicsMath.Fnv1aHash(hash, joint.upperTranslation);
			hash = PhysicsMath.Fnv1aHash(hash, joint.motorSpeed);
			hash = PhysicsMath.Fnv1aHash(hash, joint.maxMotorForce);
			hash = PhysicsMath.Fnv1aHash(hash, joint.perpImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.angularImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.lowerImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.upperImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.motorImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionTorqueImpulse);
			if (joint.motorStiffness != 0.0f || joint.motorDamping != 0.0f || joint.motorTarget != 0.0f)
			{
				hash = PhysicsMath.Fnv1aHash(hash, joint.motorStiffness);
				hash = PhysicsMath.Fnv1aHash(hash, joint.motorDamping);
				hash = PhysicsMath.Fnv1aHash(hash, joint.motorTarget);
			}
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.wheelJoints.Count);
		for (int i = 0; i < joints.wheelJoints.Count; i++)
		{
			var joint = ref joints.wheelJoints[i];
			hash = HashVector(hash, joint.localAnchorA);
			hash = HashVector(hash, joint.localAnchorB);
			hash = HashVector(hash, joint.worldAnchorB);
			hash = HashVector(hash, joint.localAxisA);
			hash = PhysicsMath.Fnv1aHash(hash, joint.frequency);
			hash = PhysicsMath.Fnv1aHash(hash, joint.dampingRatio);
			hash = PhysicsMath.Fnv1aHash(hash, joint.motorSpeed);
			hash = PhysicsMath.Fnv1aHash(hash, joint.maxMotorTorque);
			hash = PhysicsMath.Fnv1aHash(hash, joint.perpImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.springImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.motorImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionTorqueImpulse);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.mouseJoints.Count);
		for (int i = 0; i < joints.mouseJoints.Count; i++)
		{
			var joint = ref joints.mouseJoints[i];
			hash = HashVector(hash, joint.localAnchorA);
			hash = HashVector(hash, joint.target);
			hash = PhysicsMath.Fnv1aHash(hash, joint.maxForce);
			hash = PhysicsMath.Fnv1aHash(hash, joint.frequency);
			hash = PhysicsMath.Fnv1aHash(hash, joint.dampingRatio);
			hash = HashVector(hash, joint.pointImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionImpulse);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.auxJoints.Count);
		for (int i = 0; i < joints.auxJoints.Count; i++)
		{
			var joint = ref joints.auxJoints[i];
			hash = PhysicsMath.Fnv1aHash(hash, joint.referenceAngle);
			hash = PhysicsMath.Fnv1aHash(hash, joint.restAngle);
			hash = PhysicsMath.Fnv1aHash(hash, joint.lowerAngle);
			hash = PhysicsMath.Fnv1aHash(hash, joint.upperAngle);
			hash = PhysicsMath.Fnv1aHash(hash, joint.motorSpeed);
			hash = PhysicsMath.Fnv1aHash(hash, joint.maxMotorTorque);
			hash = PhysicsMath.Fnv1aHash(hash, joint.frequency);
			hash = PhysicsMath.Fnv1aHash(hash, joint.dampingRatio);
			hash = PhysicsMath.Fnv1aHash(hash, joint.springImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.lowerImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.upperImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.motorImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionTorqueImpulse);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.weldJoints.Count);
		for (int i = 0; i < joints.weldJoints.Count; i++)
		{
			var joint = ref joints.weldJoints[i];
			hash = HashVector(hash, joint.localAnchorA);
			hash = HashVector(hash, joint.localAnchorB);
			hash = HashVector(hash, joint.worldAnchorB);
			hash = PhysicsMath.Fnv1aHash(hash, joint.referenceAngle);
			hash = PhysicsMath.Fnv1aHash(hash, joint.stiffness);
			hash = PhysicsMath.Fnv1aHash(hash, joint.damping);
			hash = HashVector(hash, joint.pointImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.angularImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionTorqueImpulse);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.frictionJoints.Count);
		for (int i = 0; i < joints.frictionJoints.Count; i++)
		{
			var joint = ref joints.frictionJoints[i];
			hash = HashVector(hash, joint.localAnchorA);
			hash = HashVector(hash, joint.localAnchorB);
			hash = HashVector(hash, joint.worldAnchorB);
			hash = PhysicsMath.Fnv1aHash(hash, joint.maxForce);
			hash = PhysicsMath.Fnv1aHash(hash, joint.maxTorque);
			hash = HashVector(hash, joint.linearImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.angularImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionTorqueImpulse);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.motorJoints.Count);
		for (int i = 0; i < joints.motorJoints.Count; i++)
		{
			var joint = ref joints.motorJoints[i];
			hash = HashVector(hash, joint.linearOffset);
			hash = PhysicsMath.Fnv1aHash(hash, joint.angularOffset);
			hash = PhysicsMath.Fnv1aHash(hash, joint.correctionFactor);
			hash = PhysicsMath.Fnv1aHash(hash, joint.maxForce);
			hash = PhysicsMath.Fnv1aHash(hash, joint.maxTorque);
			hash = HashVector(hash, joint.linearImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.angularImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionTorqueImpulse);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.pulleyJoints.Count);
		for (int i = 0; i < joints.pulleyJoints.Count; i++)
		{
			var joint = ref joints.pulleyJoints[i];
			hash = HashVector(hash, joint.groundAnchorA);
			hash = HashVector(hash, joint.groundAnchorB);
			hash = HashVector(hash, joint.localAnchorA);
			hash = HashVector(hash, joint.localAnchorB);
			hash = PhysicsMath.Fnv1aHash(hash, joint.lengthA);
			hash = PhysicsMath.Fnv1aHash(hash, joint.lengthB);
			hash = PhysicsMath.Fnv1aHash(hash, joint.ratio);
			hash = PhysicsMath.Fnv1aHash(hash, joint.constant);
			hash = PhysicsMath.Fnv1aHash(hash, joint.impulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionImpulse);
		}

		// Gear references are part of the state: a peer must resolve the same two
		// joints for the constraint to be replayed identically.
		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.gearJoints.Count);
		for (int i = 0; i < joints.gearJoints.Count; i++)
		{
			var joint = ref joints.gearJoints[i];
			hash = PhysicsMath.Fnv1aHash(hash, (uint32)joint.jointA.index);
			hash = PhysicsMath.Fnv1aHash(hash, (uint32)joint.jointA.generation);
			hash = PhysicsMath.Fnv1aHash(hash, (uint32)joint.jointB.index);
			hash = PhysicsMath.Fnv1aHash(hash, (uint32)joint.jointB.generation);
			hash = PhysicsMath.Fnv1aHash(hash, joint.ratio);
			hash = PhysicsMath.Fnv1aHash(hash, joint.constant);
			hash = PhysicsMath.Fnv1aHash(hash, joint.impulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionImpulse);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.grooveJoints.Count);
		for (int i = 0; i < joints.grooveJoints.Count; i++)
		{
			var joint = ref joints.grooveJoints[i];
			hash = HashVector(hash, joint.localAnchorA);
			hash = HashVector(hash, joint.localGrooveB);
			hash = HashVector(hash, joint.localAnchorB);
			hash = HashVector(hash, joint.worldAnchorB);
			hash = PhysicsMath.Fnv1aHash(hash, joint.perpImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.axialImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionImpulse);
		}

		// The latched tooth is solver state: two peers that diverge on it would
		// ratchet differently, so it is part of the hash.
		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.ratchetJoints.Count);
		for (int i = 0; i < joints.ratchetJoints.Count; i++)
		{
			var joint = ref joints.ratchetJoints[i];
			hash = PhysicsMath.Fnv1aHash(hash, joint.referenceAngle);
			hash = PhysicsMath.Fnv1aHash(hash, joint.pitch);
			hash = PhysicsMath.Fnv1aHash(hash, joint.phase);
			hash = PhysicsMath.Fnv1aHash(hash, joint.toothAngle);
			hash = PhysicsMath.Fnv1aHash(hash, joint.impulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionTorqueImpulse);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.genericJoints.Count);
		for (int i = 0; i < joints.genericJoints.Count; i++)
		{
			var joint = ref joints.genericJoints[i];
			hash = HashVector(hash, joint.localAnchorA);
			hash = HashVector(hash, joint.localAnchorB);
			hash = HashVector(hash, joint.worldAnchorB);
			hash = PhysicsMath.Fnv1aHash(hash, joint.referenceAngle);
			hash = HashGenericAxis(hash, joint.linearX);
			hash = HashGenericAxis(hash, joint.linearY);
			hash = HashGenericAxis(hash, joint.angular);
			hash = HashVector(hash, joint.linearImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.angularImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, joint.reactionTorqueImpulse);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.freeMetas.Count);
		for (int i = 0; i < joints.freeMetas.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, joints.freeMetas[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.freeDistanceJoints.Count);
		for (int i = 0; i < joints.freeDistanceJoints.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, joints.freeDistanceJoints[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.freeRevoluteJoints.Count);
		for (int i = 0; i < joints.freeRevoluteJoints.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, joints.freeRevoluteJoints[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.freePrismaticJoints.Count);
		for (int i = 0; i < joints.freePrismaticJoints.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, joints.freePrismaticJoints[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.freeWheelJoints.Count);
		for (int i = 0; i < joints.freeWheelJoints.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, joints.freeWheelJoints[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.freeMouseJoints.Count);
		for (int i = 0; i < joints.freeMouseJoints.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, joints.freeMouseJoints[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.freeAuxJoints.Count);
		for (int i = 0; i < joints.freeAuxJoints.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, joints.freeAuxJoints[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.freeWeldJoints.Count);
		for (int i = 0; i < joints.freeWeldJoints.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, joints.freeWeldJoints[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.freeFrictionJoints.Count);
		for (int i = 0; i < joints.freeFrictionJoints.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, joints.freeFrictionJoints[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.freeMotorJoints.Count);
		for (int i = 0; i < joints.freeMotorJoints.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, joints.freeMotorJoints[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.freePulleyJoints.Count);
		for (int i = 0; i < joints.freePulleyJoints.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, joints.freePulleyJoints[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.freeGearJoints.Count);
		for (int i = 0; i < joints.freeGearJoints.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, joints.freeGearJoints[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.freeGrooveJoints.Count);
		for (int i = 0; i < joints.freeGrooveJoints.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, joints.freeGrooveJoints[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.freeRatchetJoints.Count);
		for (int i = 0; i < joints.freeRatchetJoints.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, joints.freeRatchetJoints[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)joints.freeGenericJoints.Count);
		for (int i = 0; i < joints.freeGenericJoints.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, joints.freeGenericJoints[i]);
	}

	// A configurable axis contributes its mode and every tuning value; unused
	// fields are still hashed so two authoring paths that differ invisibly to the
	// solver produce different hashes.
	private static uint64 HashGenericAxis(uint64 hash, GenericAxis axis)
	{
		var result = hash;
		result = PhysicsMath.Fnv1aHash(result, (uint8)axis.mode);
		result = PhysicsMath.Fnv1aHash(result, axis.lower);
		result = PhysicsMath.Fnv1aHash(result, axis.upper);
		result = PhysicsMath.Fnv1aHash(result, axis.stiffness);
		result = PhysicsMath.Fnv1aHash(result, axis.damping);
		result = PhysicsMath.Fnv1aHash(result, axis.motorSpeed);
		result = PhysicsMath.Fnv1aHash(result, axis.maxMotorForce);
		return result;
	}

	// The cached contact impulses decide next tick's trajectory, so a state hash
	// that ignored them could call two divergent futures identical. The mirror
	// list is emitted in deterministic manifold order.
	private static void HashPairs(ref uint64 hash, List<PairState> pairs)
	{
		hash = PhysicsMath.Fnv1aHash(hash, (uint32)pairs.Count);
		for (let pair in pairs)
		{
			hash = PhysicsMath.Fnv1aHash(hash, pair.slotA);
			hash = PhysicsMath.Fnv1aHash(hash, pair.generationA);
			hash = PhysicsMath.Fnv1aHash(hash, (uint32)pair.colliderA);
			hash = PhysicsMath.Fnv1aHash(hash, pair.slotB);
			hash = PhysicsMath.Fnv1aHash(hash, pair.generationB);
			hash = PhysicsMath.Fnv1aHash(hash, (uint32)pair.colliderB);
			hash = PhysicsMath.Fnv1aHash(hash, pair.isSensor ? (uint8)1 : (uint8)0);
		}
	}

	private static void HashWarmStart(ref uint64 hash, List<WarmStartImpulse> warmStart)
	{
		hash = PhysicsMath.Fnv1aHash(hash, (uint32)warmStart.Count);
		for (int i = 0; i < warmStart.Count; i++)
		{
			var impulse = ref warmStart[i];
			hash = PhysicsMath.Fnv1aHash(hash, impulse.pairKey);
			hash = PhysicsMath.Fnv1aHash(hash, impulse.subKey);
			hash = PhysicsMath.Fnv1aHash(hash, impulse.featureId);
			hash = HashVector(hash, impulse.position);
			hash = PhysicsMath.Fnv1aHash(hash, impulse.normalImpulse);
			hash = PhysicsMath.Fnv1aHash(hash, impulse.tangentImpulse);
		}
	}

	public static uint64 ComputeBodies(BodyStorage storage, uint64 tickCount)
	{
		uint64 hash = PhysicsMath.FnvOffsetBasis;
		hash = PhysicsMath.Fnv1aHash(hash, tickCount);

		int slotCount = storage.positions.Count;
		hash = PhysicsMath.Fnv1aHash(hash, (uint32)slotCount);

		for (int i = 0; i < slotCount; i++)
		{
			hash = PhysicsMath.Fnv1aHash(hash, (uint32)i);

			bool isActive = storage.active[i];
			hash = PhysicsMath.Fnv1aHash(hash, isActive ? (uint8)1 : (uint8)0);
			if (!isActive)
				continue;

			hash = PhysicsMath.Fnv1aHash(hash, storage.generations[i]);
			hash = PhysicsMath.Fnv1aHash(hash, (uint8)storage.flags[i]);
			hash = PhysicsMath.Fnv1aHash(hash, (uint8)storage.massModes[i]);
			hash = PhysicsMath.Fnv1aHash(hash, (uint8)storage.motions[i]);
			hash = PhysicsMath.Fnv1aHash(hash, storage.hasTargets[i] ? (uint8)1 : (uint8)0);
			if (storage.hasTargets[i])
			{
				hash = HashVector(hash, storage.targetPositions[i]);
				hash = PhysicsMath.Fnv1aHash(hash, storage.targetRotations[i]);
				if (storage.extras[i].targetDelay > 0)
					hash = PhysicsMath.Fnv1aHash(hash, storage.extras[i].targetDelay);
			}
			hash = PhysicsMath.Fnv1aHash(hash, (int32)storage.colliderTypes[i]);

			hash = HashVector(hash, storage.positions[i]);
			hash = HashVector(hash, storage.prevPositions[i]);
			hash = HashVector(hash, storage.velocities[i]);
			hash = PhysicsMath.Fnv1aHash(hash, storage.rotations[i]);
			hash = PhysicsMath.Fnv1aHash(hash, storage.prevRotations[i]);
			hash = PhysicsMath.Fnv1aHash(hash, storage.angularVelocities[i]);

			hash = PhysicsMath.Fnv1aHash(hash, storage.masses[i]);
			hash = PhysicsMath.Fnv1aHash(hash, storage.invMasses[i]);
			hash = PhysicsMath.Fnv1aHash(hash, storage.inertias[i]);
			hash = PhysicsMath.Fnv1aHash(hash, storage.invInertias[i]);
			hash = HashVector(hash, storage.centersOfMass[i]);
			hash = PhysicsMath.Fnv1aHash(hash, storage.gravityScales[i]);
			hash = PhysicsMath.Fnv1aHash(hash, storage.linearDampings[i]);
			hash = PhysicsMath.Fnv1aHash(hash, storage.angularDampings[i]);
			hash = PhysicsMath.Fnv1aHash(hash, storage.extras[i].additionalMass);
			hash = PhysicsMath.Fnv1aHash(hash, storage.extras[i].maxLinearSpeed);
			hash = PhysicsMath.Fnv1aHash(hash, storage.extras[i].maxAngularSpeed);
			hash = PhysicsMath.Fnv1aHash(hash, (int32)storage.extras[i].massOverrides);
			if (storage.extras[i].disallowSleep || storage.extras[i].sleepLinearSpeed != 0.0f || storage.extras[i].sleepAngularSpeed != 0.0f || storage.extras[i].sleepTime != 0.0f)
			{
				// Only hashed when set, so default bodies keep the golden hash.
				hash = PhysicsMath.Fnv1aHash(hash, storage.extras[i].disallowSleep ? 1 : 0);
				hash = PhysicsMath.Fnv1aHash(hash, storage.extras[i].sleepLinearSpeed);
				hash = PhysicsMath.Fnv1aHash(hash, storage.extras[i].sleepAngularSpeed);
				hash = PhysicsMath.Fnv1aHash(hash, storage.extras[i].sleepTime);
			}
			if (storage.extras[i].ignoredEffectors != 0)
				hash = PhysicsMath.Fnv1aHash(hash, storage.extras[i].ignoredEffectors);

			// Accumulators and rest timers are carried into the next tick, so they
			// are rollback state just like transforms and velocities.
			hash = HashVector(hash, storage.forces[i]);
			hash = PhysicsMath.Fnv1aHash(hash, storage.torques[i]);
			hash = PhysicsMath.Fnv1aHash(hash, storage.sleepTimers[i]);
			hash = PhysicsMath.Fnv1aHash(hash, storage.firstJointIndices[i]);
		}

		return hash;
	}

	public static uint64 ComputeJoints(JointStorage joints)
	{
		uint64 hash = PhysicsMath.FnvOffsetBasis;
		HashJoints(ref hash, joints);
		return hash;
	}

	// Touching pairs and the warm-start impulses carried with them.
	public static uint64 ComputePairs(List<WarmStartImpulse> warmStart, List<PairState> pairs)
	{
		uint64 hash = PhysicsMath.FnvOffsetBasis;
		HashWarmStart(ref hash, warmStart);
		HashPairs(ref hash, pairs);
		return hash;
	}

	public static uint64 ComputeShapes(ShapeStorage shapes)
	{
		uint64 hash = PhysicsMath.FnvOffsetBasis;
		HashShapes(ref hash, shapes);
		return hash;
	}

	private static uint64 HashVector(uint64 hash, Vector2D value)
	{
		var result = hash;
		result = PhysicsMath.Fnv1aHash(result, value.x);
		result = PhysicsMath.Fnv1aHash(result, value.y);
		return result;
	}

	private static void HashShapes(ref uint64 hash, ShapeStorage shapes)
	{
		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.circles.Count);
		for (int i = 0; i < shapes.circles.Count; i++)
		{
			var shape = ref shapes.circles[i];
			hash = PhysicsMath.Fnv1aHash(hash, shape.radius);
			hash = HashVector(hash, shape.offset);
			hash = PhysicsMath.Fnv1aHash(hash, shape.restitution);
			hash = PhysicsMath.Fnv1aHash(hash, shape.friction);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.boxes.Count);
		for (int i = 0; i < shapes.boxes.Count; i++)
		{
			var shape = ref shapes.boxes[i];
			hash = HashVector(hash, shape.halfExtents);
			hash = HashVector(hash, shape.offset);
			hash = PhysicsMath.Fnv1aHash(hash, shape.restitution);
			hash = PhysicsMath.Fnv1aHash(hash, shape.friction);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.capsules.Count);
		for (int i = 0; i < shapes.capsules.Count; i++)
		{
			var shape = ref shapes.capsules[i];
			hash = HashVector(hash, shape.p1);
			hash = HashVector(hash, shape.p2);
			hash = PhysicsMath.Fnv1aHash(hash, shape.radius);
			hash = PhysicsMath.Fnv1aHash(hash, shape.restitution);
			hash = PhysicsMath.Fnv1aHash(hash, shape.friction);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.polygons.Count);
		for (int i = 0; i < shapes.polygons.Count; i++)
		{
			var shape = ref shapes.polygons[i];
			hash = PhysicsMath.Fnv1aHash(hash, (int32)shape.count);
			for (int v = 0; v < shape.count && v < PolygonShape.MaxVertices; v++)
			{
				hash = HashVector(hash, shape.vertices[v]);
				hash = HashVector(hash, shape.normals[v]);
			}
			hash = PhysicsMath.Fnv1aHash(hash, shape.restitution);
			hash = PhysicsMath.Fnv1aHash(hash, shape.friction);
			if (shape.radius != 0.0f)
				hash = PhysicsMath.Fnv1aHash(hash, shape.radius);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.segments.Count);
		for (int i = 0; i < shapes.segments.Count; i++)
		{
			var shape = ref shapes.segments[i];
			hash = HashVector(hash, shape.p1);
			hash = HashVector(hash, shape.p2);
			hash = HashVector(hash, shape.ghostPrev);
			hash = HashVector(hash, shape.ghostNext);
			hash = PhysicsMath.Fnv1aHash(hash, shape.hasGhostVertices ? (uint8)1 : (uint8)0);
			hash = PhysicsMath.Fnv1aHash(hash, shape.isOneSided ? (uint8)1 : (uint8)0);
			hash = PhysicsMath.Fnv1aHash(hash, shape.restitution);
			hash = PhysicsMath.Fnv1aHash(hash, shape.friction);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.chains.Count);
		for (int i = 0; i < shapes.chains.Count; i++)
		{
			var shape = ref shapes.chains[i];
			hash = PhysicsMath.Fnv1aHash(hash, shape.start);
			hash = PhysicsMath.Fnv1aHash(hash, shape.count);
			hash = PhysicsMath.Fnv1aHash(hash, shape.loop ? (uint8)1 : (uint8)0);
			if (shape.isTwoSided)
				hash = PhysicsMath.Fnv1aHash(hash, (uint8)2);
			hash = PhysicsMath.Fnv1aHash(hash, shape.restitution);
			hash = PhysicsMath.Fnv1aHash(hash, shape.friction);
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.metas.Count);
		for (int i = 0; i < shapes.metas.Count; i++)
		{
			var meta = ref shapes.metas[i];
			hash = PhysicsMath.Fnv1aHash(hash, (int32)meta.type);
			hash = PhysicsMath.Fnv1aHash(hash, meta.filter.categoryBits);
			hash = PhysicsMath.Fnv1aHash(hash, meta.filter.maskBits);
			hash = PhysicsMath.Fnv1aHash(hash, meta.filter.groupIndex);
			hash = PhysicsMath.Fnv1aHash(hash, meta.restitution);
			hash = PhysicsMath.Fnv1aHash(hash, meta.friction);
			hash = PhysicsMath.Fnv1aHash(hash, meta.density);
			hash = PhysicsMath.Fnv1aHash(hash, meta.bodyIndex);
			hash = PhysicsMath.Fnv1aHash(hash, meta.nextShapeIndex);
			hash = PhysicsMath.Fnv1aHash(hash, meta.poolIndex);
			hash = PhysicsMath.Fnv1aHash(hash, meta.generation);
			hash = PhysicsMath.Fnv1aHash(hash, meta.active ? (uint8)1 : (uint8)0);
			hash = PhysicsMath.Fnv1aHash(hash, meta.isSensor ? (uint8)1 : (uint8)0);
			// Hashed only when non-default so worlds that never set a rule keep their hash.
			if (meta.frictionCombine != .Average || meta.restitutionCombine != .Average)
			{
				hash = PhysicsMath.Fnv1aHash(hash, (uint8)meta.frictionCombine);
				hash = PhysicsMath.Fnv1aHash(hash, (uint8)meta.restitutionCombine);
			}
			if (meta.reportContacts || meta.forceThreshold != 0.0f)
			{
				hash = PhysicsMath.Fnv1aHash(hash, meta.reportContacts ? (uint8)1 : (uint8)0);
				hash = PhysicsMath.Fnv1aHash(hash, meta.forceThreshold);
			}
			if (meta.oneWayDirection != .Zero || meta.surfaceSpeed != 0.0f)
			{
				hash = HashVector(hash, meta.oneWayDirection);
				hash = PhysicsMath.Fnv1aHash(hash, meta.oneWayCos);
				hash = PhysicsMath.Fnv1aHash(hash, meta.surfaceSpeed);
			}
			if (meta.effector.type != .None)
			{
				hash = PhysicsMath.Fnv1aHash(hash, (uint8)meta.effector.type);
				hash = PhysicsMath.Fnv1aHash(hash, meta.effector.layers);
				hash = HashVector(hash, meta.effector.vector);
				hash = PhysicsMath.Fnv1aHash(hash, meta.effector.strength);
				hash = PhysicsMath.Fnv1aHash(hash, (uint8)meta.effector.falloff);
				hash = PhysicsMath.Fnv1aHash(hash, meta.effector.distance);
				hash = PhysicsMath.Fnv1aHash(hash, meta.effector.massIndependent ? (uint8)1 : (uint8)0);
				hash = PhysicsMath.Fnv1aHash(hash, meta.effector.linearDrag);
				hash = PhysicsMath.Fnv1aHash(hash, meta.effector.angularDrag);
				hash = PhysicsMath.Fnv1aHash(hash, meta.effector.surfaceLevel);
			}
		}

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.firstShapeIndices.Count);
		for (int i = 0; i < shapes.firstShapeIndices.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, shapes.firstShapeIndices[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.chainVertices.Count);
		for (int i = 0; i < shapes.chainVertices.Count; i++)
			hash = HashVector(hash, shapes.chainVertices[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.freeMetas.Count);
		for (int i = 0; i < shapes.freeMetas.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, shapes.freeMetas[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.freeCircles.Count);
		for (int i = 0; i < shapes.freeCircles.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, shapes.freeCircles[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.freeBoxes.Count);
		for (int i = 0; i < shapes.freeBoxes.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, shapes.freeBoxes[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.freeCapsules.Count);
		for (int i = 0; i < shapes.freeCapsules.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, shapes.freeCapsules[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.freePolygons.Count);
		for (int i = 0; i < shapes.freePolygons.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, shapes.freePolygons[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.freeSegments.Count);
		for (int i = 0; i < shapes.freeSegments.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, shapes.freeSegments[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.freeChains.Count);
		for (int i = 0; i < shapes.freeChains.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, shapes.freeChains[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.freeChainStarts.Count);
		for (int i = 0; i < shapes.freeChainStarts.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, shapes.freeChainStarts[i]);

		hash = PhysicsMath.Fnv1aHash(hash, (uint32)shapes.freeChainCounts.Count);
		for (int i = 0; i < shapes.freeChainCounts.Count; i++)
			hash = PhysicsMath.Fnv1aHash(hash, shapes.freeChainCounts[i]);
	}
}


// ---------------------------------------------------------------------------
// src/SolverSettings.bf
// ---------------------------------------------------------------------------
namespace Stampede2D;

// Per-world solver tunables. The defaults reproduce the built-in behaviour bit
// for bit. Like gravity, they are world configuration: not part of snapshots or
// the hash, so lockstep peers must set the same values (SaveState carries them).
public struct SolverSettings
{
	public int velocityIterations = PhysicsSettings.VelocityIterations;
	public int positionIterations = PhysicsSettings.PositionIterations;
	// Solver passes per Step; detection still runs once. Above 1 each pass
	// integrates dt / subSteps with its own iterations.
	public int subSteps = 1;
	// 0 = rigid contacts with position correction. Above 0 contacts are soft
	// springs (clamped to a quarter of the substep rate) followed by
	// positionIterations relaxation passes.
	public float contactHertz = 0.0f;
	public float contactDampingRatio = 10.0f;
	// Largest position correction per pass, contacts and joints.
	public float maxCorrection = 0.2f;
	// Approach speeds below this do not bounce.
	public float restitutionThreshold = 0.25f;
	// Fraction of a rigid joint's position error removed per position iteration;
	// lower is softer.
	public float jointRecovery = 0.2f;
	public float linearSleepThreshold = PhysicsSettings.LinearSleepTolerance;
	public float angularSleepThreshold = PhysicsSettings.AngularSleepTolerance;
	// Shapes closer than this (at most BroadphaseMargin) get a contact before
	// they touch. 0 = off.
	public float speculativeDistance = 0.0f;
	// Ignore the covered faces of adjacent static box / polygon colliders, so
	// bodies do not catch on tile seams.
	public bool internalEdgeRemoval = false;

	// NaN fails every comparison, so the checks are written positively.
	public bool IsValid => velocityIterations >= 1 && velocityIterations <= 256
		&& positionIterations >= 0 && positionIterations <= 256
		&& subSteps >= 1 && subSteps <= 64
		&& contactHertz >= 0.0f && contactHertz <= float.MaxValue
		&& contactDampingRatio >= 0.0f && contactDampingRatio <= float.MaxValue
		&& maxCorrection > 0.0f && maxCorrection <= float.MaxValue
		&& restitutionThreshold >= 0.0f && restitutionThreshold <= float.MaxValue
		&& jointRecovery > 0.0f && jointRecovery <= 1.0f
		&& linearSleepThreshold >= 0.0f && linearSleepThreshold <= float.MaxValue
		&& angularSleepThreshold >= 0.0f && angularSleepThreshold <= float.MaxValue
		&& speculativeDistance >= 0.0f && speculativeDistance <= PhysicsSettings.BroadphaseMargin;
}

extension PhysicsWorld
{
	private SolverSettings solverTunables = .();

	public SolverSettings solverSettings
	{
		get
		{
			using (syncMonitor.Enter())
				return solverTunables;
		}
	}

	// Applies from the next step. False (nothing changed) for out-of-range values.
	public bool SetSolverSettings(SolverSettings settings)
	{
		if (!settings.IsValid)
			return false;
		using (syncMonitor.Enter())
			solverTunables = settings;
		return true;
	}
}


// ---------------------------------------------------------------------------
// src/Threading/JobSystem.bf
// ---------------------------------------------------------------------------
namespace Stampede2D.Threading;

// Body for one element of a dispatched range. A function pointer (not a
// delegate) keeps dispatch allocation-free: the caller passes whatever state it
// needs through `context` and no closure is ever created.
public typealias RangeBodyFunc = function void(void* context, int32 index);

// A host-owned scheduler that replaces the built-in pool (SetJobExecutor).
// DispatchRange must run body(context, i) exactly once for every i in
// [start, start + count), in any order and on any threads, and return only after
// all of them finished, with their writes visible to the caller. It must not
// allocate if Step() is to stay allocation free.
public interface IJobExecutor
{
	// Threads that may run range elements, including the caller. Read once, when
	// the executor is installed; it only affects how work is sliced.
	int32 ThreadCount { get; }

	void DispatchRange(int32 start, int32 count, RangeBodyFunc body, void* context);
}

// Persistent zero-allocation worker pool used to fan independent simulation
// stages across cores.
//
// Everything that allocates happens once in the constructor: the worker
// Threads, one WaitEvent per worker for wake-ups and one completion WaitEvent.
// Every DispatchRange afterwards only touches plain fields, two Interlocked
// counters, the wake events and the completion event, so a dispatch never
// creates objects, closures, boxes or strings.
//
// The calling thread is a first-class worker: it claims chunks from the same
// atomic cursor and only blocks on the completion event after the range is
// exhausted. With `workerCount == 0` the pool spawns nothing and executes every
// range inline on the calling thread, which is the single-thread parity mode.
//
// DispatchRange may be called from any single thread: the caller becomes the
// dispatcher for that call and executes range elements itself. Calls must not
// overlap (the dispatch slot is shared), which callers such as PhysicsWorld
// guarantee by serializing Step() behind one lock. Stop() likewise must not race
// an in-flight dispatch.
//
// Building with the STAMPEDE_NO_THREADS macro (BeefBuild -define=...) removes all
// thread creation: every pool then has zero workers and runs inline.
public class JobSystem
{
	// Safety cap for automatic pools so an implausible CPU count reported by the
	// platform cannot spawn an unbounded number of threads.
	public const int32 MaxWorkers = 256;

	// Indices are claimed in small chunks to keep Interlocked traffic low while
	// still guaranteeing that every index of the range runs exactly once.
	private const int32 RangeClaimSize = 16;

#if !STAMPEDE_NO_THREADS
	private List<Thread> workers = new .() ~ delete _;
	private List<WaitEvent> wakeEvents = new .() ~ delete _;
	private WaitEvent completionEvent;
#endif

	private IJobExecutor external; // host-owned, never deleted here

	private int32 workerCount;
	private bool started;

	// Dispatch state, only valid while a DispatchRange call is in flight.
	private int32 rangeStart;
	private int32 rangeCount;
	private RangeBodyFunc rangeBody;
	private void* rangeContext;

	// Next unclaimed index (in [0, rangeCount)) and the number of workers that
	// have not finished the current dispatch. Both are only touched atomically.
	private int32 nextIndex;
#if !STAMPEDE_NO_THREADS
	private int32 remainingWorkers;

	private volatile bool stopRequested;
#endif

	// Workers owned by the pool, excluding the calling thread.
	public int32 WorkerCount => workerCount;

	// Workers plus the calling thread, i.e. the maximum number of range elements
	// that can run concurrently.
	public int32 TotalThreadCount => workerCount + 1;

	public bool IsRunning => started;

	public bool IsExternal => external != null;

	public this()
	{
		Init(ComputeAutomaticWorkerCount());
	}

	public this(int32 workerCount)
	{
		Init(workerCount);
	}

	// Forwards every dispatch to the host's executor; spawns nothing.
	public this(IJobExecutor executor)
	{
		external = executor;
		workerCount = Math.Clamp(executor.ThreadCount - 1, 0, MaxWorkers);
		started = true;
	}

	public ~this()
	{
		Stop();
	}

	// One worker per logical CPU minus the calling thread, as the physics
	// pipeline plans specify. Machines with a single usable CPU fall back to the
	// inline single-thread mode.
	public static int32 ComputeAutomaticWorkerCount()
	{
#if STAMPEDE_NO_THREADS
		return 0;
#else
		int32 cpus = Platform.BfpSystem_GetNumLogicalCPUs(null);
		if (cpus <= 1)
			return 0;
		return Math.Clamp(cpus - 1, 0, MaxWorkers);
#endif
	}

	// Runs `body(context, start + i)` for every i in [0, count). Blocks until all
	// indices have completed. Callback execution order is intentionally
	// unspecified; every index runs exactly once on exactly one thread. The
	// calling thread participates as the dispatcher and may be any thread; only
	// one dispatch may be in flight at a time.
	public void DispatchRange(int32 start, int32 count, RangeBodyFunc body, void* context)
	{
		Debug.Assert(started);
		Debug.Assert(body != null);

		if (count <= 0)
			return;

		if (external != null)
		{
			external.DispatchRange(start, count, body, context);
			return;
		}

		if (workerCount == 0)
		{
			for (int32 i = 0; i < count; i++)
				body(context, start + i);
			return;
		}

#if !STAMPEDE_NO_THREADS
		// Publish the dispatch, then the SeqCst exchanges reset the atomic
		// counters and hand the release edge to every thread that claims work.
		rangeStart = start;
		rangeCount = count;
		rangeBody = body;
		rangeContext = context;
		Interlocked.Exchange(ref nextIndex, 0);
		Interlocked.Exchange(ref remainingWorkers, workerCount);

		for (int32 i = 0; i < workerCount; i++)
			wakeEvents[i].Set();

		// The calling thread participates instead of idling while the workers run.
		ExecuteRange();

		completionEvent.WaitFor();
#endif
	}

	public void DispatchRange(int32 start, int32 count, RangeBodyFunc body)
	{
		DispatchRange(start, count, body, null);
	}

	// Joins and deletes every worker. Safe to call more than once, but it must not
	// race a DispatchRange call.
	public void Stop()
	{
		if (!started)
			return;
		started = false;

#if !STAMPEDE_NO_THREADS
		if (workerCount == 0 || external != null)
			return;

		stopRequested = true;
		Interlocked.Fence();

		for (int32 i = 0; i < workerCount; i++)
			wakeEvents[i].Set();

		for (int32 i = 0; i < workers.Count; i++)
		{
			Thread thread = workers[i];
			thread.Join();
			delete thread;
		}
		workers.Clear();

		for (int32 i = 0; i < wakeEvents.Count; i++)
			delete wakeEvents[i];
		wakeEvents.Clear();

		DeleteAndNullify!(completionEvent);
#endif
	}

	private void Init(int32 requestedWorkerCount)
	{
		Debug.Assert(requestedWorkerCount >= 0);
		started = true;

#if STAMPEDE_NO_THREADS
		workerCount = 0;
#else
		workerCount = Math.Clamp(requestedWorkerCount, 0, MaxWorkers);

		if (workerCount == 0)
			return;

		completionEvent = new .();
		wakeEvents.Reserve(workerCount);
		workers.Reserve(workerCount);

		for (int32 i = 0; i < workerCount; i++)
		{
			wakeEvents.Add(new .());

			// Each thread owns one captured index for its whole life; this is the
			// only closure the pool ever creates.
			int32 workerIndex = i;
			Thread thread = new Thread(new () => WorkerProc(workerIndex));
			workers.Add(thread);
			thread.Start(false);
		}
#endif
	}

#if !STAMPEDE_NO_THREADS

	// Worker loop: sleep until a dispatch or shutdown wake-up arrives, drain the
	// range, then publish completion. The wake event is auto-reset, so exactly
	// one signal is consumed per dispatch and no wake-up is ever lost.
	private void WorkerProc(int32 index)
	{
		WaitEvent wakeEvent = wakeEvents[index];
		while (true)
		{
			wakeEvent.WaitFor();
			if (stopRequested)
				return;

			ExecuteRange();

			if (Interlocked.Decrement(ref remainingWorkers) == 0)
				completionEvent.Set();
		}
	}

	// Claims chunks from the shared atomic cursor until the range is exhausted.
	// Reads of the dispatch fields happen after an Interlocked operation, so they
	// observe everything the dispatcher published before resetting the counters.
	private void ExecuteRange()
	{
		while (true)
		{
			int32 chunkStart = Interlocked.Add(ref nextIndex, RangeClaimSize) - RangeClaimSize;
			if (chunkStart >= rangeCount)
				return;

			int32 chunkEnd = Math.Min(chunkStart + RangeClaimSize, rangeCount);
			int32 start = rangeStart;
			RangeBodyFunc body = rangeBody;
			void* context = rangeContext;
			for (int32 i = chunkStart; i < chunkEnd; i++)
				body(context, start + i);
		}
	}
#endif
}
