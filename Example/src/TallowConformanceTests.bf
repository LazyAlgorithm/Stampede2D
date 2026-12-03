using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Example;

// Headless replay of Tallow's planar provider tests against Stampede2D. Run with
// `Example --test-tallow-contract`. TallowWorld is a test-only copy of the
// PhysicsWorld2D contract shape (not an adapter); it follows docs/tallow-provider.md.
// Scene/ECS parts of Tallow's tests are left out; only provider behaviour is replayed.
// The whole suite runs with 0 and 4 workers and every tick's state hash must match.

public enum TallowShape
{
	Box,
	Circle,
	Capsule, // Along local +Y, halfExtents.y = half straight section
	Polygon,
	EdgeChain
}

public struct TallowDesc
{
	public BodyTransform pose = .(.Zero, 0.0f);
	public Vector2D halfExtents = .(0.5f, 0.5f);
	public float radius = 0.5f;
	public BodyMotion motion = .Static;
	public TallowShape shape = .Box;
	public bool sensor;
	public int pointCount;
	public Vector2D[8] points;
}

public struct TallowSettings
{
	public float mass = 1.0f;
	public float gravityScale = 1.0f;
	public float linearDamping;
	public float angularDamping;
	public float friction = 0.5f;
	public float restitution;
	public uint32 membership = 1;
	public uint32 mask = uint32.MaxValue;
	public bool allowSleep = true;
	public bool continuous;
	public bool freezeRotation;
}

public struct TallowColliderSettings
{
	public float mass = 1.0f;
	public float friction = 0.5f;
	public float restitution;
	public uint32 membership = 1;
	public uint32 mask = uint32.MaxValue;
}

public struct TallowVelocity
{
	public Vector2D linear;
	public float angular;
}

public struct TallowControls
{
	public int32 limitEnabled;
	public int32 motorEnabled;
	public float minimum;
	public float maximum;
	public float targetPosition;
	public float targetVelocity;
	public float stiffness;
	public float damping;
	public float maxForce;
}

public enum TallowJointKind
{
	Fixed,
	Hinge,
	Slider,
	Rope,
	Spring
}

public class TallowWorld
{
	private class Collider
	{
		public ShapeId shape;
		public float area;
		public float mass;
		public float friction;
		public float restitution;
		public CombineRule frictionCombine;
		public CombineRule restitutionCombine;
		public uint32 membership;
		public uint32 mask;
		public bool sensor;
	}

	// shortcut: the cached settings go stale if RestoreState rolls back a settings edit.
	private class Body
	{
		public BodyId id;
		public float gravityScale;
		public float linearDamping;
		public float angularDamping;
		public bool allowSleep;
		public bool continuous;
		public bool freezeRotation;
		public List<Collider> colliders = new .() ~ DeleteContainerAndItems!(_);
	}

	public PhysicsWorld world ~ delete _;
	private Dictionary<uint32, Body> bodies = new .() ~ DeleteDictionaryAndValues!(_);
	private List<uint64> hashes; // Not owned

	public this(int32 workers, List<uint64> hashes)
	{
		world = new .(workers);
		world.useWorldBounds = false;
		world.reportFixedPairs = true;
		world.fixedOnlyAutomaticCcd = true;
		// At the default 0.25 a resting body with restitution 0.5+ keeps micro-bouncing.
		SolverSettings settings = world.solverSettings;
		settings.restitutionThreshold = 1.0f;
		world.SetSolverSettings(settings);
		this.hashes = hashes;
	}

	private static bool Finite(float v) => v == v && Math.Abs(v) <= float.MaxValue;
	private static bool Finite(Vector2D v) => Finite(v.x) && Finite(v.y);
	private static bool Positive(float v) => v > 0.0f && v <= float.MaxValue;
	private static bool NonNegative(float v) => v >= 0.0f && v <= float.MaxValue;

	// Zero membership and mask means "default filter" to the engine; a negative group means nothing.
	private static CollisionFilter Filter(uint32 membership, uint32 mask)
	{
		return .(membership, mask, (membership == 0 && mask == 0) ? -1 : 0);
	}

	// Live handle of this world only (engine tokens are unique across worlds).
	private Body Find(uint32 token)
	{
		Body body;
		if (!bodies.TryGetValue(token, out body) || !world.IsBodyValid(body.id))
			return null;
		return body;
	}

	private BodyMotion MotionOf(Body body)
	{
		BodyMotion motion;
		world.TryGetMotion(body.id, out motion);
		return motion;
	}

	private bool AddShape(Body body, TallowDesc desc, Vector2D centre, TallowColliderSettings settings, float localAngle, bool sensor)
	{
		var desc;
		if (!Positive(settings.mass) || !NonNegative(settings.friction) || !(settings.restitution >= 0.0f && settings.restitution <= 1.0f)
			|| !Finite(centre) || !Finite(localAngle))
			return false;

		Collider collider = new .();
		collider.mass = settings.mass;
		collider.friction = settings.friction;
		collider.restitution = settings.restitution;
		collider.membership = settings.membership;
		collider.mask = settings.mask;
		collider.area = 1.0f;
		ColliderSettings engine = .();
		engine.friction = settings.friction;
		engine.restitution = settings.restitution;
		engine.filter = Filter(settings.membership, settings.mask);

		ColliderDesc shape = default;
		float angle = localAngle;
		bool valid = true;
		switch (desc.shape)
		{
		case .Box:
			valid = Positive(desc.halfExtents.x) && Positive(desc.halfExtents.y);
			collider.area = 4.0f * desc.halfExtents.x * desc.halfExtents.y;
			shape = .Box(desc.halfExtents.x * 2.0f, desc.halfExtents.y * 2.0f);
		case .Circle:
			valid = Positive(desc.radius);
			collider.area = Math.PI_f * desc.radius * desc.radius;
			shape = .Circle(desc.radius);
		case .Capsule:
			valid = Positive(desc.radius) && NonNegative(desc.halfExtents.y);
			collider.area = Math.PI_f * desc.radius * desc.radius + 4.0f * desc.radius * desc.halfExtents.y;
			shape = .Capsule(desc.halfExtents.y, desc.radius);
			angle += Math.PI_f * 0.5f;
		case .Polygon:
			PolygonShape hull;
			valid = PolygonShape.FromPoints(Span<Vector2D>(&desc.points[0], desc.pointCount), out hull);
			if (valid)
			{
				float twice = 0.0f;
				for (int i < hull.count)
					twice += Vector2D.Cross(hull.vertices[i], hull.vertices[(i + 1) % hull.count]);
				collider.area = twice * 0.5f;
				shape = .Polygon(Span<Vector2D>(&hull.vertices[0], hull.count));
			}
		case .EdgeChain:
			valid = desc.pointCount >= 2;
		}

		if (valid)
		{
			engine.density = settings.mass / collider.area;
			if (desc.shape == .EdgeChain)
			{
				Vector2D[8] points = default;
				float c = Math.Cos(angle);
				float s = Math.Sin(angle);
				for (int i < desc.pointCount)
				{
					Vector2D p = desc.points[i];
					points[i] = centre + .(p.x * c - p.y * s, p.x * s + p.y * c);
				}
				collider.shape = world.AddChainShape(body.id, Span<Vector2D>(&points[0], desc.pointCount), false,
					engine.restitution, engine.friction, engine.filter, 1.0f, true);
			}
			else
				collider.shape = world.AddCollider(body.id, shape, centre, engine, angle);
			valid = collider.shape.IsValid;
		}

		if (!valid)
		{
			delete collider;
			return false;
		}
		body.colliders.Add(collider);
		if (sensor)
		{
			collider.sensor = true;
			world.SetShapeSensor(collider.shape, true);
		}
		return true;
	}

	public uint32 CreateConfiguredBody(TallowDesc desc, Vector2D centre, TallowSettings settings, float localAngle = 0.0f)
	{
		BodyId id = world.CreateBody(desc.pose.position, settings.mass, desc.motion == .Static, settings.gravityScale, settings.freezeRotation, true);
		if (!id.IsValid)
			return 0;

		Body body = new .();
		body.id = id;
		body.gravityScale = settings.gravityScale;
		body.linearDamping = settings.linearDamping;
		body.angularDamping = settings.angularDamping;
		body.allowSleep = settings.allowSleep;
		body.continuous = settings.continuous;
		body.freezeRotation = settings.freezeRotation;
		world.SetRotation(id, desc.pose.rotation);

		TallowColliderSettings collider = .() { mass = settings.mass, friction = settings.friction, restitution = settings.restitution,
			membership = settings.membership, mask = settings.mask };
		if (!AddShape(body, desc, centre, collider, localAngle, desc.sensor))
		{
			world.DestroyBody(id);
			delete body;
			return 0;
		}

		world.SetMotion(id, desc.motion);
		if (desc.shape == .EdgeChain && desc.motion == .Dynamic)
			world.SetAdditionalMass(id, settings.mass);
		world.SetLinearDamping(id, settings.linearDamping);
		world.SetAngularDamping(id, settings.angularDamping);
		world.SetAllowSleep(id, settings.allowSleep);
		world.SetContinuous(id, settings.continuous);

		uint32 token = world.GetBodyToken(id);
		bodies[token] = body;
		return token;
	}

	public uint32 CreateBody(TallowDesc desc) => CreateConfiguredBody(desc, .Zero, .());

	public int32 AddCollider(uint32 token, TallowDesc desc, Vector2D centre, TallowColliderSettings settings, float localAngle)
	{
		Body body = Find(token);
		if (body == null || !AddShape(body, desc, centre, settings, localAngle, desc.sensor))
			return -1;
		return (int32)body.colliders.Count - 1;
	}

	public int ColliderCount(uint32 token) => Find(token) == null ? -1 : world.GetShapeCount(Find(token).id);

	private Collider ColliderOf(uint32 token, int index)
	{
		Body body = Find(token);
		return (body == null || index < 0 || index >= body.colliders.Count) ? null : body.colliders[index];
	}

	public bool SetColliderMass(uint32 token, int index, float mass)
	{
		Collider c = ColliderOf(token, index);
		if (c == null || !Positive(mass))
			return false;
		if (c.mass != mass)
		{
			c.mass = mass;
			world.SetShapeDensity(c.shape, mass / c.area);
		}
		return true;
	}

	public bool SetColliderFriction(uint32 token, int index, float value)
	{
		Collider c = ColliderOf(token, index);
		if (c == null || !NonNegative(value))
			return false;
		if (c.friction != value)
		{
			c.friction = value;
			world.SetShapeFriction(c.shape, value);
		}
		return true;
	}

	public bool SetColliderRestitution(uint32 token, int index, float value)
	{
		Collider c = ColliderOf(token, index);
		if (c == null || !(value >= 0.0f && value <= 1.0f))
			return false;
		if (c.restitution != value)
		{
			c.restitution = value;
			world.SetShapeRestitution(c.shape, value);
		}
		return true;
	}

	public bool SetColliderFrictionCombine(uint32 token, int index, CombineRule rule)
	{
		Collider c = ColliderOf(token, index);
		if (c == null || (uint8)rule > (uint8)CombineRule.Maximum)
			return false;
		if (c.frictionCombine != rule)
		{
			c.frictionCombine = rule;
			world.SetShapeFrictionCombine(c.shape, rule);
		}
		return true;
	}

	public bool SetColliderRestitutionCombine(uint32 token, int index, CombineRule rule)
	{
		Collider c = ColliderOf(token, index);
		if (c == null || (uint8)rule > (uint8)CombineRule.Maximum)
			return false;
		if (c.restitutionCombine != rule)
		{
			c.restitutionCombine = rule;
			world.SetShapeRestitutionCombine(c.shape, rule);
		}
		return true;
	}

	public bool SetColliderFilter(uint32 token, int index, uint32 membership, uint32 mask)
	{
		Collider c = ColliderOf(token, index);
		if (c == null)
			return false;
		if (c.membership != membership || c.mask != mask)
		{
			c.membership = membership;
			c.mask = mask;
			world.SetShapeCollisionFilter(c.shape, Filter(membership, mask));
		}
		return true;
	}

	public bool SetColliderSensor(uint32 token, int index, bool sensor)
	{
		Collider c = ColliderOf(token, index);
		if (c == null)
			return false;
		if (c.sensor != sensor)
		{
			c.sensor = sensor;
			world.SetShapeSensor(c.shape, sensor);
		}
		return true;
	}

	public bool SetCollisionFilter(uint32 token, uint32 membership, uint32 mask) => SetColliderFilter(token, 0, membership, mask);
	public bool SetSensor(uint32 token, bool sensor) => SetColliderSensor(token, 0, sensor);
	public bool SetFriction(uint32 token, float value) => SetColliderFriction(token, 0, value);
	public bool SetRestitution(uint32 token, float value) => SetColliderRestitution(token, 0, value);
	public bool SetFrictionCombine(uint32 token, CombineRule rule) => SetColliderFrictionCombine(token, 0, rule);
	public bool SetRestitutionCombine(uint32 token, CombineRule rule) => SetColliderRestitutionCombine(token, 0, rule);
	public bool SetMass(uint32 token, float mass) => SetColliderMass(token, 0, mass);

	public bool SetGravityScale(uint32 token, float scale)
	{
		Body body = Find(token);
		if (body == null || !Finite(scale))
			return false;
		if (body.gravityScale != scale)
		{
			body.gravityScale = scale;
			world.SetGravityScale(body.id, scale);
		}
		return true;
	}

	public bool SetLinearDamping(uint32 token, float damping)
	{
		Body body = Find(token);
		if (body == null || !NonNegative(damping))
			return false;
		if (body.linearDamping != damping)
		{
			body.linearDamping = damping;
			world.SetLinearDamping(body.id, damping);
		}
		return true;
	}

	public bool SetAngularDamping(uint32 token, float damping)
	{
		Body body = Find(token);
		if (body == null || !NonNegative(damping))
			return false;
		if (body.angularDamping != damping)
		{
			body.angularDamping = damping;
			world.SetAngularDamping(body.id, damping);
		}
		return true;
	}

	public bool SetContinuous(uint32 token, bool enabled)
	{
		Body body = Find(token);
		if (body == null)
			return false;
		if (body.continuous != enabled)
		{
			body.continuous = enabled;
			world.SetContinuous(body.id, enabled);
			world.WakeBody(body.id);
		}
		return true;
	}

	public bool SetFreezeRotation(uint32 token, bool enabled)
	{
		Body body = Find(token);
		if (body == null)
			return false;
		if (body.freezeRotation != enabled)
		{
			body.freezeRotation = enabled;
			world.SetFreezeRotation(body.id, enabled);
			if (enabled)
				world.SetAngularVelocity(body.id, 0.0f);
		}
		return true;
	}

	public bool SetAllowSleep(uint32 token, bool enabled)
	{
		Body body = Find(token);
		if (body == null)
			return false;
		if (body.allowSleep != enabled)
		{
			body.allowSleep = enabled;
			world.SetAllowSleep(body.id, enabled);
		}
		return true;
	}

	public bool SetMotion(uint32 token, BodyMotion motion)
	{
		Body body = Find(token);
		if (body == null)
			return false;
		world.SetMotion(body.id, motion);
		return true;
	}

	public int BodyStatus(uint32 token)
	{
		Body body = Find(token);
		BodyStatus2D status = default;
		if (body == null || !world.TryGetBodyStatus(body.id, out status))
			return -1;
		// Tallow reports the CCD bit on dynamic and kinematic bodies only.
		return (int)status & ((status & .Static) != 0 ? 29 : 31);
	}

	public bool GetVelocity(uint32 token, out TallowVelocity velocity)
	{
		velocity = default;
		Body body = Find(token);
		return body != null && world.TryGetVelocity(body.id, out velocity.linear) && world.TryGetAngularVelocity(body.id, out velocity.angular);
	}

	public bool SetVelocity(uint32 token, TallowVelocity velocity)
	{
		Body body = Find(token);
		if (body == null || !Finite(velocity.linear) || !Finite(velocity.angular))
			return false;
		world.SetVelocity(body.id, velocity.linear);
		world.SetAngularVelocity(body.id, body.freezeRotation ? 0.0f : velocity.angular);
		return true;
	}

	public bool Push(uint32 token, int operation, Vector2D value)
	{
		Body body = Find(token);
		if (body == null || !Finite(value) || MotionOf(body) != .Dynamic)
			return false;
		switch (operation)
		{
		case 0: world.ApplyForce(body.id, value);
		case 1: world.ApplyImpulse(body.id, value);
		case 2: world.ApplyTorque(body.id, value.x);
		case 3: world.ApplyAngularImpulse(body.id, value.x);
		default: return false;
		}
		return true;
	}

	public bool PushAtPoint(uint32 token, int operation, Vector2D value, Vector2D point)
	{
		Body body = Find(token);
		if (body == null || !Finite(value) || !Finite(point) || MotionOf(body) != .Dynamic)
			return false;
		switch (operation)
		{
		case 0: world.ApplyForceAtPoint(body.id, value, point);
		case 1: world.ApplyImpulseAtPoint(body.id, value, point);
		default: return false;
		}
		return true;
	}

	public bool SleepOperation(uint32 token, int operation)
	{
		Body body = Find(token);
		if (body == null || !world.BodySleepOperation(body.id, operation))
			return false;
		// A refused sleep request still returns true from the engine.
		return operation != 0 || world.IsBodySleeping(body.id);
	}

	public bool WakeBody(uint32 token)
	{
		Body body = Find(token);
		return body != null && world.WakeBody(body.id);
	}

	public bool SetKinematicTarget(uint32 token, BodyTransform pose)
	{
		Body body = Find(token);
		if (body == null || !Finite(pose.position) || !Finite(pose.rotation) || MotionOf(body) != .Kinematic)
			return false;
		world.SetKinematicTarget(body.id, pose.position, pose.rotation);
		return true;
	}

	public bool GetPose(uint32 token, out BodyTransform pose)
	{
		pose = .(.Zero, 0.0f);
		Body body = Find(token);
		return body != null && world.TryGetPosition(body.id, out pose.position) && world.TryGetRotation(body.id, out pose.rotation);
	}

	public bool SetPose(uint32 token, BodyTransform pose)
	{
		Body body = Find(token);
		if (body == null || !Finite(pose.position) || !Finite(pose.rotation))
			return false;
		world.SetPose(body.id, pose.position, pose.rotation);
		return true;
	}

	public bool DestroyBody(uint32 token)
	{
		Body body = Find(token);
		return body != null && world.TryDestroyBody(body.id);
	}

	public bool SetGravity(Vector2D gravity)
	{
		if (!Finite(gravity))
			return false;
		world.gravity = gravity;
		return true;
	}

	public bool Step(float deltaTime)
	{
		if (!Positive(deltaTime))
			return false;
		world.Step(deltaTime);
		hashes.Add(world.ComputeStateHash());
		return true;
	}

	public bool PrepareQueries()
	{
		world.PrepareQueries();
		return true;
	}

	public bool RefreshContacts() => world.RefreshContacts();
	public bool PairTouching(uint32 a, uint32 b, bool sensor) => world.PairTouching(a, b, sensor);
	public int PairEvents(Span<PairEvent> events) => world.PairEvents(events);
	public int Contacts(Span<Contact2D> contacts) => world.Contacts(contacts, true);
	public int ProbeBodyContacts(uint32 body, Span<uint32> peers) => Find(body) == null ? -1 : world.ProbeBodyContacts(body, peers);
	public int DebugLines(uint32 mode, Span<DebugLine2D> lines) => world.DebugLines((DebugLineMode)mode, lines);

	private bool RayInput(Vector2D origin, Vector2D direction, float distance, uint32 exclude)
	{
		return Finite(origin) && Finite(direction) && Math.Abs(direction.Length - 1.0f) < 0.001f && Positive(distance)
			&& (exclude == 0 || Find(exclude) != null);
	}

	public bool RaycastHit(Vector2D origin, Vector2D direction, float distance, uint32 mask, uint32 exclude, bool sensors, out RayHit hit)
	{
		hit = default;
		return RayInput(origin, direction, distance, exclude) && world.Raycast(origin, direction, distance, ref hit, mask, exclude, sensors) == 1;
	}

	public int RaycastAll(Vector2D origin, Vector2D direction, float distance, uint32 mask, uint32 exclude, bool sensors, Span<RayHit> hits)
	{
		if (!RayInput(origin, direction, distance, exclude))
			return -1;
		return world.RaycastAll(origin, direction, distance, hits, mask, exclude, sensors);
	}

	// Closest solid body, 0 on a miss.
	public uint32 Raycast(Vector2D origin, Vector2D direction, float distance, out float hitDistance)
	{
		RayHit hit;
		bool found = RaycastHit(origin, direction, distance, uint32.MaxValue, 0, false, out hit);
		hitDistance = hit.distance;
		return found ? hit.bodyToken : 0;
	}

	public int QueryShape(TallowDesc desc, Vector2D direction, float distance, uint32 mask, uint32 exclude, bool sensors, Span<RayHit> hits)
	{
		ColliderDesc shape = default;
		float angle = desc.pose.rotation;
		switch (desc.shape)
		{
		case .Box: shape = .Box(desc.halfExtents.x * 2.0f, desc.halfExtents.y * 2.0f);
		case .Circle: shape = .Circle(desc.radius);
		case .Capsule:
			shape = .Capsule(desc.halfExtents.y, desc.radius);
			angle += Math.PI_f * 0.5f;
		default: return -1;
		}
		return world.QueryShape(shape, desc.pose.position, angle, direction, distance, hits, mask, exclude, sensors);
	}

	public uint32 CreateJoint(uint32 a, uint32 b, TallowJointKind kind, Vector2D anchorA, Vector2D anchorB,
		float length, float stiffness, float damping, bool collide)
	{
		Body bodyA = Find(a);
		Body bodyB = Find(b);
		if (bodyA == null || bodyB == null)
			return 0;
		JointId id = .Invalid;
		switch (kind)
		{
		case .Fixed: id = world.CreateFixedJoint(bodyA.id, bodyB.id, .(anchorA, 0.0f), .(anchorB, 0.0f), collide);
		case .Hinge: id = world.CreateHingeJoint(bodyA.id, bodyB.id, anchorA, anchorB, collide);
		case .Slider: id = world.CreateSliderJoint(bodyA.id, bodyB.id, anchorA, anchorB, .(1.0f, 0.0f), .(1.0f, 0.0f), collide);
		case .Rope: id = world.CreateRopeJoint(bodyA.id, bodyB.id, anchorA, anchorB, length, collide);
		case .Spring: id = world.CreateSpringJoint(bodyA.id, bodyB.id, anchorA, anchorB, length, stiffness, damping, collide);
		}
		return world.GetJointToken(id);
	}

	public uint32 CreateFixedJoint(uint32 a, uint32 b, BodyTransform frameA, BodyTransform frameB, bool collide)
	{
		Body bodyA = Find(a);
		Body bodyB = Find(b);
		if (bodyA == null || bodyB == null)
			return 0;
		return world.GetJointToken(world.CreateFixedJoint(bodyA.id, bodyB.id, frameA, frameB, collide));
	}

	public uint32 CreateSliderJoint(uint32 a, uint32 b, Vector2D anchorA, Vector2D anchorB, Vector2D axisA, Vector2D axisB, bool collide)
	{
		Body bodyA = Find(a);
		Body bodyB = Find(b);
		if (bodyA == null || bodyB == null)
			return 0;
		return world.GetJointToken(world.CreateSliderJoint(bodyA.id, bodyB.id, anchorA, anchorB, axisA, axisB, collide));
	}

	public JointConfigError ConfigureJoint(uint32 joint, TallowControls c)
	{
		JointId id;
		if (!world.TryGetJointId(joint, out id))
			return .InvalidJoint;
		if ((uint32)c.limitEnabled > 1 || (uint32)c.motorEnabled > 1)
			return .InvalidSettings;
		JointControls controls = default;
		controls.limitEnabled = c.limitEnabled == 1;
		controls.motorEnabled = c.motorEnabled == 1;
		controls.minimum = c.minimum;
		controls.maximum = c.maximum;
		controls.targetPosition = c.targetPosition;
		controls.targetVelocity = c.targetVelocity;
		controls.stiffness = c.stiffness;
		controls.damping = c.damping;
		controls.maxForce = c.maxForce;
		return world.ConfigureJoint(id, controls);
	}

	public int JointStatus(uint32 joint)
	{
		JointId id;
		JointStatusBits bits;
		if (!world.TryGetJointId(joint, out id))
			return 0;
		return world.JointStatus(id, out bits);
	}

	public bool DestroyJoint(uint32 joint)
	{
		JointId id;
		return world.TryGetJointId(joint, out id) && world.TryDestroyJoint(id);
	}
}

public static class TallowConformanceTests
{
	private const float Dt = 1.0f / 60.0f;

	private static int checks;
	private static int failures;
	private static int32 workers;
	private static List<uint64> hashes;
	private static StringView testName;
	private static HashSet<String> reported;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		List<uint64> single = scope .();
		List<uint64> parallel = scope .();
		RunScenarios(0, single);
		RunScenarios(4, parallel);

		testName = "parity";
		bool same = single.Count == parallel.Count;
		for (int i = 0; same && i < single.Count; i++)
			same = single[i] == parallel[i];
		Check(same, scope $"workerCount 0 and 4 state hashes match ({single.Count} vs {parallel.Count} ticks)");

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures), {single.Count} ticks compared for ST/MT parity");
		return failures == 0 ? 0 : 1;
	}

	private static void RunScenarios(int32 workerCount, List<uint64> tickHashes)
	{
		workers = workerCount;
		hashes = tickHashes;
		HashSet<String> seen = scope .();
		reported = seen;
		defer { for (let name in seen) delete name; }

		Scenario("Physics2DTest.Run", => FallingBodyAndTrigger);
		Scenario("Physics2DTest.LiveSensor", => LiveSensor);
		Scenario("Physics2DTest.CombineRules", => CombineRules);
		Scenario("Physics2DTest.LiveSleepPolicy", => LiveSleepPolicy);
		Scenario("Physics2DTest.LiveMass", => LiveMass);
		Scenario("Physics2DTest.LiveRotationLock", => LiveRotationLock);
		Scenario("Physics2DTest.LiveContinuous", => LiveContinuous);
		Scenario("continuous.cpp sweeps", => ContinuousSweeps);
		Scenario("Physics2DTest.LiveDamping", => LiveDamping);
		Scenario("Physics2DTest.LiveGravityScale", => LiveGravityScale);
		Scenario("Physics2DTest.LiveMaterials", => LiveMaterials);
		Scenario("Physics2DTest.LiveFilters", => LiveFilters);
		Scenario("Physics2DTest.CompoundColliders", => CompoundColliders);
		Scenario("Physics2DTest.ProviderSurface", => ProviderSurface);
		Scenario("Physics2DTest.JointControls", => JointControlsTest);
		Scenario("Physics2DTest.FixedFrames", => FixedFrames);
		Scenario("Physics2DTest.SliderAxes", => SliderAxes);
		Scenario("Physics2DTest.MotionTransitions", => MotionTransitions);
		Scenario("Physics2DTest.ProviderEvents", => ProviderEvents);
		Scenario("PhysicsRayAll2DTest", => RayAll);
		Scenario("PhysicsPointForce2DTest", => PointForce);
		Scenario("PhysicsContactProbeTest (2D analog)", => ContactProbe);
		Scenario("PhysicsFollowerWakeTest (2D analog)", => FollowerWake);
		Scenario("PhysicsStepMotionTest (2D analog)", => StepMotion);
		Scenario("PhysicsPolygonColliders2DTest (provider part)", => PolygonColliders);
		Scenario("PhysicsJointCreation2DTest (provider part)", => JointCreation);
		Scenario("PhysicsDebug2DTest (provider part)", => DebugDrawLines);
		Scenario("PhysicsBodies2DTest (provider part)", => BodyIdentity);
		Scenario("Provider state save/restore", => ProviderState);
	}

	private static void Scenario(StringView name, function void() run)
	{
		testName = name;
		int before = failures;
		run();
		if (workers == 0)
			Console.WriteLine(scope $"{(failures == before ? "PASS" : "FAIL")} {name}");
	}

	// Prints each distinct failure once; loops would otherwise repeat it hundreds of times.
	private static void Check(bool condition, StringView message)
	{
		checks++;
		if (condition)
			return;
		failures++;
		String line = new $"FAIL: {testName}: {message} (workers {workers})";
		if (reported != null && reported.Add(line))
			Console.WriteLine(line);
		else
			delete line;
	}

	private static TallowWorld NewWorld() => new .(workers, hashes);

	private static TallowDesc Desc(BodyMotion motion = .Static, TallowShape shape = .Box)
	{
		TallowDesc d = .();
		d.motion = motion;
		d.shape = shape;
		return d;
	}

	private static uint32 Ball(TallowWorld w, float y)
	{
		TallowDesc d = Desc(.Dynamic, .Circle);
		d.radius = 0.25f;
		d.pose.position = .(0, y);
		return w.CreateBody(d);
	}

	private static BodyTransform Pose(float x, float y, float angle = 0.0f) => .(.(x, y), angle);

	private static TallowVelocity Velocity(float x, float y, float angular = 0.0f) => .() { linear = .(x, y), angular = angular };

	private static bool Near(float a, float b, float tolerance = 0.0001f) => Math.Abs(a - b) <= tolerance;
	private static bool Near(Vector2D a, Vector2D b, float tolerance = 0.0001f) => (a - b).Length <= tolerance;

	private static bool Same(TallowWorld w, uint32 a, TallowWorld reference, uint32 b)
	{
		BodyTransform p = default, q = default;
		TallowVelocity v = default, u = default;
		return w.GetPose(a, out p) && reference.GetPose(b, out q) && w.GetVelocity(a, out v) && reference.GetVelocity(b, out u)
			&& Near(p.position, q.position) && Near(p.rotation, q.rotation) && Near(v.linear, u.linear) && Near(v.angular, u.angular);
	}

	private static bool AtPose(TallowWorld w, uint32 body, float x, float y, float angle)
	{
		BodyTransform p = default;
		return w.GetPose(body, out p) && Near(p.position, .(x, y)) && Near(p.rotation, angle);
	}

	private static bool Steps(TallowWorld w, int count)
	{
		for (int i < count)
		{
			if (!w.Step(Dt))
				return false;
		}
		return true;
	}

	// A static sensor at the body's pose reports one sensor start; used by several live-edit tests.
	private static uint32 SensorAt(TallowWorld w, uint32 body)
	{
		TallowDesc d = Desc();
		d.sensor = true;
		w.GetPose(body, out d.pose);
		return w.CreateBody(d);
	}

	private static void FallingBodyAndTrigger()
	{
		TallowWorld a = NewWorld();
		TallowWorld b = NewWorld();
		defer { delete a; delete b; }

		TallowDesc d = Desc();
		d.pose.position = .(0, -0.5f);
		d.halfExtents = .(5, 0.5f);
		uint32 floor = a.CreateBody(d);
		d.pose.position = .(0, 1.5f);
		d.halfExtents = .(1, 0.1f);
		d.sensor = true;
		uint32 trigger = a.CreateBody(d);
		uint32 ball = Ball(a, 3);
		uint32 peer = Ball(b, 7);
		Check(floor != 0 && trigger != 0 && ball != 0 && peer != 0, "create bodies");
		BodyTransform pose = default;
		Check(b.SetGravity(.Zero), "independent gravity");
		Check(!b.GetPose(ball, out pose) && !b.DestroyBody(ball), "cross-world handles rejected");
		Check(a.PrepareQueries() && !a.RefreshContacts(), "early contact refresh refused");

		bool touched = false;
		int enters = 0;
		int exits = 0;
		for (int tick < 240)
		{
			a.Step(Dt);
			b.Step(Dt);
			bool overlap = a.PairTouching(ball, trigger, true);
			if (overlap && !touched)
				enters++;
			if (!overlap && touched)
				exits++;
			touched = overlap;
			if (tick == 29)
				Check(a.GetPose(ball, out pose) && pose.position.y < 2.0f && pose.position.y > 1.5f, "falling at tick 30");
		}
		Check(a.GetPose(ball, out pose) && Near(pose.position.y, 0.25f, 0.05f), "settled on floor");
		Check(a.PairTouching(ball, floor, false) && enters == 1 && exits == 1, "floor contact and one trigger enter/exit");
		Check(b.GetPose(peer, out pose) && Near(pose.position.y, 7), "other world remains stationary");
		float distance;
		Check(a.Raycast(.(0, 4), .(0, -1), 20, out distance) == ball && distance > 3.4f && distance < 3.6f, "ray ignores trigger");
		Check(a.RefreshContacts(), "post-solve contact refresh");

		uint32 late = Ball(a, 4);
		Check(a.PrepareQueries() && !a.RefreshContacts(), "late insertion guards full refresh");
		Steps(a, 30);
		Check(a.GetPose(late, out pose) && pose.position.y < 3, "late body falls after query refresh");
		Check(a.DestroyBody(late) && !a.GetPose(late, out pose) && !a.DestroyBody(late), "destroyed handle rejected");
	}

	private static void LiveSensor()
	{
		TallowWorld w = NewWorld();
		TallowWorld peer = NewWorld();
		defer { delete w; delete peer; }
		Check(w.SetGravity(.Zero), "gravity");
		TallowDesc d = Desc();
		uint32 a = w.CreateBody(d);
		d.motion = .Kinematic;
		uint32 b = w.CreateBody(d);
		uint32 foreign = peer.CreateBody(d);
		PairEvent[16] events = default;
		Check(w.SetCollisionFilter(b, 2, uint32.MaxValue) && w.Step(Dt) && w.PairEvents(events) == 1 && w.PairTouching(a, b, false),
			"initial solid pair");
		RayHit hit = default;
		RayHit[4] hits = default;
		for (int i < 4)
		{
			bool sensor = i % 2 == 0;
			int count = w.PairEvents(events);
			Check(w.SetSensor(a, sensor) && w.PairEvents(events) == count, "sensor edit preserves events");
			Check(w.RaycastHit(.(0, 4), .(0, -1), 8, 1, 0, false, out hit) == !sensor
				&& w.RaycastHit(.(0, 4), .(0, -1), 8, 1, 0, true, out hit) && hit.bodyToken == a
				&& w.QueryShape(d, .Zero, 0, 1, 0, false, hits) == (sensor ? 0 : 1), "sensor query filtering is immediate");
			Check(w.PrepareQueries() && w.RefreshContacts() && w.PairTouching(a, b, sensor) && !w.PairTouching(a, b, !sensor),
				"refresh reclassifies the pair");
			int total = w.PairEvents(events);
			Check(total >= 2 && !events[total - 2].started && events[total - 2].isSensor == !sensor
				&& events[total - 1].started && events[total - 1].isSensor == sensor
				&& !events[total - 2].removed && !events[total - 1].removed, "ordered exit/enter");
			Check(w.Step(Dt) && w.PairEvents(events) == 0 && w.PairTouching(a, b, sensor), "following tick only stays");
		}
		Check(!w.SetSensor(foreign, true) && !w.SetSensor(0, true) && peer.PairEvents(events) == 0, "invalid handles");
		Check(w.DestroyBody(a) && !w.SetSensor(a, true) && w.Step(Dt) && !w.PairTouching(a, b, false), "teardown");
	}

	private static void CombineRules()
	{
		TallowWorld w = NewWorld();
		TallowWorld peer = NewWorld();
		defer { delete w; delete peer; }
		TallowDesc d = Desc();
		d.halfExtents = .(100, 0.5f);
		TallowSettings settings = .() { friction = 0.2f, restitution = 0.2f, freezeRotation = true };
		uint32 floor = w.CreateConfiguredBody(d, .Zero, settings);
		d.halfExtents = .(0.5f, 0.5f);
		d.motion = .Dynamic;
		d.pose.position = .(0, 1);
		uint32 b = w.CreateConfiguredBody(d, .Zero, settings);
		uint32 foreign = peer.CreateConfiguredBody(d, .Zero, settings);
		TallowVelocity actual = default;
		PairEvent[8] events = default;
		for (int ar < 4)
		{
			for (int br < 4)
			{
				int rule = Math.Max(ar, br);
				float coefficient = rule == 0 ? 0.5f : rule == 1 ? 0.2f : rule == 2 ? 0.16f : 0.8f;
				Check(w.SetGravity(.(0, -10)) && w.SetFriction(b, 0.8f), "friction setup");
				Check(w.SetPose(b, Pose(0, 1)) && w.SetVelocity(b, Velocity(0, 0)), "reset");
				Check(Steps(w, 180), "settle");
				Check(w.SleepOperation(b, 2), "sleeping contact");
				Check(w.SetFrictionCombine(floor, (CombineRule)ar) && w.SetFrictionCombine(b, (CombineRule)br)
					&& w.SetRestitutionCombine(floor, .Maximum) && w.SetRestitutionCombine(b, .Maximum)
					&& w.SetFriction(b, 0.7f) && w.SetFriction(b, 0.8f), "independent friction rules");
				Check(w.SetVelocity(b, Velocity(4, 0)) && Steps(w, 12), "slide");
				Check(w.GetVelocity(b, out actual) && Math.Abs(actual.linear.x - (4 - coefficient * 2)) < 0.035f
					&& w.PairTouching(floor, b, false) && w.PairEvents(events) == 0, scope $"friction priority {ar}/{br}: vx {actual.linear.x}, expected {4 - coefficient * 2}");
				Check(w.SetGravity(.Zero) && w.SetRestitution(b, 0.8f)
					&& w.SetRestitutionCombine(floor, (CombineRule)ar) && w.SetRestitutionCombine(b, (CombineRule)br)
					&& w.SetFrictionCombine(floor, .Average) && w.SetFrictionCombine(b, .Average)
					&& w.SetRestitution(b, 0.7f) && w.SetRestitution(b, 0.8f), "independent restitution rules");
				Check(w.SetPose(b, Pose(0, 3)) && w.SetVelocity(b, Velocity(0, -5)), "reimpact");
				float peak = 0;
				for (int i < 60)
				{
					w.Step(Dt);
					w.GetVelocity(b, out actual);
					peak = Math.Max(peak, actual.linear.y);
				}
				Check(Math.Abs(peak - coefficient * 5) < 0.035f, scope $"restitution priority {ar}/{br}: peak {peak}, expected {coefficient * 5}");
				Check(!w.SetFrictionCombine(b, (CombineRule)4) && !w.SetRestitutionCombine(b, (CombineRule)255), "rule validation");
			}
		}
		Check(w.SleepOperation(b, 0), "explicit sleep");
		int count = w.PairEvents(events);
		bool kept = true;
		for (int i < 60)
			kept &= w.SetFrictionCombine(b, .Average) && w.SetRestitutionCombine(b, .Maximum) && w.SleepOperation(b, 2) && w.PairEvents(events) == count;
		Check(kept, "no-op rules keep sleep and events");
		Check(!w.SetFrictionCombine(foreign, .Average) && !w.SetRestitutionCombine(0, .Average) && peer.PairEvents(events) == 0, "isolation");
		Check(w.DestroyBody(b) && !w.SetRestitutionCombine(b, .Average), "teardown");
	}

	private static void LiveSleepPolicy()
	{
		TallowWorld w = NewWorld();
		TallowWorld reference = NewWorld();
		defer { delete w; delete reference; }
		Check(w.SetGravity(.Zero) && reference.SetGravity(.Zero), "gravity");
		TallowDesc d = Desc(.Dynamic);
		d.pose.position = .(0, 10);
		TallowSettings settings = .() { continuous = true };
		uint32 b = w.CreateConfiguredBody(d, .Zero, settings);
		settings.allowSleep = false;
		uint32 other = reference.CreateConfiguredBody(d, .Zero, settings);
		Check(w.SetAllowSleep(b, false), "disable");
		bool awake = true;
		for (int i < 120)
			awake &= w.SetAllowSleep(b, false) && w.Step(Dt) && reference.Step(Dt) && !w.SleepOperation(b, 2) && !reference.SleepOperation(other, 2);
		Check(awake, "creation equivalence");
		Check(!w.SleepOperation(b, 0) && !reference.SleepOperation(other, 0) && w.SetAllowSleep(b, true), "explicit refusal/enable");
		for (int i < 120)
		{
			w.SetAllowSleep(b, true);
			w.Step(Dt);
		}
		Check(w.SleepOperation(b, 2) && w.SetAllowSleep(b, true) && w.SleepOperation(b, 2) && !w.SetAllowSleep(0, false)
			&& !w.SetAllowSleep(other, false) && !reference.SetAllowSleep(b, false) && w.SleepOperation(b, 2), "no-op sleep/validation/isolation");
		Check(w.SetAllowSleep(b, false) && !w.SleepOperation(b, 2), "disable wakes");
		TallowVelocity initial = Velocity(3, 2, 4);
		TallowVelocity v = default;
		Check(w.SetVelocity(b, initial) && w.Push(b, 0, .(12, 6)) && w.Push(b, 2, .(5, 0)) && w.SetAllowSleep(b, true)
			&& w.GetVelocity(b, out v) && Near(v.linear, initial.linear) && v.angular == initial.angular
			&& w.Step(Dt) && w.GetVelocity(b, out v) && v.linear.x > 3 && v.angular > 4 && w.BodyStatus(b) == 6, "retains forces/motion/CCD");
		Check(w.SetMotion(b, .Kinematic) && w.SetKinematicTarget(b, Pose(5, 7, 0.8f)) && w.SetAllowSleep(b, false) && w.Step(Dt)
			&& AtPose(w, b, 5, 7, 0.8f) && w.SetMotion(b, .Static) && w.SetAllowSleep(b, true) && w.SetAllowSleep(b, false)
			&& w.SetMotion(b, .Dynamic), "target/type transitions");
		Check(Steps(w, 120), "transitioned solve");
		Check(!w.SleepOperation(b, 2) && !w.SleepOperation(b, 0), "stored through transitions");
		uint32 sensor = SensorAt(w, b);
		PairEvent[4] events = default;
		Check(w.Step(Dt) && w.PairEvents(events) == 1 && events[0].started && events[0].isSensor && w.SetAllowSleep(b, true)
			&& w.PrepareQueries() && w.RefreshContacts() && w.PairEvents(events) == 1 && w.PairTouching(b, sensor, true), "events/refresh");
		RayHit hit = default;
		Check(w.RaycastHit(.(2, 7), .(1, 0), 6, uint32.MaxValue, 0, false, out hit) && hit.bodyToken == b, "query identity");
		Check(w.DestroyBody(b) && !w.SetAllowSleep(b, true) && w.DestroyBody(sensor) && reference.DestroyBody(other), "teardown");
	}

	private static void LiveMass()
	{
		TallowWorld w = NewWorld();
		TallowWorld reference = NewWorld();
		defer { delete w; delete reference; }
		Check(w.SetGravity(.Zero) && reference.SetGravity(.Zero), "gravity");
		TallowDesc d = Desc(.Dynamic);
		d.pose.position = .(0, 10);
		TallowSettings settings = .() { continuous = true };
		uint32 b = w.CreateConfiguredBody(d, .Zero, settings);
		settings.mass = 4;
		uint32 other = reference.CreateConfiguredBody(d, .Zero, settings);
		Check(w.Step(Dt) && reference.Step(Dt), "initial solve");
		TallowVelocity initial = Velocity(3, 2, 4);
		TallowVelocity v = default;
		Check(w.SetVelocity(b, initial) && reference.SetVelocity(other, initial) && w.Push(b, 0, .(12, 6))
			&& reference.Push(other, 0, .(12, 6)) && w.Push(b, 2, .(5, 0)) && reference.Push(other, 2, .(5, 0))
			&& w.SetMass(b, 4) && w.GetVelocity(b, out v) && Near(v.linear, initial.linear) && v.angular == initial.angular
			&& w.BodyStatus(b) == 6, "retains motion/CCD");
		Check(w.Push(b, 1, .(8, 0)) && reference.Push(other, 1, .(8, 0)) && w.GetVelocity(b, out v) && Near(v.linear.x, 5)
			&& w.Push(b, 3, .(2, 0)) && reference.Push(other, 3, .(2, 0)), "immediate impulse/inertia");
		for (int i < 3)
			Check(w.Step(Dt) && reference.Step(Dt) && Same(w, b, reference, other), "creation equivalence/force retention");
		Check(w.SleepOperation(b, 0) && !w.SetMass(b, 0) && !w.SetMass(b, -1) && !w.SetMass(0, 1) && !w.SetMass(other, 1)
			&& !reference.SetMass(b, 1) && w.SleepOperation(b, 2), "validation/isolation");
		for (int i < 3)
			Check(w.SetMass(b, 4) && w.Step(Dt) && w.SleepOperation(b, 2), "no-op sleep");
		Check(w.SetMass(b, 2) && !w.SleepOperation(b, 2), "changes wake");
		Check(w.SetMotion(b, .Kinematic) && w.SetKinematicTarget(b, Pose(5, 7, 0.8f)) && w.SetMass(b, 4) && w.Step(Dt)
			&& AtPose(w, b, 5, 7, 0.8f) && w.SetMotion(b, .Dynamic) && w.Push(b, 1, .(8, 0)) && w.GetVelocity(b, out v)
			&& Near(v.linear.x, 2), "pending target/dynamic transition");
		Check(w.SetVelocity(b, default), "stop before sensor");
		uint32 sensor = SensorAt(w, b);
		PairEvent[4] events = default;
		Check(w.Step(Dt) && w.PairEvents(events) == 1 && events[0].started && events[0].isSensor && w.SetMass(b, 2) && w.SetMass(b, 4)
			&& w.PrepareQueries() && w.RefreshContacts() && w.PairEvents(events) == 1 && w.PairTouching(b, sensor, true), "events/refresh");
		RayHit hit = default;
		Check(w.RaycastHit(.(2, 7), .(1, 0), 6, uint32.MaxValue, 0, false, out hit) && hit.bodyToken == b, "query identity");
		Check(w.DestroyBody(b) && !w.SetMass(b, 1) && w.DestroyBody(sensor) && reference.DestroyBody(other), "teardown");
	}

	private static void LiveRotationLock()
	{
		TallowWorld w = NewWorld();
		TallowWorld reference = NewWorld();
		defer { delete w; delete reference; }
		Check(w.SetGravity(.Zero) && reference.SetGravity(.Zero), "gravity");
		TallowDesc d = Desc(.Dynamic);
		d.pose = Pose(0, 10, 0.3f);
		TallowSettings settings = .() { continuous = true };
		uint32 b = w.CreateConfiguredBody(d, .Zero, settings);
		settings.freezeRotation = true;
		uint32 other = reference.CreateConfiguredBody(d, .Zero, settings);
		TallowVelocity initial = Velocity(3, 2, 4);
		TallowVelocity v = default;
		BodyTransform pose = default, before = default;
		Check(w.SetVelocity(b, initial) && reference.SetVelocity(other, initial) && w.Push(b, 0, .(12, 6))
			&& reference.Push(other, 0, .(12, 6)) && w.Push(b, 2, .(5, 0)) && reference.Push(other, 2, .(5, 0))
			&& w.SetFreezeRotation(b, true) && w.GetVelocity(b, out v) && v.angular == 0 && Near(v.linear, initial.linear)
			&& w.BodyStatus(b) == 6, "retains motion/CCD");
		for (int i < 3)
			Check(w.Step(Dt) && reference.Step(Dt) && Same(w, b, reference, other) && w.GetPose(b, out pose) && Near(pose.rotation, 0.3f)
				&& w.GetVelocity(b, out v) && Near(v.angular, 0), "creation equivalence/force retention");
		Check(w.SetFreezeRotation(b, false) && w.Push(b, 3, .(2, 0)) && w.Step(Dt) && w.GetPose(b, out pose) && pose.rotation > 0.3f,
			"unlock restores inertia");
		Check(w.SetFreezeRotation(b, true) && w.Step(Dt) && w.GetPose(b, out before) && w.Step(Dt) && w.GetPose(b, out pose)
			&& Near(pose.rotation, before.rotation), "relock stops spin");
		Check(w.SleepOperation(b, 0), "sleep");
		for (int i < 3)
			Check(w.SetFreezeRotation(b, true) && w.Step(Dt) && w.SleepOperation(b, 2), "no-op sleep");
		Check(w.SetFreezeRotation(b, false) && !w.SleepOperation(b, 2) && w.SleepOperation(b, 0) && w.SetFreezeRotation(b, true)
			&& !w.SleepOperation(b, 2), "changes wake");
		Check(!w.SetFreezeRotation(other, true) && !reference.SetFreezeRotation(b, false) && !w.SetFreezeRotation(0, true), "isolation");
		Check(w.SetMotion(b, .Kinematic) && w.SetKinematicTarget(b, Pose(5, 7, 0.8f)) && w.SetFreezeRotation(b, false)
			&& w.SetFreezeRotation(b, true) && w.Step(Dt) && AtPose(w, b, 5, 7, 0.8f) && w.SetMotion(b, .Dynamic)
			&& w.Push(b, 3, .(2, 0)) && w.GetVelocity(b, out v) && Near(v.angular, 0), "pending target/dynamic transition");
		Check(w.SetPose(b, Pose(5, 7, 1.2f)) && w.Step(Dt) && w.GetPose(b, out pose) && Near(pose.rotation, 1.2f), "teleport");
		uint32 sensor = SensorAt(w, b);
		PairEvent[4] events = default;
		Check(w.Step(Dt) && w.PairEvents(events) == 1 && events[0].started && events[0].isSensor && w.SetFreezeRotation(b, false)
			&& w.SetFreezeRotation(b, true) && w.PrepareQueries() && w.RefreshContacts() && w.PairEvents(events) == 1
			&& w.PairTouching(b, sensor, true), "events/refresh");
		Check(w.DestroyBody(b) && !w.SetFreezeRotation(b, true) && w.DestroyBody(sensor) && reference.DestroyBody(other), "teardown");
	}

	private static void LiveContinuous()
	{
		TallowWorld w = NewWorld();
		TallowWorld reference = NewWorld();
		defer { delete w; delete reference; }
		Check(w.SetGravity(.Zero) && reference.SetGravity(.Zero), "gravity");
		TallowDesc d = Desc(.Kinematic);
		d.sensor = true;
		d.halfExtents = .(0.1f, 10);
		uint32 sensor = w.CreateBody(d);
		uint32 refSensor = reference.CreateBody(d);
		d.motion = .Dynamic;
		d.sensor = false;
		d.shape = .Circle;
		d.radius = 0.2f;
		d.pose.position = .(-3, 0);
		TallowSettings settings = .();
		uint32 b = w.CreateConfiguredBody(d, .Zero, settings);
		settings.continuous = true;
		uint32 other = reference.CreateConfiguredBody(d, .Zero, settings);
		TallowVelocity initial = Velocity(400, 0);
		TallowVelocity v = default;
		BodyTransform pose = default;
		Check(w.SetVelocity(b, initial) && reference.SetVelocity(other, initial) && w.SetContinuous(b, true) && (w.BodyStatus(b) & 2) != 0
			&& w.GetPose(b, out pose) && Near(pose.position, d.pose.position) && w.GetVelocity(b, out v) && Near(v.linear, initial.linear),
			"live CCD retains pose/motion");
		Check(w.Step(Dt) && reference.Step(Dt) && Same(w, b, reference, other) && w.GetPose(b, out pose) && pose.position.x > 3,
			"creation-equivalent sensor sweep");
		PairEvent[4] events = default;
		Check(w.PairEvents(events) == 2 && events[0].started && !events[1].started && events[0].isSensor && events[0].bodyA == sensor
			&& events[0].bodyB == b && !w.PairTouching(sensor, b, true), "swept transitions");
		Check(w.SetContinuous(b, false) && (w.BodyStatus(b) & 2) == 0 && w.PairEvents(events) == 2 && w.PrepareQueries()
			&& w.RefreshContacts() && w.PairEvents(events) == 2, "edits/refresh retain events");
		for (int i < 4)
		{
			Check(w.SetPose(b, d.pose) && w.SetVelocity(b, initial) && w.SetContinuous(b, (i % 2) != 0) && w.Step(Dt)
				&& w.PairEvents(events) == ((i % 2) != 0 ? 2 : 0) && w.GetPose(b, out pose) && pose.position.x > 3, scope $"repeated toggle {i}");
		}
		Check(w.SetContinuous(b, false), "disable before sleep");
		Check(!w.SetContinuous(other, true) && !reference.SetContinuous(b, false) && !w.SetContinuous(0, true), "isolation");
		Check(w.SleepOperation(b, 0), "sleep");
		for (int i < 3)
			Check(w.SetContinuous(b, false) && w.Step(Dt) && w.SleepOperation(b, 2), "unchanged CCD preserves sleep");
		Check(w.SetContinuous(b, true) && !w.SleepOperation(b, 2) && w.SleepOperation(b, 0) && w.SetContinuous(b, false)
			&& !w.SleepOperation(b, 2), "changed CCD wakes");
		Check(w.SetMotion(b, .Kinematic) && w.SetKinematicTarget(b, Pose(5, 7, 0.4f)) && w.SetContinuous(b, true) && w.Step(Dt)
			&& AtPose(w, b, 5, 7, 0.4f) && w.SetMotion(b, .Dynamic) && (w.BodyStatus(b) & 2) != 0, "pending target/transition");
		Check(w.GetPose(b, out pose) && reference.SetPose(other, pose) && reference.SetVelocity(other, default)
			&& w.SetVelocity(b, default) && w.Push(b, 0, .(12, 6)) && reference.Push(other, 0, .(12, 6)) && w.Push(b, 2, .(5, 0))
			&& reference.Push(other, 2, .(5, 0)) && w.SetContinuous(b, false) && w.SetContinuous(b, true) && w.Step(Dt)
			&& reference.Step(Dt) && w.GetVelocity(b, out v), "CCD edit with queued force");
		TallowVelocity expected = default;
		Check(reference.GetVelocity(other, out expected) && Near(v.linear, expected.linear) && Near(v.angular, expected.angular),
			"retains force/torque");
		Check(w.DestroyBody(b) && !w.SetContinuous(b, true) && w.DestroyBody(sensor) && reference.DestroyBody(other)
			&& reference.DestroyBody(refSensor), "teardown");
	}

	// The sweep matrix of Tallow's tests/physics2d/continuous.cpp.
	private static void ContinuousSweeps()
	{
		for (BodyMotion motion in BodyMotion[3](.Static, .Kinematic, .Dynamic))
		{
			for (int mode < 4)
			{
				bool sensor = (mode & 1) != 0;
				bool enabled = (mode & 2) != 0;
				bool swept = motion == .Static || enabled;
				TallowWorld w = NewWorld();
				defer delete w;
				w.SetGravity(.Zero);
				TallowDesc d = Desc(motion);
				d.sensor = sensor;
				d.halfExtents = .(0.1f, 10);
				uint32 wall = w.CreateBody(d);
				d = Desc(.Dynamic, .Circle);
				d.radius = 0.2f;
				d.pose.position = .(-3, 0);
				uint32 b = w.CreateConfiguredBody(d, .Zero, .() { continuous = !enabled });
				String name = scope $"{motion} sensor={sensor} enabled={enabled}";
				PairEvent[8] events = default;
				BodyTransform pose = default;
				Check(w.SetVelocity(b, Velocity(400, 0)) && w.SetContinuous(b, enabled) && w.Step(Dt) && w.GetPose(b, out pose)
					&& (pose.position.x > 3) == (sensor || !swept), scope $"travel {name}");
				int count = w.PairEvents(events);
				if (sensor)
					Check(count == (swept ? 2 : 0) && (!swept || (events[0].started && !events[1].started && events[0].bodyA == wall
						&& events[0].bodyB == b && !w.PairTouching(wall, b, true))), scope $"transient events {name} ({count})");
				else if (!swept)
					Check(count == 0, scope $"no events {name}");
				Check(w.SetContinuous(b, !enabled) && w.PairEvents(events) == count && w.PrepareQueries() && w.RefreshContacts()
					&& w.PairEvents(events) >= count, scope $"toggle/refresh keep events {name}");

				// Motion transition of the partner, then the state round trip carries the rules.
				Check(w.SetMotion(wall, .Kinematic) && w.SetPose(wall, Pose(0, 0)) && w.SetPose(b, d.pose) && w.SetContinuous(b, false)
					&& w.SetVelocity(b, Velocity(400, 0)), scope $"transition {name}");
				List<uint8> state = scope .();
				state.Count = w.world.StateSize;
				Check(w.world.SaveState(state) == state.Count, scope $"save {name}");
				Check(w.Step(Dt) && w.GetPose(b, out pose) && pose.position.x > 3, scope $"flag off passes kinematic {name}");
				uint64 expected = w.world.ComputeStateHash();
				w.world.fixedOnlyAutomaticCcd = false;
				Check(w.world.RestoreState(state) && w.world.fixedOnlyAutomaticCcd && w.Step(Dt)
					&& w.world.ComputeStateHash() == expected, scope $"state round trip {name}");
			}
		}

		// Two bullets never sweep each other.
		TallowWorld w = NewWorld();
		defer delete w;
		w.SetGravity(.Zero);
		TallowDesc d = Desc(.Dynamic);
		d.halfExtents = .(0.1f, 10);
		TallowSettings settings = .() { continuous = true };
		w.CreateConfiguredBody(d, .Zero, settings);
		d = Desc(.Dynamic, .Circle);
		d.radius = 0.2f;
		d.pose.position = .(-3, 0);
		uint32 b = w.CreateConfiguredBody(d, .Zero, settings);
		BodyTransform pose = default;
		Check(w.SetVelocity(b, Velocity(400, 0)) && w.Step(Dt) && w.GetPose(b, out pose) && pose.position.x > 3, "bullet vs bullet");
	}

	private static void LiveDamping()
	{
		TallowWorld w = NewWorld();
		TallowWorld reference = NewWorld();
		defer { delete w; delete reference; }
		Check(w.SetGravity(.Zero) && reference.SetGravity(.Zero), "gravity");
		TallowDesc d = Desc(.Dynamic);
		d.pose.position = .(0, 10);
		TallowSettings settings = .() { linearDamping = 3, angularDamping = 5 };
		uint32 b = w.CreateBody(d);
		uint32 other = reference.CreateConfiguredBody(d, .Zero, settings);
		TallowVelocity initial = Velocity(6, -3, 4);
		TallowVelocity v = default;
		BodyTransform pose = default, after = default;
		Check(w.SetVelocity(b, initial) && reference.SetVelocity(other, initial) && w.GetPose(b, out pose) && w.SetLinearDamping(b, 3)
			&& w.SetAngularDamping(b, 5) && w.GetPose(b, out after) && Near(after.position, pose.position) && w.GetVelocity(b, out v)
			&& Near(v.linear, initial.linear) && v.angular == initial.angular, "edit retains motion");
		for (int i < 6)
			Check(w.PrepareQueries() && w.Step(Dt) && reference.Step(Dt) && Same(w, b, reference, other), "matches creation integration");
		Check(w.GetVelocity(b, out v) && v.linear.x < 6 && v.angular < 4 && !w.SetLinearDamping(other, 1)
			&& !reference.SetAngularDamping(b, 1), "decay/isolation");
		Check(w.SetLinearDamping(b, 0) && w.SetVelocity(b, initial) && w.Step(Dt) && w.GetVelocity(b, out v) && Near(v.linear.x, 6)
			&& v.angular < 4, "linear edit retains angular damping");
		Check(w.SetLinearDamping(b, 3) && w.SetAngularDamping(b, 0) && w.SetVelocity(b, initial) && w.Step(Dt) && w.GetVelocity(b, out v)
			&& v.linear.x < 6 && Near(v.angular, 4), "angular edit retains linear damping");
		Check(w.SleepOperation(b, 0) && !w.SetLinearDamping(b, -1) && !w.SetAngularDamping(b, float.NaN)
			&& !w.SetLinearDamping(b, float.PositiveInfinity) && !w.SetAngularDamping(b, float.NegativeInfinity)
			&& !w.SetLinearDamping(0, 1) && !w.SetAngularDamping(0, 1) && w.SleepOperation(b, 2), "validation preserves sleep");
		for (int i < 3)
			Check(w.SetLinearDamping(b, 3) && w.SetAngularDamping(b, 0) && w.Step(Dt) && w.SleepOperation(b, 2), "unchanged preserves sleep");
		Check(w.SetLinearDamping(b, 2) && !w.SleepOperation(b, 2) && w.SleepOperation(b, 0) && w.SetAngularDamping(b, 5)
			&& !w.SleepOperation(b, 2), "changed damping wakes");
		Check(w.SetMotion(b, .Kinematic) && w.SetKinematicTarget(b, Pose(5, 7, 0.4f)) && w.SetLinearDamping(b, 3)
			&& w.SetAngularDamping(b, 5) && w.Step(Dt) && AtPose(w, b, 5, 7, 0.4f), "pending target");
		Check(w.SetMotion(b, .Dynamic) && w.SetVelocity(b, initial) && reference.SetPose(other, Pose(5, 7, 0.4f))
			&& reference.SetVelocity(other, initial) && w.Step(Dt) && reference.Step(Dt) && w.GetVelocity(b, out v), "transition solve");
		TallowVelocity expected = default;
		Check(reference.GetVelocity(other, out expected) && Near(v.linear, expected.linear) && Near(v.angular, expected.angular),
			"survives motion transition");
		Check(w.DestroyBody(b) && !w.SetLinearDamping(b, 1) && !w.SetAngularDamping(b, 1) && reference.DestroyBody(other), "teardown");
	}

	private static void LiveGravityScale()
	{
		TallowWorld w = NewWorld();
		TallowWorld peer = NewWorld();
		defer { delete w; delete peer; }
		Check(w.SetGravity(.(0, -12)) && peer.SetGravity(.(0, -12)), "gravity");
		uint32 b = Ball(w, 10);
		uint32 other = Ball(peer, 10);
		float[4] scales = .(0, 2, -1, 0.5f);
		BodyTransform p = default, after = default;
		TallowVelocity v = default;
		for (let scale in scales)
		{
			Check(w.SetVelocity(b, Velocity(3, 2, 1)) && w.GetPose(b, out p) && w.SetGravityScale(b, scale) && w.GetPose(b, out after)
				&& Near(after.position, p.position) && w.GetVelocity(b, out v) && Near(v.linear, .(3, 2)), "retains pose/velocity");
			Check(w.PrepareQueries() && w.Step(Dt) && w.GetVelocity(b, out v) && Near(v.linear.x, 3)
				&& Near(v.linear.y, 2 - 12 * scale / 60) && Near(v.angular, 1), scope $"signed acceleration {scale}");
		}
		Check(peer.Step(Dt) && peer.GetVelocity(other, out v) && Near(v.linear.y, -0.2f) && !w.SetGravityScale(other, 2)
			&& !peer.SetGravityScale(b, 2), "isolation");
		Check(w.SleepOperation(b, 0) && !w.SetGravityScale(b, float.NaN) && !w.SetGravityScale(b, float.PositiveInfinity)
			&& !w.SetGravityScale(b, float.NegativeInfinity) && !w.SetGravityScale(0, 1) && w.SleepOperation(b, 2), "invalid edits retain sleep");
		for (int i < 3)
			Check(w.SetGravityScale(b, 0.5f) && w.Step(Dt) && w.SleepOperation(b, 2), "unchanged preserves sleep");
		Check(w.SetGravityScale(b, -1) && !w.SleepOperation(b, 2) && w.Step(Dt) && w.GetVelocity(b, out v) && Near(v.linear.y, 0.2f),
			"changed scale wakes");
		Check(w.SetMotion(b, .Kinematic) && w.SetKinematicTarget(b, Pose(5, 7, 0.4f)) && w.SetGravityScale(b, -3) && w.Step(Dt), "pending target");
		Check(AtPose(w, b, 5, 7, 0.4f) && w.SetMotion(b, .Dynamic) && w.Step(Dt) && w.GetVelocity(b, out v) && Near(v.linear.y, 0.6f),
			"survives motion transition");
		Check(w.DestroyBody(b) && !w.SetGravityScale(b, 1) && peer.DestroyBody(other), "teardown");
	}

	private static void LiveMaterials()
	{
		TallowWorld w = NewWorld();
		TallowWorld peer = NewWorld();
		defer { delete w; delete peer; }
		TallowDesc d = Desc();
		d.halfExtents = .(100, 0.5f);
		TallowSettings settings = .() { friction = 0, freezeRotation = true };
		uint32 floor = w.CreateConfiguredBody(d, .Zero, settings);
		d.halfExtents = .(0.5f, 0.5f);
		d.motion = .Dynamic;
		d.pose.position = .(0, 1);
		uint32 b = w.CreateConfiguredBody(d, .Zero, settings);
		uint32 foreign = peer.CreateConfiguredBody(d, .Zero, settings);
		Check(floor != 0 && b != 0 && foreign != 0, "bodies");
		Steps(w, 180);
		Check(w.PairTouching(floor, b, false), "existing contact");
		TallowVelocity slide = Velocity(4, 0);
		TallowVelocity actual = default;
		Check(w.SetVelocity(b, slide) && Steps(w, 20), "slide");
		Check(w.GetVelocity(b, out actual) && actual.linear.x > 3.99f, "zero friction slides");
		BodyTransform pose = default, afterPose = default;
		Check(w.GetPose(b, out pose), "pose");
		PairEvent[8] events = default;
		int count = w.PairEvents(events);
		Check(w.SetFriction(floor, 2) && w.SetFriction(b, 2) && w.GetPose(b, out afterPose) && Near(afterPose.position, pose.position)
			&& w.GetVelocity(b, out actual) && actual.linear.x > 3.99f && w.PairEvents(events) == count, "live friction retains state");
		Check(w.RefreshContacts() && w.PrepareQueries() && Steps(w, 20), "refresh");
		Check(w.GetVelocity(b, out actual) && Math.Abs(actual.linear.x) < 0.1f, "live friction stops slide");
		Check(w.SetFriction(floor, 0) && w.SetFriction(b, 0) && w.SetVelocity(b, slide) && Steps(w, 20), "remove friction");
		Check(w.GetVelocity(b, out actual) && actual.linear.x > 3.99f, "zero friction restored");
		for (int trial < 2)
		{
			Check(w.SetRestitution(floor, trial) && w.SetRestitution(b, trial), "restitution edit");
			Check(!w.SetRestitution(b, -1) && !w.SetRestitution(b, 1.01f) && !w.SetFriction(b, -1), "invalid coefficients");
			Check(w.SetPose(b, Pose(pose.position.x, 3)) && w.SetVelocity(b, Velocity(0, -5)), "reimpact");
			float peak = 0;
			for (int i < 60)
			{
				w.Step(Dt);
				w.GetVelocity(b, out actual);
				peak = Math.Max(peak, actual.linear.y);
			}
			Check(trial == 0 ? peak < 0.1f : peak > 5, scope $"live restitution {trial}: peak {peak}");
		}
		Check(!w.SetFriction(foreign, 1) && !w.SetRestitution(foreign, 1) && !w.SetFriction(0, 1) && !w.SetRestitution(0, 1)
			&& peer.PairEvents(events) == 0, "isolation");
		Check(w.DestroyBody(b) && !w.SetFriction(b, 1) && !w.SetRestitution(b, 1), "teardown");
		Check(w.SetGravity(.Zero), "sleep gravity");
		uint32 sleeper = Ball(w, 10);
		Check(w.Step(Dt) && w.SleepOperation(sleeper, 0), "sleeper");
		bool kept = true;
		for (int i < 180)
			kept &= w.SetFriction(sleeper, 0.5f) && w.SetRestitution(sleeper, 0) && w.Step(Dt) && w.SleepOperation(sleeper, 2);
		Check(kept, "unchanged material preserves sleep");
	}

	private static void LiveFilters()
	{
		TallowWorld w = NewWorld();
		TallowWorld peer = NewWorld();
		defer { delete w; delete peer; }
		Check(w.SetGravity(.Zero) && peer.SetGravity(.Zero), "gravity");
		uint32 high = 0x80000000;
		PairEvent[8] events = default;
		for (int pass < 2)
		{
			bool sensor = pass == 1;
			TallowDesc d = Desc();
			d.sensor = sensor;
			uint32 a = w.CreateBody(d);
			d.sensor = false;
			d.motion = .Kinematic;
			uint32 b = w.CreateBody(d);
			uint32 foreign = peer.CreateBody(d);
			Check(a != 0 && b != 0 && foreign != 0 && w.SetCollisionFilter(a, high, 2) && w.SetCollisionFilter(b, 2, high) && w.Step(Dt), "insertion");
			Check(w.PairTouching(a, b, sensor) && w.PairEvents(events) == 1 && events[0].started, "high-bit contact");
			Check(w.SetCollisionFilter(a, high, 0) && w.PairEvents(events) == 1 && w.RefreshContacts() && !w.PairTouching(a, b, sensor)
				&& w.PairEvents(events) == 2 && !events[1].started && !events[1].removed && events[1].isSensor == sensor, "exit preserves enter");
			Check(w.RefreshContacts() && w.PairEvents(events) == 2, "idempotent refresh");
			RayHit hit = default;
			Check(w.RaycastHit(.(0, 4), .(0, -1), 8, high, 0, true, out hit) && hit.bodyToken == a, "zero physical mask stays queryable");
			Check(w.SetCollisionFilter(a, 4, 0) && !w.RaycastHit(.(0, 4), .(0, -1), 8, high, 0, true, out hit)
				&& w.RaycastHit(.(0, 4), .(0, -1), 8, 4, 0, true, out hit) && hit.bodyToken == a, "membership edit reaches queries");
			Check(w.SetCollisionFilter(a, high, 2) && w.RefreshContacts() && w.PairTouching(a, b, sensor) && w.PairEvents(events) == 3
				&& events[2].started, "recontact");
			Check(!w.SetCollisionFilter(foreign, 1, 1) && !w.SetCollisionFilter(0, 1, 1) && w.PairEvents(events) == 3
				&& peer.PairEvents(events) == 0, "isolation");
			Check(w.SetCollisionFilter(b, 0, uint32.MaxValue) && w.PrepareQueries() && w.Step(Dt) && !w.PairTouching(a, b, sensor)
				&& w.PairEvents(events) == 1 && !events[0].started, "query refresh retains pending filter edit");
			Check(w.DestroyBody(b) && !w.SetCollisionFilter(b, 1, 1) && w.DestroyBody(a) && peer.DestroyBody(foreign), "teardown");
		}
		uint32 sleeper = Ball(w, 10);
		Check(w.Step(Dt) && w.SleepOperation(sleeper, 0) && w.SetCollisionFilter(sleeper, 1, uint32.MaxValue) && w.Step(Dt)
			&& w.SleepOperation(sleeper, 2), "unchanged filter preserves sleep");
	}

	private static void CompoundColliders()
	{
		TallowWorld w = NewWorld();
		TallowWorld peer = NewWorld();
		defer { delete w; delete peer; }
		Check(w.SetGravity(.Zero), "gravity");
		TallowDesc d = Desc();
		TallowSettings config = .() { mass = 2 };
		uint32 compound = w.CreateConfiguredBody(d, .Zero, config);
		TallowColliderSettings extra = .() { mass = 2 };
		d.shape = .Circle;
		int32 added = w.AddCollider(compound, d, .(2, 0), extra, 0);
		uint32 foreign = peer.CreateConfiguredBody(d, .Zero, config);
		Check(compound != 0 && added == 1 && w.ColliderCount(compound) == 2 && peer.ColliderCount(foreign) == 1
			&& w.ColliderCount(foreign) == -1, "additional collider");
		TallowColliderSettings invalid = extra;
		invalid.mass = 0;
		Check(w.AddCollider(compound, d, .(4, 0), invalid, 0) == -1 && w.AddCollider(compound, d, .(4, 0), extra, float.NaN) == -1
			&& w.AddCollider(0, d, .Zero, extra, 0) == -1 && w.AddCollider(foreign, d, .(2, 0), extra, 0) == -1
			&& w.ColliderCount(0) == -1 && w.ColliderCount(compound) == 2, "invalid collider input");
		RayHit hit = default;
		RayHit[4] hits = default;
		Check(w.RaycastHit(.(0, 10), .(0, -1), 20, uint32.MaxValue, 0, false, out hit) && hit.bodyToken == compound && hit.colliderIndex == 0
			&& w.RaycastHit(.(2, 10), .(0, -1), 20, uint32.MaxValue, 0, false, out hit) && hit.bodyToken == compound && hit.colliderIndex == 1,
			"ray identifies the collider");
		d.pose.position = .(1, 0);
		d.radius = 3;
		Check(w.QueryShape(d, .Zero, 0, uint32.MaxValue, 0, true, hits) == 2 && hits[0].colliderIndex + hits[1].colliderIndex == 1
			&& hits[0].bodyToken == compound && hits[1].bodyToken == compound, "overlap reports each collider");
		Check(w.SetColliderMass(compound, 1, 3) && !w.SetColliderMass(compound, 2, 3) && !w.SetColliderMass(compound, 1, 0)
			&& w.SetColliderFriction(compound, 1, 0.7f) && !w.SetColliderFriction(compound, 1, -1)
			&& w.SetColliderRestitution(compound, 1, 0.2f) && w.SetColliderFrictionCombine(compound, 1, .Maximum)
			&& w.SetColliderRestitutionCombine(compound, 1, .Minimum) && !w.SetColliderFrictionCombine(compound, 1, (CombineRule)4),
			"per-collider material and mass");
		Check(w.SetColliderFilter(compound, 1, 2, uint32.MaxValue) && w.SetColliderSensor(compound, 1, true)
			&& !w.RaycastHit(.(2, 10), .(0, -1), 20, 1, 0, false, out hit) && w.RaycastHit(.(2, 10), .(0, -1), 20, 2, 0, true, out hit)
			&& hit.bodyToken == compound && hit.colliderIndex == 1, "per-collider filter and sensor reach queries");
		Check(w.SetColliderFilter(compound, 1, 1, uint32.MaxValue) && w.SetColliderSensor(compound, 1, false), "restore collider state");

		d = Desc(.Dynamic);
		d.pose.position = .(10, 0);
		uint32 mover = w.CreateConfiguredBody(d, .Zero, config);
		Check(w.AddCollider(mover, d, .Zero, extra, 0) == 1 && w.SetVelocity(mover, default) && w.Push(mover, 1, .(8, 0)), "mass setup");
		TallowVelocity velocity = default;
		Check(w.GetVelocity(mover, out velocity) && Near(velocity.linear.x, 2, 0.001f), "collider masses sum");
		Check(w.SetColliderMass(mover, 1, 6) && w.SetVelocity(mover, default) && w.Push(mover, 1, .(8, 0))
			&& w.GetVelocity(mover, out velocity) && Near(velocity.linear.x, 1, 0.001f), "live collider mass");

		Check(w.SetGravity(.(0, -9.81f)), "contact gravity");
		d = Desc(.Dynamic, .Circle);
		d.radius = 0.4f;
		d.pose.position = .(2, 2);
		uint32 ball = w.CreateConfiguredBody(d, .Zero, config);
		Steps(w, 240);
		Check(w.SleepOperation(ball, 1) && w.Step(Dt), "wake for contact query");
		Contact2D[8] contacts = default;
		int count = w.Contacts(contacts);
		bool found = false;
		for (int i < Math.Min(count, 8))
		{
			Contact2D c = contacts[i];
			found |= !c.isSensor && ((c.bodyA == compound && c.bodyB == ball && c.colliderA == 1)
				|| (c.bodyB == compound && c.bodyA == ball && c.colliderB == 1));
		}
		Check(found, "contacts identify the compound collider");
		Check(w.PairTouching(compound, ball, false), "pair touching spans colliders");
		Check(w.DestroyBody(compound) && w.BodyStatus(compound) < 0 && w.ColliderCount(compound) == -1 && w.Step(Dt), "teardown");
	}

	private static void ProviderSurface()
	{
		TallowWorld w = NewWorld();
		defer delete w;
		Check(w.SetGravity(.Zero), "gravity");
		TallowDesc d = Desc(.Dynamic, .Circle);
		TallowSettings config = .() { mass = 2, continuous = true };
		uint32 ball = w.CreateConfiguredBody(d, .Zero, config);
		Check(ball != 0 && (w.BodyStatus(ball) & 6) == 6, "mass/CCD descriptor and dynamic status bits");
		TallowVelocity v = default;
		Check(w.Push(ball, 1, .(4, 0)) && w.GetVelocity(ball, out v) && Near(v.linear.x, 2, 0.001f), "impulse and velocity");
		Check(w.SetVelocity(ball, Velocity(3, 0, 1)), "velocity setter");
		Check(w.Step(Dt) && w.GetVelocity(ball, out v) && Near(v.angular, 1, 0.001f), "angular scalar");
		Check(w.SleepOperation(ball, 0) && w.SleepOperation(ball, 2) && (w.BodyStatus(ball) & 1) != 0 && w.SleepOperation(ball, 1)
			&& (w.BodyStatus(ball) & 1) == 0, "sleep operations and status bit");
		Check(w.SetMotion(ball, .Kinematic) && (w.BodyStatus(ball) & 28) == 8 && !w.Push(ball, 1, .(1, 0)), "kinematic force rejection");
		Check(w.SetKinematicTarget(ball, Pose(4, 3, 0.7f)) && w.Step(Dt) && AtPose(w, ball, 4, 3, 0.7f), "kinematic target");
		RayHit hit = default;
		Check(w.RaycastHit(.(4, 6), .(0, -1), 10, uint32.MaxValue, 0, false, out hit) && hit.bodyToken == ball && hit.normal.y > 0.9f, "ray detail");
		RayHit[4] hits = default;
		d.pose = Pose(4, 3, 0.7f);
		d.radius = 1;
		Check(w.QueryShape(d, .Zero, 0, uint32.MaxValue, 0, true, hits) == 1 && hits[0].bodyToken == ball, "overlap buffer");
		Check(w.SetMotion(ball, .Dynamic), "restore dynamic");
		d.motion = .Static;
		d.sensor = true;
		uint32 trigger = w.CreateConfiguredBody(d, .Zero, config);
		Check(trigger != 0 && trigger != ball && w.BodyStatus(trigger) == 16 && w.Step(Dt), "trigger creation, static status");
		Contact2D[4] contacts = default;
		Check(w.Contacts(contacts) >= 1 && contacts[0].isSensor && (contacts[0].bodyA == ball || contacts[0].bodyB == ball), "contact buffer");
		DebugLine2D[128] lines = default;
		Check(w.DebugLines(1, lines) > 0, "debug line buffer");
		uint32 joint = w.CreateJoint(ball, trigger, .Hinge, .Zero, .Zero, 1, 10, 1, false);
		Check(joint != 0 && w.JointStatus(joint) == 1 && w.DestroyJoint(joint) && w.JointStatus(joint) == 0 && !w.DestroyJoint(joint),
			"joint token and stale rejection");
		Check(w.DestroyBody(trigger) && w.DestroyBody(ball) && w.BodyStatus(ball) == -1, "body teardown");
		uint32 next = Ball(w, 0);
		Check(next != ball && next != trigger && next != 0, "tokens are never reused");
	}

	private static float Axis(TallowWorld w, uint32 body, int kind)
	{
		BodyTransform p = default;
		w.GetPose(body, out p);
		return kind == 1 ? p.rotation : p.position.x;
	}

	private static void JointControlsTest()
	{
		TallowWorld w = NewWorld();
		defer delete w;
		Check(w.SetGravity(.Zero), "gravity");
		for (int kind = 1; kind <= 2; kind++)
		{
			TallowDesc d = Desc();
			uint32 anchor = w.CreateBody(d);
			d.motion = .Dynamic;
			uint32 moving = w.CreateBody(d);
			uint32 joint = w.CreateJoint(anchor, moving, (TallowJointKind)kind, .Zero, .Zero, 0, 0, 0, false);
			TallowControls c = .() { limitEnabled = 1, motorEnabled = 1, minimum = -0.3f, maximum = 0.4f, targetVelocity = 2, damping = 20, maxForce = 100 };
			Check(joint != 0 && w.ConfigureJoint(joint, c) == .None, "configure");
			Steps(w, 120);
			Check(Near(Axis(w, moving, kind), 0.4f, 0.02f), scope $"kind {kind} upper limit: {Axis(w, moving, kind)}");
			Check(!w.PairTouching(anchor, moving, false), "contact exclusion");
			c.targetVelocity = -2;
			Check(w.ConfigureJoint(joint, c) == .None && Steps(w, 120), "reverse motor");
			Check(Near(Axis(w, moving, kind), -0.3f, 0.02f), scope $"kind {kind} lower limit: {Axis(w, moving, kind)}");
			c.targetPosition = 0.1f;
			c.targetVelocity = 0;
			c.stiffness = 50;
			c.damping = 10;
			Check(w.SleepOperation(moving, 0) && w.ConfigureJoint(joint, c) == .None, "edit sleeping motor");
			Check(w.Step(Dt) && !w.SleepOperation(moving, 2), "joint edit wakes");
			Steps(w, 239);
			Check(Near(Axis(w, moving, kind), 0.1f, 0.02f), scope $"kind {kind} position motor: {Axis(w, moving, kind)}");
			c.motorEnabled = 2;
			Check(w.ConfigureJoint(joint, c) == .InvalidSettings, "invalid settings");
			Check(w.DestroyBody(moving) && w.ConfigureJoint(joint, c) == .InvalidJoint, "stale joint after body teardown");
			Check(w.DestroyBody(anchor), "anchor teardown");
		}
	}

	private static void FixedFrames()
	{
		TallowWorld w = NewWorld();
		defer delete w;
		Check(w.SetGravity(.(0, -9.81f)), "gravity");
		TallowDesc d = Desc();
		d.pose.position = .(2, 3);
		uint32 anchor = w.CreateBody(d);
		d.motion = .Dynamic;
		d.pose = Pose(3, 3, Math.PI_f / 2);
		uint32 moving = w.CreateBody(d);
		BodyTransform fa = Pose(1, 0, Math.PI_f / 2);
		BodyTransform fb = Pose(0, 0);
		uint32 joint = w.CreateFixedJoint(anchor, moving, fa, fb, false);
		Check(joint != 0, "independent fixed frames");
		Check(AtPose(w, moving, 3, 3, Math.PI_f / 2), "creation preserves pose");
		Check(w.Push(moving, 1, .(1, 2)) && w.Push(moving, 3, .(1, 0)) && Steps(w, 120), "constrained step");
		BodyTransform p = default, carrier = default;
		Check(w.GetPose(moving, out p) && Near(p.position.x, 3, 0.003f) && Near(p.position.y, 3, 0.003f)
			&& Near(p.rotation, Math.PI_f / 2, 0.003f), "holds relative pose");
		Check(w.SetMotion(anchor, .Kinematic), "carrier transition");
		float worstPosition = 0, worstAngle = 0;
		for (int i = 1; i <= 120; i++)
		{
			w.SetKinematicTarget(anchor, Pose(2 + i * 0.002f, 3, i * 0.001f));
			w.Step(Dt);
			FixedError(w, anchor, moving, out p, out carrier, ref worstPosition, ref worstAngle);
		}
		Console.WriteLine(scope $"fixed follow worst: {worstPosition} m, {worstAngle} rad");
		Check(worstPosition < 0.003f && worstAngle < 0.003f, "follows rotating kinematic anchor on every tick");
		// A stopped carrier must settle, not buzz around the pose.
		Check(Steps(w, 60), "carrier stop");
		float restPosition = 0, restAngle = 0;
		for (int i < 60)
		{
			w.Step(Dt);
			FixedError(w, anchor, moving, out p, out carrier, ref restPosition, ref restAngle);
		}
		Console.WriteLine(scope $"fixed rest worst: {restPosition} m, {restAngle} rad");
		Check(restPosition < 0.0005f && restAngle < 0.0005f, "no corrective jitter at rest");
		Check(w.CreateFixedJoint(anchor, moving, Pose(0, 0, float.NaN), fb, false) == 0, "invalid frame rejection");
		Check(w.DebugLines(8, .()) > 0 && !w.PairTouching(anchor, moving, false), "debug and contact exclusion");
		Check(w.ConfigureJoint(joint, .()) == .UnsupportedKind, "motor rejection");
		Check(w.DestroyBody(moving) && !w.DestroyJoint(joint) && w.DestroyBody(anchor), "endpoint teardown");
	}

	private static void FixedError(TallowWorld w, uint32 anchor, uint32 moving, out BodyTransform p, out BodyTransform carrier,
		ref float worstPosition, ref float worstAngle)
	{
		p = default;
		carrier = default;
		Check(w.GetPose(anchor, out carrier) && w.GetPose(moving, out p), "fixed poses");
		float x = p.position.x - carrier.position.x - Math.Cos(carrier.rotation);
		float y = p.position.y - carrier.position.y - Math.Sin(carrier.rotation);
		worstPosition = Math.Max(worstPosition, Math.Max(Math.Abs(x), Math.Abs(y)));
		worstAngle = Math.Max(worstAngle, Math.Abs(p.rotation - carrier.rotation - Math.PI_f / 2));
	}

	private static void SliderAxes()
	{
		TallowWorld w = NewWorld();
		defer delete w;
		Check(w.SetGravity(.Zero), "gravity");
		TallowDesc d = Desc();
		uint32 anchor = w.CreateBody(d);
		d.motion = .Dynamic;
		d.pose.rotation = Math.PI_f / 2;
		uint32 moving = w.CreateBody(d);
		// A's local Y and rotated B's local X both point toward world +Y.
		uint32 joint = w.CreateSliderJoint(anchor, moving, .Zero, .Zero, .(0, 3), .(7, 0), false);
		TallowControls c = .() { limitEnabled = 1, motorEnabled = 1, minimum = -0.3f, maximum = 0.4f, targetVelocity = 2, damping = 20, maxForce = 100 };
		Check(joint != 0 && w.ConfigureJoint(joint, c) == .None && Steps(w, 120), "configure and drive");
		BodyTransform p = default;
		Check(w.GetPose(moving, out p) && Near(p.position.y, 0.4f, 0.02f) && Math.Abs(p.position.x) < 0.002f
			&& Near(p.rotation, Math.PI_f / 2, 0.002f), "independent local frames");
		c.targetVelocity = -2;
		Check(w.ConfigureJoint(joint, c) == .None && Steps(w, 120), "reverse motor");
		Check(w.GetPose(moving, out p) && Near(p.position.y, -0.3f, 0.02f), "signed lower limit");
		Check(w.CreateSliderJoint(anchor, moving, .Zero, .Zero, .Zero, .(1, 0), false) == 0, "zero axis refusal");
		Check(!w.PairTouching(anchor, moving, false), "contact exclusion");
		Check(w.DestroyBody(moving) && !w.DestroyJoint(joint) && w.DestroyBody(anchor), "teardown");
	}

	private static void MotionTransitions()
	{
		TallowWorld w = NewWorld();
		defer delete w;
		Check(w.SetGravity(.Zero), "gravity");
		BodyMotion[3] motions = .(.Static, .Kinematic, .Dynamic);
		for (int initial < 3)
		{
			TallowDesc d = Desc(motions[initial], .Circle);
			d.pose.position = .(initial * 10, 0);
			TallowSettings settings = .() { mass = 2 };
			uint32 body = w.CreateConfiguredBody(d, .Zero, settings);
			TallowVelocity v = default;
			BodyTransform p = default;
			Check(body != 0 && w.SetMotion(body, .Dynamic) && w.SetVelocity(body, Velocity(3, 4, 2)) && w.Push(body, 0, .(120, 60))
				&& w.Push(body, 2, .(12, 0)), "departing owner setup");
			Check(w.SetMotion(body, .Kinematic) && w.GetVelocity(body, out v) && v.linear.Length < 0.001f && Math.Abs(v.angular) < 0.001f,
				"velocity cleared");
			Check(w.Step(Dt) && w.GetPose(body, out p) && Near(p.position, d.pose.position, 0.001f), "holds pose");
			BodyTransform target = Pose(initial * 10 + 1, 2, 0.2f);
			Check(w.SetKinematicTarget(body, target) && w.Step(Dt) && w.GetVelocity(body, out v) && v.linear.x > 50, "follower derives velocity");
			Check(w.SetMotion(body, .Dynamic) && w.Step(Dt) && w.GetVelocity(body, out v) && v.linear.Length < 0.001f
				&& Math.Abs(v.angular) < 0.001f && w.GetPose(body, out p) && Near(p.position, target.position, 0.001f), "velocity/force/torque cleared");
			Check(w.Push(body, 1, .(4, 0)) && w.GetVelocity(body, out v) && Near(v.linear.x, 2, 0.001f), "retains mass");
			Check(w.SetMotion(body, .Kinematic) && w.SetKinematicTarget(body, d.pose) && w.SetMotion(body, .Static)
				&& w.SetMotion(body, .Kinematic) && w.Step(Dt) && w.GetPose(body, out p) && Near(p.position, target.position, 0.001f),
				"abandoned target cleared");
			Check(w.DestroyBody(body) && !w.SetMotion(body, .Dynamic), "stale handle");
		}
	}

	private static void ProviderEvents()
	{
		TallowWorld w = NewWorld();
		defer delete w;
		Check(w.SetGravity(.Zero), "gravity");
		PairEvent[4] events = default;
		Check(w.PairEvents(events) == 0, "initially empty");
		TallowSettings settings = .() { continuous = true };
		TallowDesc d = Desc();
		d.halfExtents = .(0.1f, 10);
		d.sensor = true;
		uint32 sensor = w.CreateConfiguredBody(d, .Zero, settings);
		d = Desc(.Dynamic, .Circle);
		d.radius = 0.2f;
		d.pose.position = .(-3, 0);
		uint32 ball = w.CreateConfiguredBody(d, .Zero, settings);
		Check(sensor != 0 && ball != 0 && w.SetVelocity(ball, Velocity(400, 0)) && w.Step(Dt), "swept setup");
		Check(w.PairEvents(events) == 2 && events[0].started && !events[1].started && events[0].isSensor && events[1].isSensor
			&& !events[0].removed && events[0].bodyA == sensor && events[0].bodyB == ball, "swept start/stop");
		Contact2D[4] contacts = default;
		Check(w.Contacts(contacts) == 0 && !w.PairTouching(sensor, ball, true), "no endpoint overlap");
		Check(w.PrepareQueries() && w.RefreshContacts() && w.RefreshContacts() && w.PairEvents(events) == 2, "refresh keeps sweep");
		Check(!w.Step(0) && w.PairEvents(events) == 2, "invalid step preserves events");
		Check(w.Step(Dt) && w.PairEvents(events) == 0, "next tick replaces events");
	}

	private static void RayAll()
	{
		TallowWorld w = NewWorld();
		TallowWorld peer = NewWorld();
		defer { delete w; delete peer; }
		w.SetGravity(.Zero);
		TallowSettings settings = .() { gravityScale = 0, mask = 0 };
		TallowDesc d = Desc(.Dynamic, .Capsule);
		d.pose.position = .(7, 0);
		settings.membership = 0x80000000;
		uint32 far = w.CreateConfiguredBody(d, .Zero, settings);
		d = Desc(.Kinematic, .Circle);
		d.sensor = true;
		d.pose.position = .(4, 0);
		settings.membership = 2;
		uint32 trigger = w.CreateConfiguredBody(d, .Zero, settings);
		d = Desc();
		d.pose.position = .(2, 0);
		settings.membership = 1;
		uint32 first = w.CreateConfiguredBody(d, .Zero, settings);
		uint32 second = w.CreateConfiguredBody(d, .Zero, settings);
		uint32 foreign = peer.CreateBody(d);
		RayHit[5] hits = default;
		Check(w.RaycastAll(.Zero, .(1, 0), 20, uint32.MaxValue, 0, true, hits) == 4 && hits[0].bodyToken == first && hits[1].bodyToken == second
			&& hits[2].bodyToken == trigger && hits[3].bodyToken == far, "sorted by distance then token");
		Check(Near(hits[0].distance, 1.5f, 0.001f) && Near(hits[1].distance, 1.5f, 0.001f) && Near(hits[2].distance, 3.5f, 0.001f)
			&& Near(hits[3].distance, 6.5f, 0.001f), "distances");
		Check(w.RaycastAll(.Zero, .(1, 0), 20, uint32.MaxValue, 0, false, hits) == 3, "sensors excluded");
		Check(w.RaycastAll(.Zero, .(1, 0), 20, 0x80000000, 0, true, hits) == 1 && hits[0].bodyToken == far, "high mask bit");
		Check(w.RaycastAll(.Zero, .(1, 0), 20, uint32.MaxValue, first, true, hits) == 3 && hits[0].bodyToken == second, "exclude");
		Check(w.RaycastAll(.Zero, .(1, 0), 20, 0, 0, true, hits) == 0, "empty mask");
		RayHit[1] one = default;
		Check(w.RaycastAll(.Zero, .(1, 0), 20, uint32.MaxValue, 0, true, one) == 4 && one[0].bodyToken == first, "short buffer returns total");
		Check(w.RaycastAll(.Zero, .(1, 0), 20, uint32.MaxValue, 0, true, .()) == 4, "count only");
		one[0].bodyToken = 99;
		Check(w.RaycastAll(.Zero, .Zero, 20, uint32.MaxValue, 0, true, one) == -1 && w.RaycastAll(.Zero, .(2, 0), 20, uint32.MaxValue, 0, true, one) == -1
			&& w.RaycastAll(.Zero, .(1, 0), 0, uint32.MaxValue, 0, true, one) == -1 && w.RaycastAll(.Zero, .(1, 0), 20, uint32.MaxValue, foreign, true, one) == -1
			&& one[0].bodyToken == 99, "invalid input leaves output untouched");
		Check(w.DestroyBody(second) && w.RaycastAll(.Zero, .(1, 0), 20, uint32.MaxValue, second, true, one) == -1
			&& w.RaycastAll(.Zero, .(1, 0), 20, uint32.MaxValue, 0, true, hits) == 3, "destroyed body");
	}

	private static void PointForce()
	{
		TallowWorld w = NewWorld();
		TallowWorld reference = NewWorld();
		defer { delete w; delete reference; }
		w.SetGravity(.Zero);
		reference.SetGravity(.Zero);
		// Offset collider at a rotated pose: the centre of mass is at (3, 6).
		TallowDesc d = Desc(.Dynamic, .Circle);
		d.pose = Pose(3, 4, Math.PI_f / 2);
		TallowSettings settings = .() { mass = 2 };
		uint32 b = w.CreateConfiguredBody(d, .(2, 0), settings);
		uint32 other = reference.CreateConfiguredBody(d, .(2, 0), settings);
		TallowVelocity v = default;
		Check(w.PushAtPoint(b, 1, .(2, 0), .(3, 6)) && w.GetVelocity(b, out v) && Near(v.linear.x, 1, 0.001f) && Near(v.angular, 0, 0.001f),
			"impulse at the centre of mass");
		Check(w.SetVelocity(b, default) && w.PushAtPoint(b, 1, .(2, 0), .(3, 7)) && w.GetVelocity(b, out v) && Near(v.angular, -8, 0.01f),
			"offset impulse spins");
		Check(w.SetMass(b, 4) && w.SetVelocity(b, default) && w.PushAtPoint(b, 1, .(2, 0), .(3, 7)) && w.GetVelocity(b, out v)
			&& Near(v.linear.x, 0.5f, 0.001f) && Near(v.angular, -4, 0.01f), "live mass changes the response");
		Check(w.SetMass(b, 2) && w.SetPose(b, d.pose) && w.SetVelocity(b, default) && w.PushAtPoint(b, 0, .(2, 0), .(3, 7))
			&& reference.Push(other, 0, .(2, 0)) && reference.Push(other, 2, .(-2, 0)) && w.Step(Dt) && reference.Step(Dt)
			&& Same(w, b, reference, other) && w.GetVelocity(b, out v) && Near(v.linear.x, Dt, 0.0002f) && Near(v.angular, -8 * Dt, 0.0002f),
			"point force equals force plus torque");
		Check(!w.PushAtPoint(b, 2, .(1, 0), .Zero) && !w.PushAtPoint(b, 1, .(float.NaN, 0), .Zero) && !w.PushAtPoint(0, 1, .(1, 0), .Zero),
			"invalid input");

		Check(w.SetMotion(b, .Static) && !w.PushAtPoint(b, 1, .(1, 0), .Zero), "static refuses point actions");
	}

	private static void ContactProbe()
	{
		TallowWorld w = NewWorld();
		TallowWorld peer = NewWorld();
		defer { delete w; delete peer; }
		w.SetGravity(.Zero);
		TallowDesc d = Desc(.Kinematic);
		uint32 a = w.CreateBody(d);
		d.motion = .Dynamic;
		d.pose.position = .(0.9f, 0);
		uint32 b = w.CreateBody(d);
		d.motion = .Static;
		d.sensor = true;
		d.pose.position = .(-0.5f, 0);
		w.CreateBody(d);
		uint32 foreign = peer.CreateBody(d);
		uint32[4] peers = default;
		PairEvent[8] events = default;
		BodyTransform pose = default, after = default;
		Check(w.SleepOperation(b, 0) && w.GetPose(b, out pose), "sleeping peer");
		for (int i < 3)
			Check(w.ProbeBodyContacts(a, peers) == 1 && peers[0] == b && w.SleepOperation(b, 2) && w.GetPose(b, out after)
				&& Near(after.position, pose.position, 0), "probe repeats without integrating or waking; sensors excluded");
		Check(w.SetPose(a, Pose(10, 0)) && w.ProbeBodyContacts(a, peers) == 0, "moving away removes the peer");
		Check(w.SetPose(a, Pose(0, 0)) && w.ProbeBodyContacts(a, peers) == 1, "moving back adds it");
		Check(w.SetCollisionFilter(b, 2, 0) && w.ProbeBodyContacts(a, peers) == 0 && w.SetCollisionFilter(b, 1, uint32.MaxValue), "filtered peer");
		Check(w.Step(Dt), "solve");
		int count = w.PairEvents(events);
		Check(count > 0 && w.ProbeBodyContacts(a, peers) >= 0 && w.PairEvents(events) == count, "probe keeps events");
		Check(w.ProbeBodyContacts(foreign, peers) == -1 && w.DestroyBody(a) && w.ProbeBodyContacts(a, peers) == -1, "stale and foreign");
	}

	private static void FollowerWake()
	{
		TallowWorld w = NewWorld();
		defer delete w;
		TallowDesc d = Desc(.Kinematic);
		d.halfExtents = .(1, 0.25f);
		uint32 support = w.CreateBody(d);
		d = Desc(.Dynamic);
		d.pose.position = .(0, 0.76f);
		uint32 sleeper = w.CreateBody(d);
		Steps(w, 180);
		uint32[4] peers = default;
		BodyTransform before = default, after = default;
		Check(w.SleepOperation(sleeper, 2) && w.ProbeBodyContacts(support, peers) == 1 && peers[0] == sleeper, "sleeper rests on follower");
		w.GetPose(sleeper, out before);
		// Wake the peer the follower had, then move the follower away.
		Check(w.SetPose(support, Pose(10, 0)) && w.ProbeBodyContacts(support, peers) == 0 && w.WakeBody(sleeper), "move support, wake peer");
		Steps(w, 30);
		Check(w.GetPose(sleeper, out after) && after.position.y < before.position.y - 0.5f, "woken peer falls");
	}

	private static void StepMotion()
	{
		TallowWorld w = NewWorld();
		defer delete w;
		w.SetGravity(.Zero);
		TallowDesc d = Desc(.Dynamic);
		TallowSettings settings = .() { mass = 2 };
		uint32 b = w.CreateConfiguredBody(d, .Zero, settings);
		TallowVelocity v = default;
		BodyTransform p = default;
		for (int i < 3)
		{
			Check(w.SetMotion(b, .Static) && w.SetMotion(b, .Static) && w.BodyStatus(b) == 16 && w.GetPose(b, out p) && w.Step(Dt)
				&& AtPose(w, b, p.position.x, p.position.y, p.rotation), "static holds pose");
			Check(w.SetMotion(b, .Kinematic) && w.SetMotion(b, .Kinematic) && w.SetKinematicTarget(b, Pose(i + 1, 2, 0.1f)) && w.Step(Dt)
				&& AtPose(w, b, i + 1, 2, 0.1f), "kinematic reaches target");
			Check(w.SetMotion(b, .Dynamic) && w.SetVelocity(b, default) && w.Push(b, 1, .(4, 0)) && w.GetVelocity(b, out v)
				&& Near(v.linear.x, 2, 0.001f), "mass retained");
		}
		Check(w.SetVelocity(b, default) && w.SleepOperation(b, 0) && w.SetMotion(b, .Dynamic) && w.SleepOperation(b, 2), "same type preserves sleep");
		Check(!w.SetMotion(0, .Static), "unknown id");
	}

	private static void PolygonColliders()
	{
		TallowWorld w = NewWorld();
		defer delete w;
		TallowDesc chain = Desc(.Static, .EdgeChain);
		chain.pointCount = 3;
		chain.points[0] = .(-4, 1);
		chain.points[1] = .(0, 0);
		chain.points[2] = .(4, 1);
		uint32 ground = w.CreateBody(chain);

		TallowDesc polygon = Desc(.Dynamic, .Polygon);
		polygon.pose.position = .(0, 3);
		polygon.pointCount = 4;
		polygon.points[0] = .(-0.5f, -0.4f);
		polygon.points[1] = .(0.5f, -0.4f);
		polygon.points[2] = .(0, 0.5f);
		polygon.points[3] = .(0, 0);
		uint32 body = w.CreateBody(polygon);

		TallowDesc part = Desc(.Static, .Polygon);
		part.pointCount = 3;
		part.points[0] = .(-0.1f, 0);
		part.points[1] = .(0.1f, 0);
		part.points[2] = .(0, 0.4f);
		TallowColliderSettings settings = .() { mass = 0.25f };
		Check(ground != 0 && body != 0 && w.AddCollider(body, part, .(0, 0.2f), settings, 0) == 1 && w.ColliderCount(body) == 2,
			"edge chain, polygon hull and added polygon");
		Steps(w, 240);
		BodyTransform p = default;
		Check(w.GetPose(body, out p) && Math.Abs(p.position.x) < 0.25f && p.position.y > 0.1f && p.position.y < 1.0f,
			scope $"rests in the chain valley ({p.position.x}, {p.position.y})");

		TallowDesc invalid = polygon;
		invalid.pointCount = 2;
		Check(w.CreateBody(invalid) == 0, "two-point polygon refused");
		invalid.pointCount = 3;
		invalid.points[0] = .(0, 0);
		invalid.points[1] = .(1, 0);
		invalid.points[2] = .(2, 0);
		Check(w.CreateBody(invalid) == 0, "collinear polygon refused");
		chain.pointCount = 1;
		Check(w.CreateBody(chain) == 0, "one-point chain refused");

		TallowDesc dynamicChain = Desc(.Dynamic, .EdgeChain);
		dynamicChain.pointCount = 2;
		dynamicChain.points[0] = .(-0.5f, 0);
		dynamicChain.points[1] = .(0.5f, 0);
		dynamicChain.pose.position = .(10, 0);
		TallowSettings heavy = .() { mass = 2, gravityScale = 0 };
		uint32 moving = w.CreateConfiguredBody(dynamicChain, .Zero, heavy);
		TallowVelocity v = default;
		Check(w.Push(moving, 1, .(4, 0)) && w.GetVelocity(moving, out v) && Near(v.linear.x, 2, 0.001f), "dynamic chain has its mass");
	}

	private static void JointCreation()
	{
		TallowWorld w = NewWorld();
		defer delete w;
		w.SetGravity(.Zero);
		TallowDesc d = Desc();
		uint32 a = w.CreateBody(d);
		d.motion = .Dynamic;
		uint32 b = w.CreateBody(d);
		BodyTransform solved = default;
		for (int kind < 5)
		{
			Check(w.SetPose(b, Pose(0, 0)) && w.SetVelocity(b, default), "reset");
			uint32 joint = w.CreateJoint(a, b, (TallowJointKind)kind, .Zero, .Zero, 1, 10, 1, false);
			Check(joint != 0 && w.JointStatus(joint) == 1, scope $"kind {kind} creates");
			if (kind == 1 || kind == 2)
			{
				TallowControls c = .() { limitEnabled = 1, motorEnabled = 1, minimum = -0.25f, maximum = 0.5f, targetVelocity = 2, damping = 20, maxForce = 100 };
				if (kind == 1)
				{
					c.minimum = -15 * Math.PI_f / 180;
					c.maximum = 30 * Math.PI_f / 180;
					c.targetVelocity = Math.PI_f;
				}
				Check(w.ConfigureJoint(joint, c) == .None, "configure");
			}
			else
				Check(w.ConfigureJoint(joint, .()) == .UnsupportedKind, scope $"kind {kind} has no controls");
			Steps(w, 240);
			Check(w.GetPose(b, out solved), "readback");
			if (kind == 1)
				Check(Near(solved.rotation, 30 * Math.PI_f / 180, 0.02f), scope $"hinge motor and limit: {solved.rotation}");
			if (kind == 2)
				Check(Near(solved.position.x, 0.5f, 0.02f) && Math.Abs(solved.position.y) < 0.01f, scope $"slider motor and limit: {solved.position.x}");
			Check(w.DestroyJoint(joint) && !w.DestroyJoint(joint), "exact teardown");
		}

		Check(w.SetMotion(a, .Kinematic) && w.SetMotion(b, .Kinematic) && w.CreateJoint(a, b, .Hinge, .Zero, .Zero, 0, 0, 0, false) == 0,
			"no dynamic endpoint refused");
		Check(w.SetMotion(a, .Static) && w.SetMotion(b, .Dynamic), "restore");
		Check(w.CreateJoint(a, a, .Hinge, .Zero, .Zero, 0, 0, 0, false) == 0 && w.CreateJoint(a, 0, .Hinge, .Zero, .Zero, 0, 0, 0, false) == 0
			&& w.CreateSliderJoint(a, b, .Zero, .Zero, .Zero, .(1, 0), false) == 0, "self, stale and zero-axis refused");
		uint32 hinge = w.CreateJoint(a, b, .Hinge, .Zero, .Zero, 0, 0, 0, false);
		TallowControls bad = .() { limitEnabled = 1, minimum = float.NaN };
		Check(w.ConfigureJoint(hinge, bad) == .InvalidSettings, "NaN settings");
		Check(w.SetPose(b, Pose(0, 0)) && w.SetVelocity(b, default) && w.Push(b, 1, .(10, 0)) && Steps(w, 30) && w.GetPose(b, out solved)
			&& Math.Abs(solved.position.x) < 0.01f, "hinge constrains translation");
		Check(w.DestroyBody(b) && !w.DestroyJoint(hinge) && w.CreateJoint(a, b, .Hinge, .Zero, .Zero, 0, 0, 0, false) == 0,
			"destroyed endpoint retires joint");
	}

	private static void DebugDrawLines()
	{
		TallowWorld w = NewWorld();
		defer delete w;
		TallowDesc d = Desc();
		d.halfExtents = .(5, 0.5f);
		w.CreateBody(d);
		d = Desc(.Dynamic);
		d.pose.position = .(0, 0.98f);
		uint32 faller = w.CreateBody(d);
		d = Desc();
		d.halfExtents = .(0.1f, 0.1f);
		d.pose.position = .(3, 4);
		uint32 anchor = w.CreateBody(d);
		d = Desc(.Dynamic, .Circle);
		d.radius = 0.25f;
		d.pose.position = .(4, 4);
		uint32 bob = w.CreateBody(d);
		Check(w.CreateJoint(anchor, bob, .Rope, .Zero, .Zero, 1, 0, 0, false) != 0, "rope");
		Steps(w, 10);

		// Tallow's category bits: colliders 1, body axes 2, joints 8, contacts 16.
		uint32[4] categories = .(1, 2, 8, 16);
		int total = 0;
		for (let category in categories)
		{
			int lines = w.DebugLines(category, .());
			Check(lines > 0, scope $"category {category} has lines");
			total += lines;
		}
		Check(w.DebugLines(1 | 2 | 8 | 16, .()) == total && w.DebugLines(0, .()) == 0, "category subsets add up");

		DebugLine2D[512] lines = default;
		BodyTransform pose = default;
		Check(w.GetPose(faller, out pose), "pose");
		pose.position.x += 20;
		Check(w.SetPose(faller, pose) && w.PrepareQueries(), "move body");
		bool far = false;
		for (int i < Math.Min(w.DebugLines(1, lines), lines.Count))
			far |= lines[i].a.x > 15;
		Check(far, "collider lines follow the live pose");
	}

	private static void BodyIdentity()
	{
		TallowWorld w = NewWorld();
		TallowWorld peer = NewWorld();
		defer { delete w; delete peer; }
		w.SetGravity(.Zero);
		TallowDesc d = Desc();
		d.sensor = true;
		uint32 sensor = w.CreateBody(d);
		uint32 foreign = peer.CreateBody(d);
		RayHit hit = default;
		BodyTransform pose = default;
		Check(sensor != foreign && !w.GetPose(foreign, out pose) && !w.DestroyBody(foreign) && !peer.GetPose(sensor, out pose), "cross-world rejection");
		Check(!w.RaycastHit(.(0, 4), .(0, -1), 8, uint32.MaxValue, 0, false, out hit)
			&& w.RaycastHit(.(0, 4), .(0, -1), 8, uint32.MaxValue, 0, true, out hit) && hit.bodyToken == sensor, "sensor ray identity");
		Check(w.DestroyBody(sensor) && w.BodyStatus(sensor) == -1 && !w.GetPose(sensor, out pose), "destroyed handle invalid");
	}

	private static void ProviderState()
	{
		TallowWorld w = NewWorld();
		defer delete w;
		TallowDesc d = Desc();
		d.pose.position = .(0, -0.5f);
		d.halfExtents = .(5, 0.5f);
		uint32 floor = w.CreateBody(d);
		d.pose.position = .(0, 1.5f);
		d.halfExtents = .(1, 0.1f);
		d.sensor = true;
		uint32 trigger = w.CreateBody(d);
		uint32 ball = Ball(w, 3);
		d = Desc(.Dynamic);
		d.pose.position = .(2, 3);
		uint32 bob = w.CreateBody(d);
		uint32 joint = w.CreateJoint(floor, bob, .Rope, .(2, 0), .Zero, 3, 0, 0, false);
		Check(floor != 0 && trigger != 0 && ball != 0 && joint != 0 && Steps(w, 30), "scene");

		List<uint8> state = scope .();
		state.Count = w.world.StateSize;
		uint8[16] small = default;
		Check(w.world.SaveState(small) == -1 && w.world.SaveState(state) == state.Count, "save, short buffer refused");

		List<uint64> first = scope .();
		for (int i < 60)
		{
			w.Step(Dt);
			first.Add(w.world.ComputeStateHash());
		}
		BodyTransform expected = default, pose = default;
		w.GetPose(ball, out expected);
		Check(w.DestroyBody(ball) && w.DestroyJoint(joint), "diverge");

		Check(w.world.RestoreState(state), "restore");
		Check(w.GetPose(ball, out pose) && w.JointStatus(joint) == 1, "tokens survive restore");
		bool same = true;
		for (int i < 60)
		{
			w.Step(Dt);
			same &= w.world.ComputeStateHash() == first[i];
		}
		Check(same && w.GetPose(ball, out pose) && Near(pose.position, expected.position, 0), "replay is bit-identical");

		uint64 before = w.world.ComputeStateHash();
		state[state.Count - 1] ^= 0xFF;
		Check(!w.world.RestoreState(state) && w.world.ComputeStateHash() == before, "corrupt state rejected without change");
	}
}
