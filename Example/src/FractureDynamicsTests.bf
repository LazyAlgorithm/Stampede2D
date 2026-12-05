using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Example;

public static class FractureDynamicsTests
{
	private const float Tolerance = 0.00001f;
	private static readonly Vector2D CutStart = .(0.5f, -2.0f);
	private static readonly Vector2D CutEnd = .(0.5f, 2.0f);
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;
		TestMovingRectangle();
		TestCompoundAndJoints();
		TestRejections();
		TestCaps();
		TestRollback();
		Console.WriteLine(scope $"fracture-dynamics: {checks - failures}/{checks} checks passed");
		return failures == 0 ? 0 : 1;
	}

	private static void Check(bool condition, String label)
	{
		checks++;
		if (!condition)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {label}");
		}
	}

	private static void Configure(PhysicsWorld world)
	{
		world.gravity = .Zero;
		world.useWorldBounds = false;
	}

	private static ShapeId AddRectangle(Rigidbody body, float left, float right, float bottom, float top, float density)
	{
		Vector2D[4] ring = .(.(left, bottom), .(right, bottom), .(right, top), .(left, top));
		return body.AddPolygonShape(ring, 0.31f, 0.76f, CollisionFilter(4, 0), density);
	}

	private static Rigidbody Rectangle(PhysicsWorld world)
	{
		Rigidbody parent = world.AddBody(.(2, 3), mass: 8.0f);
		AddRectangle(parent, -2.0f, 2.0f, -1.0f, 1.0f, 2.0f);
		return parent;
	}

	private static void CheckMotion(FractureEvent cut)
	{
		FractureFragment source = cut.source;
		FractureFragment a = cut.negative;
		FractureFragment b = cut.positive;
		Vector2D rA = (a.centerOfMass - source.centerOfMass).Rotate(cut.rotation);
		Vector2D rB = (b.centerOfMass - source.centerOfMass).Rotate(cut.rotation);
		Vector2D pA = a.velocity * a.mass;
		Vector2D pB = b.velocity * b.mass;
		Vector2D parentP = source.velocity * source.mass;
		float parentL = source.inertia * source.angularVelocity;
		float fragmentL = a.inertia * a.angularVelocity + Vector2D.Cross(rA, pA)
			+ b.inertia * b.angularVelocity + Vector2D.Cross(rB, pB);
		float parentEnergy = Energy(source);
		float pError = (pA + pB - parentP).Length / parentP.Length;
		float lError = Math.Abs(fragmentL - parentL) / Math.Abs(parentL);
		float energyError = Math.Abs(Energy(a) + Energy(b) - parentEnergy) / parentEnergy;
		Console.WriteLine(scope $"fracture conservation relative errors P={pError} L={lError} E={energyError}");
		Check(pError <= Tolerance, "linear momentum conserved");
		Check(lError <= Tolerance, "angular momentum about parent COM conserved");
		Check(energyError <= Tolerance, "kinetic energy conserved before contacts");
		Check(a.angularVelocity == source.angularVelocity && b.angularVelocity == source.angularVelocity
			&& (a.velocity - (source.velocity + Vector2D.Cross(source.angularVelocity, rA))).Length <= Tolerance
			&& (b.velocity - (source.velocity + Vector2D.Cross(source.angularVelocity, rB))).Length <= Tolerance,
			"children inherit rigid velocity field");
	}

	private static float Energy(FractureFragment fragment)
		=> 0.5f * (fragment.mass * fragment.velocity.LengthSquared
			+ fragment.inertia * fragment.angularVelocity * fragment.angularVelocity);

	private static void CheckFragment(FractureFragment fragment, float mass, Vector2D center, float inertia)
	{
		Check(Math.Abs(fragment.mass - mass) <= Tolerance, "analytic child mass");
		Check((fragment.centerOfMass - center).Length <= Tolerance, "analytic child local COM");
		Check(Math.Abs(fragment.inertia - inertia) <= Math.Max(1.0f, inertia) * Tolerance, "analytic child COM inertia");
	}

	private static void TestMovingRectangle()
	{
		PhysicsWorld world = scope .(workerCount: 0);
		Configure(world);
		Rigidbody parent = Rectangle(world);
		parent.rotation = 0.4f;
		parent.velocity = .(2, -1);
		parent.angularVelocity = 3;
		uint32 sourceToken = world.GetBodyToken(parent.id);
		ShapeId oldShape = world.GetColliderShape(parent.id, 0);
		uint32 oldShapeToken = world.GetColliderToken(oldShape);
		Check(world.SetShapeOneWay(oldShape, .(0, 1)), "set source collider ownership data");
		Check(world.TryQueueFracture(parent, CutStart, CutEnd, 6.0f, 6.0f, bodySlots: 3, shapeSlots: 3),
			"host threshold accepts equality and reserves exact slot budget");
		parent.velocity = .(2, -1);
		Check(parent.IsValid && world.GetPendingCommandCount() == 1 && world.GetFractureEvents(default) == 0,
			"local setter preserves scheduled boundary cut");
		world.Step();
		FractureEvent[1] events = default;
		Check(world.GetFractureEvents(events) == 1, "exactly one cut event");
		let cut = events[0];
		Check(cut.tick == 1 && cut.source.body == parent.id && cut.source.token == sourceToken
			&& cut.localStart == CutStart && cut.localEnd == CutEnd && cut.origin == .(2, 3)
			&& cut.magnitude == 6.0f && cut.threshold == 6.0f, "debug source pose, seed and damage");
		Check(!parent.IsValid && !world.IsShapeValid(oldShape) && !world.TryGetColliderId(oldShapeToken, ?),
			"source body and collider identities retire");
		CheckFragment(cut.negative, 3, .(1.25f, 0), 3 * (1.5f * 1.5f + 4) / 12);
		CheckFragment(cut.positive, 5, .(-0.75f, 0), 5 * (2.5f * 2.5f + 4) / 12);
		CheckMotion(cut);
		for (let child in FractureFragment[2](cut.negative, cut.positive))
		{
			ShapeId shape = world.GetColliderShape(child.body, 0);
			Check(world.GetBodyToken(child.body) == child.token && child.token != 0 && child.token != sourceToken
				&& world.IsShapeValid(shape) && world.GetColliderToken(shape) != oldShapeToken,
				"children own fresh body and collider identities");
			bool hasFilter = world.TryGetBodyFilter(child.body, var filter);
			Check(world.GetShapeCount(child.body) == 1 && world.GetShapeDensity(shape) == 2.0f
				&& hasFilter && filter.categoryBits == 4 && filter.maskBits == 0,
				"child density and collision filter retained");
			Rigidbody childBody = .(world, child.body);
			Check(world.TryGetShapeOneWay(shape, var direction, ?)
				&& (direction - Vector2D(0, 1).Rotate(childBody.rotation)).Length <= Tolerance,
				"child one-way direction retained in the rotated collider frame");
		}

		for (int i = 1; i < 120; i++)
			world.Step();
		Check(world.GetFractureEvents(default) == 0 && world.GetFractureJointBreaks(default) == 0, "events expire on the next step");
		Rigidbody child = .(world, cut.negative.body);
		Check(child.IsValid && child.position.Length < 50.0f && child.velocity.Length < 50.0f, "finite moving fragments over 120 ticks");
	}

	private static void TestCompoundAndJoints()
	{
		PhysicsWorld world = scope .(workerCount: 2);
		Configure(world);
		Rigidbody parent = world.AddBody(.(-3, 2), computeMassFromDensity: true);
		AddRectangle(parent, -1.0f, 3.0f, 0.0f, 2.0f, 2.0f);
		AddRectangle(parent, 4.0f, 5.0f, -1.0f, 0.0f, 3.0f);
		parent.rotation = -0.7f;
		parent.velocity = .(-5, 3);
		parent.angularVelocity = -4;
		Rigidbody other = world.AddBody(.(8, 2));
		JointId attached = world.AddDistanceJoint(parent.id, other.id, parent.position, other.position);
		JointId anchored = world.AddDistanceJoint(parent.id, .(-3, 4));
		uint32 attachedToken = world.GetJointToken(attached);
		uint32 anchoredToken = world.GetJointToken(anchored);
		JointId unrelated = world.AddDistanceJoint(other.id, .(10, 4));
		Check(attachedToken != 0 && anchoredToken != 0 && world.IsJointValid(unrelated), "joint fixture created");
		world.QueueCommand(PhysicsCommand.Fracture(parent.id, CutStart, CutEnd, 12, 6, world.TickCount, 9));
		world.Step();
		FractureEvent[1] events = default;
		FractureJointBreak[2] breaks = default;
		Check(world.GetFractureEvents(events) == 1 && world.GetFractureJointBreaks(breaks) == 2,
			"compound publishes one fracture and two joint breaks");
		let cut = events[0];
		Check(cut.sequenceId == 9 && cut.firstJointBreak == 0 && cut.jointBreakCount == 2
			&& breaks[0].joint == attached && breaks[0].jointToken == attachedToken
			&& breaks[0].bodyB == other.id && breaks[0].tokenB == world.GetBodyToken(other.id)
			&& breaks[1].joint == anchored && breaks[1].jointToken == anchoredToken
			&& breaks[1].tokenB == 0 && breaks[1].tokenA == cut.source.token, "ordered joint breaks retain endpoint identities");
		Check(!world.IsJointValid(attached) && !world.IsJointValid(anchored) && world.IsJointValid(unrelated),
			"only attached joints retire");
		Vector2D rightCenter = .(31.0f / 13.0f, 8.5f / 13.0f);
		float rightInertia = 10.0f * (6.25f + 4.0f) / 12.0f + 3.0f * 2.0f / 12.0f
			+ 10.0f * (Vector2D(1.75f, 1.0f) - rightCenter).LengthSquared
			+ 3.0f * (Vector2D(4.5f, -0.5f) - rightCenter).LengthSquared;
		CheckFragment(cut.negative, 13, rightCenter, rightInertia);
		CheckFragment(cut.positive, 6, .(-0.25f, 1.0f), 6 * (2.25f + 4) / 12);
		Check(world.GetShapeCount(cut.negative.body) == 2 && world.GetShapeCount(cut.positive.body) == 1
			&& world.GetShapeDensity(world.GetColliderShape(cut.negative.body, 1)) == 3, "uncut offset collider goes to its half");
		CheckMotion(cut);
	}

	private static void TestRejections()
	{
		PhysicsWorld world = scope .(workerCount: 0);
		Configure(world);
		Rigidbody parent = Rectangle(world);
		Rigidbody other = world.AddBody(.(8, 8));
		JointId joint = world.AddDistanceJoint(parent.id, other.id, parent.position, other.position);
		BodyId stale = world.CreateBody(.(20, 20));
		world.DestroyBody(stale);
		List<uint8> initial = scope .();
		Check(world.SaveCheckpoint(initial) == .Ok, "save rejection fixture");
		world.Step();
		List<uint8> control = scope .();
		Check(world.SaveCheckpoint(control) == .Ok, "save unmodified reference tick");
		uint32 last = TokenSource.Last;
		uint32 token = world.GetBodyToken(parent.id);
		uint32 jointToken = world.GetJointToken(joint);
		PhysicsCommand[8] invalid = .(
			.Fracture(parent.id, .(3, -2), .(3, 2), 1, 1, 0, 1),
			.Fracture(parent.id, .(2, -2), .(2, 2), 1, 1, 0, 2),
			.Fracture(parent.id, .(1.99998f, -2), .(1.99998f, 2), 1, 1, 0, 3),
			.Fracture(stale, CutStart, CutEnd, 1, 1, 0, 4),
			.Fracture(parent.id, CutStart, CutEnd, 1, 2, 0, 5),
			.Fracture(parent.id, CutStart, CutEnd, 1, 1, 0, 6, bodySlots: 2),
			.Fracture(parent.id, CutStart, CutEnd, 1, 1, 0, 7, shapeSlots: 2),
			.Fracture(parent.id, .(float.NaN, 0), CutEnd, 1, 1, 0, 8));
		List<uint8> actual = scope .();
		for (let command in invalid)
		{
			Check(world.RestoreCheckpoint(initial) == .Ok, "rewind unchanged topology fixture");
			world.QueueCommand(command);
			world.Step();
			Check(world.GetPendingCommandCount() == 0 && world.GetFractureEvents(default) == 0
				&& world.GetFractureJointBreaks(default) == 0, "rejected cut retires command without topology events");
			Check(world.SaveCheckpoint(actual) == .Ok && BytesEqual(actual, control)
				&& TokenSource.Last == last && world.GetBodyToken(parent.id) == token
				&& world.GetJointToken(joint) == jointToken, "rejection leaves parent, pools, free slots and tokens byte-identical");
		}
	}

	private static bool BytesEqual(Span<uint8> first, Span<uint8> second)
	{
		if (first.Length != second.Length)
			return false;
		for (int i = 0; i < first.Length; i++)
			if (first[i] != second[i])
				return false;
		return true;
	}

	private static void TestCaps()
	{
		PhysicsWorld world = scope .(workerCount: 0);
		Configure(world);
		Rigidbody[5] parents = default;
		for (int i = 0; i < parents.Count; i++)
		{
			parents[i] = Rectangle(world);
			parents[i].position = .(i * 8, 3);
		}

		// Arrival order is reversed, but the first four by command order win.
		for (int i = parents.Count - 1; i >= 0; i--)
			world.QueueCommand(PhysicsCommand.Fracture(parents[i].id, CutStart, CutEnd, 1, 1, 0, (uint32)i));
		uint32 last = TokenSource.Last;
		world.Step();
		FractureEvent[2] prefix = default;
		Check(world.GetFractureEvents(prefix) == 4 && prefix[0].sequenceId == 0 && prefix[1].sequenceId == 1
			&& !parents[3].IsValid && parents[4].IsValid && TokenSource.Last - last == 16
			&& world.GetShapeCount(parents[4].id) == 1 && world.GetPendingCommandCount() == 1,
			"event reserve defers fifth cut without allocating new bodies, shapes or identities");
		List<uint8> deferred = scope .();
		Check(world.SaveCheckpoint(deferred) == .Ok && world.RestoreCheckpoint(deferred) == .Ok,
			"deferred cut survives checkpoint restore");
		world.Step();
		Check(world.GetFractureEvents(prefix) == 1 && prefix[0].sequenceId == 4 && !parents[4].IsValid,
			"fifth cut commits at the next boundary in original command order");
		bool filled = true;
		Rigidbody pendingSource = Rectangle(world);
		for (int i = 0; i < PhysicsWorld.MaxPendingFractures; i++)
			filled &= world.TryQueueFracture(pendingSource, CutStart, CutEnd, 0, 1);
		Check(filled && !world.TryQueueFracture(pendingSource, CutStart, CutEnd, 1, 1)
			&& world.GetPendingCommandCount() == PhysicsWorld.MaxPendingFractures, "pending fracture limit enforced");
	}

	private static void TestRollback()
	{
		PhysicsWorld world = scope .(workerCount: 0);
		PhysicsWorld peer = scope .(workerCount: 4);
		Configure(world);
		Rigidbody parent = Rectangle(world);
		parent.Sleep();
		Check(parent.IsSleeping, "sleeping source fixture");
		Check(!peer.TryQueueFracture(parent, CutStart, CutEnd, 1, 1), "foreign body rejected by handle API");
		Check(world.TryQueueFracture(parent, CutStart, CutEnd, 1, 1), "sleeping source queues");
		List<uint8> capture = scope .();
		Check(world.SaveReplayCapture(capture, 1.0f / 60.0f, 36) == .Ok, "debug capture saves pending fracture");
		Check(peer.RestoreReplayCapture(capture, var info) == .Ok && info.seed == 36, "peer restores pending seed and command");
		world.Step();
		peer.Step();
		FractureEvent[1] first = default;
		FractureEvent[1] second = default;
		Check(world.GetFractureEvents(first) == 1 && peer.GetFractureEvents(second) == 1
			&& first[0].negative.velocity == .Zero && first[0].positive.velocity == .Zero
			&& first[0].negative.angularVelocity == 0 && !world.IsBodySleeping(first[0].negative.body)
			&& first[0].negative.body == second[0].negative.body && first[0].positive.body == second[0].positive.body
			&& first[0].source.token == second[0].source.token, "sleeping source yields two awake fragments with zero initial motion");
		bool parity = world.ComputeStateHash() == peer.ComputeStateHash();
		for (int i = 1; i < 120; i++)
		{
			world.Step();
			peer.Step();
			parity &= world.ComputeStateHash() == peer.ComputeStateHash();
		}
		Check(parity, "120 ticks of inline versus worker rollback hash parity");
		List<uint8> after = scope .();
		Check(world.SaveCheckpoint(after) == .Ok, "checkpoint completed fracture");
		uint64 final = world.ComputeStateHash();
		Check(world.RestoreReplayCapture(capture, ?) == .Ok && parent.IsValid && parent.IsSleeping
			&& world.GetPendingCommandCount() == 1 && world.GetFractureEvents(default) == 0, "rewind topology and queued fracture");
		world.Step();
		Check(world.GetFractureEvents(default) == 1, "restored pending fracture commits again");
		Check(world.RestoreCheckpoint(after) == .Ok && !parent.IsValid && world.GetFractureEvents(default) == 0
			&& world.GetPendingCommandCount() == 0 && world.ComputeStateHash() == final, "completed checkpoint restores pieces and clears transient events");
	}
}
