using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;

namespace Example;

// Headless checks for continuous collision. Run with `Example --test-ccd`.
public static class ContinuousTests
{
	private const float Dt = 1.0f / 60.0f;
	private const float Speed = 100.0f;
	private const int ReferenceSteps = 4096;
	private static int checks;
	private static int failures;

	private static String[4] shapeNames = .("circle", "box", "capsule", "thin polygon");

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestConvexSweeps();
		TestSweepLimits();
		TestAngularFilters();
		TestAngularAudit();
		TestStaticWalls();
		TestSliding();
		TestSegmentsAndKinematic();
		TestDynamicPairs();
		TestResidualMaterialsAndOverlap();
		TestTargetCommands();
		TestFlag();
		TestMatrix();
		TestParity();
		TestJointedContacts();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	private struct CcdConfiguration
	{
		public int32 workers;
		public BroadphaseKind broadphase;
		public bool fixedOnly;

		public PhysicsWorld CreateWorld()
		{
			PhysicsWorld world = NewWorld(workers);
			world.broadphaseKind = broadphase;
			world.fixedOnlyAutomaticCcd = fixedOnly;
			return world;
		}
	}

	private static void TestMatrix()
	{
		for (bool fixedOnly in bool[2](false, true))
		{
			for (BroadphaseKind broadphase in BroadphaseKind[2](.SAP, .Tree))
			{
				for (int32 workers in int32[5](0, 1, 2, 4, 7))
				{
					CcdConfiguration config = .() { workers = workers, broadphase = broadphase, fixedOnly = fixedOnly };
					int firstCheck = checks;
					int firstFailure = failures;
					TestAngularBar(config);
					TestAngularPartners(config);
					TestAngularSidedness(config);
					TestResidualImpacts(config);
					TestMovingImpactResweep(config);
					TestRelativeMotionPolicy(config);
					TestPrescribedMotionAndTeleport(config);
					TestTargetAgainstBullet(config);
					TestRisingPlatformTarget(config);
					TestTargetSensorTransits(config);
					TestTargetSensorCutoff(config);
					TestCompoundClipping(config);
					TestSweptSensorOrderAndCutoff(config);
					TestOneSidedTravel(config);
					TestTinyStepReferences(config);
					TestGrazingSensor(config);
					TestSleepingPartner(config);
					Console.WriteLine(scope $"CCD matrix fixedOnly={fixedOnly} broadphase={broadphase} workers={workers}: {checks - firstCheck} checks, {failures - firstFailure} failures");
				}
			}
		}
	}

	// Limbs resting on the floor must not be stopped by CCD (it tore ragdolls apart),
	// while a jointed body in contact that would cross a thin wall still is.
	private static void TestJointedContacts()
	{
		{
			PhysicsWorld world = new .((int32)0);
			defer delete world;
			world.useWorldBounds = false;
			world.gravity = .(0, -9.81f);
			world.SetSolverSettings(.());
			Benchmarks.Ragdolls(world);
			for (int tick < 300)
				world.Step(1.0f / 60.0f);
			float gap = Benchmarks.JointGap(world);
			Check(gap <= 0.1f, scope $"128 ragdolls keep their joints together: gap={gap}");
		}
		{
			PhysicsWorld world = new .((int32)0);
			defer delete world;
			world.useWorldBounds = false;
			world.gravity = .Zero;
			world.AddBody(.(1, 0), isStatic: true).AddBoxShape(0.1f, 4, restitution: 0, friction: 0);
			Rigidbody shot = world.AddBody(.(0.8505f, 0), mass: 1);
			shot.AddCircleShape(0.1f, restitution: 0, friction: 0);
			Rigidbody tail = world.AddBody(.(0.4f, 0), mass: 1);
			tail.AddCircleShape(0.1f, restitution: 0, friction: 0);
			world.AddRevoluteJoint(shot.id, tail.id, .(0.6f, 0));
			world.SetVelocity(shot.id, .(100, 0));
			world.SetVelocity(tail.id, .(100, 0));
			world.Step(1.0f / 60.0f);
			world.TryGetPosition(shot.id, var position);
			Check(position.x < 0.95f, scope $"jointed body in contact does not tunnel: x={position.x}");
		}
	}

	private static void Check(bool condition, StringView message)
	{
		checks++;
		if (!condition)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {message}");
		}
	}

	private static void TestConvexSweeps()
	{
		ConvexSweepMotion still = default;
		ConvexProxy ball = default;
		ball.Add(.Zero);
		ball.radius = 0.1f;

		ConvexProxy bar = default;
		bar.Add(.(-2.0f, -0.05f));
		bar.Add(.(2.0f, -0.05f));
		bar.Add(.(2.0f, 0.05f));
		bar.Add(.(-2.0f, 0.05f));
		ConvexSweepMotion spin = .(.Zero, .Zero, .Zero, 0.0f, 2.0f * Math.PI_f);
		ConvexSweepMotion target = .(.Zero, .(0.0f, 1.5f), .Zero, 0.0f, 0.0f);
		double barAngle = Math.Acos(0.15 / 1.5);
		ConvexSweepResult hit = ConvexSweep.Cast(ref bar, spin, ref ball, target);
		CheckSweepHit(hit, barAngle / spin.turn, 0.00002, "stationary COM, rotating thin bar");
		Check(Math.Abs(hit.contact.pointB.y - 1.49f) < 0.0001f
			&& Math.Abs(Math.Abs(hit.contact.normal.x) - 0.9949874f) < 0.0001f,
			"bar witness lies on the analytic circle tangent");
		AABB barBounds;
		Check(ConvexSweep.TryBounds(ref bar, spin, out barBounds)
			&& barBounds.Contains(Vector2D(0.0f, 2.0f)) && barBounds.Contains(Vector2D(0.0f, -2.0f)),
			"full turn bounds include intermediate bar poses outside both endpoint boxes");
		spin.turn *= 128.0f;
		CheckSweepHit(ConvexSweep.Cast(ref bar, spin, ref ball, target), barAngle / spin.turn, 0.0000002,
			"128 turns retain the first impact");
		ConvexSweepResult limited = ConvexSweep.Cast(ref bar, spin, ref ball, target, 1);
		Check(limited.status == .Unresolved && limited.fraction > 0.0 && limited.fraction < barAngle / spin.turn,
			"iteration exhaustion supplies a safe fraction and no contact");
		spin.turn = 1e20f;
		Check(ConvexSweep.Cast(ref bar, spin, ref ball, target).status == .Unresolved
			&& ConvexSweep.TryBounds(ref bar, spin, out barBounds) && barBounds.Contains(Vector2D(0.0f, 2.0f)),
			"unusable angle stops the cast while the full orbit remains bounded");

		ConvexProxy capsule = default;
		capsule.Add(.(-2.0f, 0.0f));
		capsule.Add(.(2.0f, 0.0f));
		capsule.radius = 0.2f;
		spin.turn = -2.0f * Math.PI_f;
		CheckSweepHit(ConvexSweep.Cast(ref capsule, spin, ref ball, target), Math.Acos(0.3 / 1.5) / -spin.turn,
			0.00003, "negative angular travel of a capsule");

		ConvexProxy triangle = default;
		triangle.Add(.(-1.0f, -1.0f));
		triangle.Add(.(1.0f, 0.0f));
		triangle.Add(.(-1.0f, 1.0f));
		ConvexSweepMotion slide = .(.Zero, .Zero, .(3.8f, 0.0f), 0.0f, 0.0f);
		target.start = .(3.0f, 0.0f);
		CheckSweepHit(ConvexSweep.Cast(ref triangle, slide, ref ball, target), 0.5, 0.00004, "convex tip translation");
		CheckSweepHit(ConvexSweep.Cast(ref triangle, still, ref ball, still), 0.0, 0.0, "initial convex overlap");

		ConvexProxy child = default;
		child.Add(.(12.0f, -2.0f));
		child.radius = 0.1f;
		ConvexSweepMotion orbit = .(.(10.0f, -2.0f), .(3.0f, 4.0f), .(0.5f, -0.25f), 0.0f, 2.0f * Math.PI_f);
		target.start = .(3.0f, 6.0f);
		target.move = orbit.move;
		double orbitTime = (3.141592653589793 / 2.0 - 2.0 * Math.Asin(0.2 / 4.0)) / orbit.turn;
		CheckSweepHit(ConvexSweep.Cast(ref child, orbit, ref ball, target), orbitTime, 0.00002,
			"offset compound child rotates around a translating COM");
		AABB orbitBounds;
		Check(ConvexSweep.TryBounds(ref child, orbit, out orbitBounds)
			&& orbitBounds.Contains(Vector2D(0.9f, 1.65f)) && orbitBounds.Contains(Vector2D(5.6f, 6.1f)),
			"compound bounds include COM travel, offset and skin");
		AABB otherBounds;
		Check(ConvexSweep.TryBounds(ref ball, orbit, out otherBounds), "separate compound child bounds");
		AABB compoundBounds = orbitBounds.Combined(otherBounds);
		Check(compoundBounds.Contains(orbitBounds) && compoundBounds.Contains(otherBounds), "compound union contains both children");

		ConvexProxy opposite = child;
		opposite.points[0].x = 8.0f;
		target = orbit;
		target.turn = -orbit.turn;
		CheckSweepHit(ConvexSweep.Cast(ref child, orbit, ref opposite, target), Math.Acos(0.2 / 4.0) / orbit.turn,
			0.00002, "both child rotations contribute to relative closing");
	}

	private static void CheckSweepHit(ConvexSweepResult hit, double expected, double tolerance, StringView label)
	{
		Check(hit.status == .Contact && hit.fraction <= expected + 1e-7 && Math.Abs(hit.fraction - expected) <= tolerance,
			scope $"{label}: fraction={hit.fraction}, expected={expected}, contact={hit.status == .Contact}");
		Check(Math.Abs(hit.contact.normal.Length - 1.0f) < 0.00001f
			&& ((hit.contact.pointA - hit.contact.pointB) - hit.contact.normal * hit.contact.distance).Length < 0.0001f,
			scope $"{label}: consistent witnesses and unit normal");
	}

	private static void TestSweepLimits()
	{
		ConvexProxy disk = default;
		disk.Add(.Zero);
		disk.radius = 0.5f;
		ConvexProxy other = disk;
		ConvexSweepMotion a = .(.Zero, .(100000000.0f, 0.0f), .(4.0f, 0.0f), 0.0f, 0.0f);
		ConvexSweepMotion b = .(.Zero, a.start, .(0.0f, 0.0f), 0.0f, 0.0f);
		// Shift the second local center by 3 m, below float world precision here.
		other.points[0].x = 3.0f;
		b.move.x = -2.0f;
		CheckSweepHit(ConvexSweep.Cast(ref disk, a, ref other, b), 1.0 / 3.0, 0.00002, "relative circles at large world origin");
		a.start = .Zero;
		b.start = .(2.0f, 1.0f);
		b.move = .Zero;
		other.points[0] = .Zero;
		CheckSweepHit(ConvexSweep.Cast(ref disk, a, ref other, b), 0.5, 0.002, "grazing circles");
		b.start.y = 1.01f;
		Check(ConvexSweep.Cast(ref disk, a, ref other, b).status == .Clear, "near-tangent miss is certified clear");
		b.start = .(5.0f, 0.0f);
		CheckSweepHit(ConvexSweep.Cast(ref disk, a, ref other, b), 1.0, 0.00004, "contact at the interval endpoint");
		a.move = .Zero;
		Check(ConvexSweep.Cast(ref disk, a, ref other, b).status == .Clear, "stationary separated pair is clear");
		b.start = .Zero;
		CheckSweepHit(ConvexSweep.Cast(ref disk, a, ref other, b), 0.0, 0.0, "coincident circle cores");
		other.Add(.Zero);
		other.radius = 0.0f;
		disk.radius = 0.0f;
		CheckSweepHit(ConvexSweep.Cast(ref disk, a, ref other, b), 0.0, 0.0, "repeated vertices and zero-area cores");
		other.count = 0;
		AABB invalidBounds;
		Check(ConvexSweep.Cast(ref disk, a, ref other, b).status == .Unresolved
			&& !ConvexSweep.TryBounds(ref other, b, out invalidBounds), "empty proxy is rejected");
		other = disk;
		b.start.x = float.NaN;
		Check(ConvexSweep.Cast(ref disk, a, ref other, b).status == .Unresolved
			&& !ConvexSweep.TryBounds(ref other, b, out invalidBounds), "nonfinite motion is rejected");

		PairState first = default;
		first.slotB = 1;
		PairState second = first;
		second.slotB = 2;
		Check(ConvexSweep.Precedes(0.5, second, 8, 8, 0.50000001, first, 0, 0),
			"distinct times sort before pair identity even when very close");
		Check(ConvexSweep.Precedes(0.5, first, 8, 8, 0.5, second, 0, 0)
			&& !ConvexSweep.Precedes(0.5, second, 0, 0, 0.5, first, 8, 8), "exact ties sort by canonical pair");
		Check(ConvexSweep.Precedes(0.5, first, 0, 9, 0.5, first, 1, 0)
			&& ConvexSweep.Precedes(0.5, first, 1, 0, 0.5, first, 1, 1)
			&& !ConvexSweep.Precedes(0.5, first, 1, 1, 0.5, first, 1, 1), "parts determine remaining ties");
		Check(ConvexSweep.Precedes(1.0, first, 0, 0, double.NaN, second, 0, 0)
			&& !ConvexSweep.Precedes(double.NaN, first, 0, 0, 1.0, second, 0, 0), "nonfinite time cannot win");
	}

	private static void TestAngularBar(CcdConfiguration config)
	{
		for (int mode < 10)
		{
			PhysicsWorld world = config.CreateWorld();
			defer delete world;
			Rigidbody bar = world.AddBody(.Zero);
			bar.AddBoxShape(4.0f, 0.1f);
			bar.angularDamping = 0.0f;
			float start = mode == 2 ? 2.0f * Math.PI_f : 0.0f;
			float turn = mode == 2 ? -4.0f * Math.PI_f : 2.0f * Math.PI_f;
			if (mode == 4 || mode == 5)
				turn = 2.0e8f;
			else if (mode == 7 || mode == 8)
				turn = 128.0f * Math.PI_f;
			else if (mode == 9)
				turn = -0.2f;
			world.SetPose(bar.id, .Zero, start);
			bar.angularVelocity = turn / Dt;
			float height = mode == 3 ? 2.2f : 1.5f;
			Vector2D targetPosition = .(0.0f, height);
			if (mode == 7 || mode == 8)
				targetPosition = .(1.49f, 1.49f);
			else if (mode == 9)
				// Starts within the proximity band and rotates farther away.
				targetPosition = .(1.5f, 0.150004f);
			Rigidbody target = world.AddBody(targetPosition, isStatic: true);
			ShapeId targetShape = target.AddCircleShape(0.1f);
			if (mode == 1 || mode == 5 || mode == 6 || mode == 8 || mode == 9)
				world.SetShapeSensor(targetShape, true);
			if (mode == 6)
				world.AddBody(.(1.0f, 1.0f), isStatic: true).AddCircleShape(0.1f);
			world.Step(Dt);

			world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
			float firstAngle = start + turn * (float)first;
			float expectedAngle = (float)Math.Acos(0.15 / 1.5);
			if (mode == 0 || mode == 2)
			{
				Check(Math.Abs(firstAngle - (start + Math.Sign(turn) * expectedAngle)) < 0.006f,
					scope $"pure spin hits at analytic angle, mode {mode}: {firstAngle}");
				// Project the circle into the bar's frame at finely spaced times.
				// Its projection along the bar stays inside the two end faces.
				double sampledAngle = double.NaN;
				for (int sample = 1; sample <= ReferenceSteps; sample++)
				{
					double angle = start + (double)turn * sample / ReferenceSteps;
					if (1.5 * Math.Abs(Math.Cos(angle)) <= 0.15)
					{
						sampledAngle = angle;
						break;
					}
				}
				Check(Math.Abs(firstAngle - sampledAngle) < 0.006,
					scope $"pure spin matches sampled first contact, mode {mode}: angle={firstAngle}, reference={sampledAngle}");
				if (mode == 0)
					Console.WriteLine(scope $"CCD spin: first angle={firstAngle} rad, sampled angle={sampledAngle} rad");
			}
			else if (mode == 4)
				Check(bar.rotation == start, "an unusable solid cast retains its start");
			else if (mode == 6)
				Check(firstAngle < 0.8f, "a solid impact changes the path before the sensor");
			else if (mode == 7)
			{
				// The circle stays beyond the bar's corner radius at every angle.
				// The long sweep has a safe prefix but cannot certify the whole tick.
				Check(bar.rotation > 0.0f && bar.rotation < 2.0f, scope $"solid exhaustion preserves nonzero safe travel: {bar.rotation}");
			}
			else
				Check(Math.Abs(bar.rotation - (start + turn)) <= 0.00001f * Math.Abs(turn),
					scope $"near miss or sensor permits the full turn, mode {mode}: {bar.rotation}");
			if (mode == 0 || mode == 2 || mode == 6)
				Check(impacts > 0 && Energy(bar) <= 1.001f * bar.inertia * (turn / Dt) * (turn / Dt),
					"rotation-only impact transfers momentum without gaining energy");
			else
				Check(bar.position == .Zero && Math.Abs(bar.angularVelocity - turn / Dt) <= 0.00001f * Math.Abs(turn / Dt),
					"uncontacted and unresolved paths preserve their linear and angular velocity");
			if (mode == 4 || mode == 7)
				Check(unresolved == 1 && impacts == 0 && !exhausted, "angular nonconvergence is reported without an impulse");
			PairEvent[2] events = default;
			int count = world.PairEvents(events);
			Check(mode == 1 ? count == 2 && events[0].isSensor && events[0].started && !events[1].started : count == 0,
				scope $"angular sensor transit evidence and cutoff, mode {mode}: {count}");
		}

		PhysicsWorld world = config.CreateWorld();
		defer delete world;
		Rigidbody compound = world.AddBody(.(-2.0f, 0.0f));
		compound.AddCircleShape(0.1f, offset: .(1.0f, 0.0f));
		compound.AddCircleShape(0.1f, offset: .(3.0f, 0.0f));
		compound.angularDamping = 0.0f;
		compound.angularVelocity = 2.0f * Math.PI_f / Dt;
		world.AddBody(.(0.0f, 1.0f), isStatic: true).AddCircleShape(0.1f);
		world.Step(Dt);
		float expected = Math.PI_f * 0.5f - 2.0f * (float)Math.Asin(0.1);
		world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
		Check(Math.Abs(first * 2.0 * (double)Math.PI_f - expected) < 0.012, scope $"offset child orbit TOI: {first * 2.0 * (double)Math.PI_f}");
		Vector2D com = compound.position + Vector2D(2.0f, 0.0f).Rotate(compound.rotation);
		Check(impacts == 1 && (com - compound.velocity * (Dt * (float)(1.0 - first))).Length < 0.009f,
			"offset child COM starts stationary and follows the post-impact velocity within angular clearance");
	}

	private static void TestAngularPartners(CcdConfiguration config)
	{
		for (BodyMotion motion in BodyMotion[2](.Kinematic, .Dynamic))
		{
			for (int flags < 4)
			{
				PhysicsWorld world = config.CreateWorld();
				defer delete world;
				Rigidbody ball = AddShot(world, 0, .(0.0f, 1.5f), .(6.0f, 0.0f));
				Rigidbody bar = world.AddBody(.Zero);
				bar.AddBoxShape(4.0f, 0.1f);
				world.SetMotion(bar.id, motion);
				bar.angularDamping = 0.0f;
				world.SetContinuous(ball.id, (flags & 1) != 0);
				world.SetContinuous(bar.id, (flags & 2) != 0);
				float turn = 2.0f * Math.PI_f;
				if (motion == .Kinematic)
					bar.SetKinematicTarget(.Zero, turn);
				else
					bar.angularVelocity = turn / Dt;
				world.Step(Dt);

				bool cut = motion == .Kinematic ? (!config.fixedOnly || (flags & 1) != 0)
					: (flags != 0 && (!config.fixedOnly || flags != 3));
				world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
				Check(cut ? first * 0.1 > 0.022 && first * 0.1 < 0.025 && ball.velocity.x < 0.0f
					: Math.Abs(ball.position.x - 0.1f) < 0.00001f && impacts == 0,
					scope $"rotating {motion} partner, config.fixedOnly={config.fixedOnly} flags={flags}: x={ball.position.x}");
				Check(cut && motion == .Dynamic ? Math.Abs(bar.rotation - (turn * (float)first
					+ bar.angularVelocity * Dt * (float)(1.0 - first))) < 0.001f
					: Math.Abs(bar.rotation - turn) < 0.00001f, "free partners share impact time and kinematics land exactly");
			}
		}
	}

	private static void TestAngularSidedness(CcdConfiguration config)
	{
		for (int kind < 3)
		{
			for (bool front in bool[2](false, true))
			{
				PhysicsWorld world = config.CreateWorld();
				defer delete world;
				Rigidbody bar = world.AddBody(.Zero);
				bar.AddBoxShape(4.0f, 0.1f);
				bar.angularDamping = 0.0f;
				bar.angularVelocity = 1.0f / Dt;
				Rigidbody wall = world.AddBody(.Zero, isStatic: true);
				Vector2D left = .(1.0f, 0.7f);
				Vector2D right = .(2.0f, 0.7f);
				Vector2D p1 = front ? right : left;
				Vector2D p2 = front ? left : right;
				if (kind == 0)
					wall.AddSegmentShape(p1, p2);
				else if (kind == 1)
				{
					Vector2D[3] points = .(p1, .(1.5f, 0.7f), p2);
					wall.AddChainShape(.(&points[0], 3), isTwoSided: false);
				}
				else
				{
					ShapeId shape = wall.AddBoxShape(1.0f, 0.04f, offset: .(1.5f, 0.7f));
					world.SetShapeOneWay(shape, front ? .(0.0f, -1.0f) : .(0.0f, 1.0f), Math.PI_f * 0.49f);
				}
				world.Step(Dt);
				Check(front ? bar.rotation > 0.25f && bar.rotation < 0.4f : Math.Abs(bar.rotation - 1.0f) < 0.00001f,
					scope $"rotation respects front approach, geometry {kind}, front={front}: {bar.rotation}");
			}
		}

		for (bool front in bool[2](false, true))
		{
			PhysicsWorld world = config.CreateWorld();
			defer delete world;
			Rigidbody ball = AddShot(world, 0, .(0.0f, 1.5f), .(6.0f, 0.0f));
			if (config.fixedOnly)
				world.SetContinuous(ball.id, true);
			Rigidbody blade = world.AddBody(.Zero);
			world.SetMotion(blade.id, .Kinematic);
			Vector2D inner = .(0.8f, 0.0f);
			Vector2D outer = .(2.0f, 0.0f);
			blade.AddSegmentShape(front ? inner : outer, front ? outer : inner);
			blade.SetKinematicTarget(.Zero, 2.0f);
			world.Step(Dt);
			world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
			Check(front ? first * 0.1 > 0.072 && first * 0.1 < 0.076 && ball.velocity.x < 0.0f
				: Math.Abs(ball.position.x - 0.1f) < 0.00001f && impacts == 0,
				scope $"rotating kinematic face, front={front}: x={ball.position.x}");
			Check(blade.rotation == 2.0f, "the rotating one-sided target keeps its prescribed endpoint");
		}
	}

	private static void TestAngularFilters()
	{
		for (int mode < 4)
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			Rigidbody bar = world.AddBody(.(10.0f, 2.0f));
			bar.AddBoxShape(4.0f, 0.1f);
			bar.angularDamping = 0.0f;
			bar.angularVelocity = 2.0f * Math.PI_f / Dt;
			Rigidbody target = world.AddBody(.(10.0f, 3.5f), isStatic: true);
			ShapeId shape = target.AddCircleShape(0.1f);
			if (mode == 0 || mode == 3)
				world.SetShapeCollisionFilter(shape, .(categoryBits: 2, maskBits: 0));
			if (mode == 3)
				world.SetShapeSensor(shape, true);
			int calls = 0;
			Vector2D witness = .Zero;
			ContactFilterFunc filter = scope [&] (modification) =>
				{
					calls++;
					witness = modification.point;
					modification.enabled = mode == 2;
				};
			world.SetContactFilter(filter);
			world.Step(Dt);
			world.SetContactFilter(null);
			Check(calls == ((mode == 1 || mode == 2) ? 1 : 0), scope $"angular filter, mode {mode}: {calls} calls");
			if (calls == 1)
				Check(Math.Abs((witness - target.position).Length - 0.1f) < 0.00005f, "angular contact filter receives a world-space witness");
			world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
			Check(mode == 2 ? first * 2.0 * (double)Math.PI_f < 1.48 && impacts == 1 : bar.rotation > 6.28f && impacts == 0,
				"only an enabled filtered hit responds to angular travel");
			PairEvent[2] events = default;
			Check(world.PairEvents(events) == 0, "shape filters also suppress angular sensor transitions");
		}
	}

	private static void TestAngularAudit()
	{
		uint64 expected = 0;
		for (int configuration < 4)
		{
			int32 workers = (configuration & 1) == 0 ? 0 : 4;
			PhysicsWorld world = NewWorld(workers);
			defer delete world;
			world.broadphaseKind = configuration < 2 ? .Tree : .SAP;
			Rigidbody bar = world.AddBody(.Zero);
			bar.AddBoxShape(4.0f, 0.1f);
			bar.angularDamping = 0.0f;
			world.AddBody(.(0.0f, 1.5f), isStatic: true).AddCircleShape(0.1f);
			ShapeId sensor = world.AddBody(.(1.2f, 0.8f), isStatic: true).AddCircleShape(0.1f);
			world.SetShapeSensor(sensor, true);
			for (int i < 240)
			{
				world.SetPose(bar.id, .Zero, 0.0f);
				bar.velocity = .Zero;
				bar.angularVelocity = 2.0f * Math.PI_f / Dt;
				world.Step(Dt);
			}
			int hits = 0;
			PairEvent[2] events = default;
#if BF_PLATFORM_LINUX
			HeapCounter.Start();
#endif
			for (int i < 1200)
			{
				world.SetPose(bar.id, .Zero, 0.0f);
				bar.velocity = .Zero;
				bar.angularVelocity = 2.0f * Math.PI_f / Dt;
				world.Step(Dt);
				world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
				if (impacts == 1 && first * 2.0 * (double)Math.PI_f > 1.46 && first * 2.0 * (double)Math.PI_f < 1.48 && world.PairEvents(events) == 2
					&& events[0].isSensor && events[0].started && !events[1].started)
					hits++;
			}
#if BF_PLATFORM_LINUX
			HeapCounter.Stop();
			Check(HeapCounter.Allocations == 0, scope $"warmed angular steps allocate zero times, config={configuration} workers={workers}: {HeapCounter.Allocations}");
#endif
			Check(hits == 1200, scope $"audited angular cast stays active, config={configuration} workers={workers}: {hits}");
			uint64 hash = world.ComputeStateHash();
			if (configuration == 0)
				expected = hash;
			else
				Check(hash == expected, "angular CCD state is bit-exact across worker counts and broadphases");
		}
	}

	private static PhysicsWorld NewWorld(int32 workers = 0)
	{
		PhysicsWorld world = new .(workers);
		world.useWorldBounds = false;
		world.gravity = .Zero;
		return world;
	}

	private static Rigidbody AddShot(PhysicsWorld world, int kind, Vector2D position, Vector2D velocity)
	{
		Rigidbody body = world.AddBody(position, mass: 1.0f);
		switch (kind)
		{
		case 0: body.AddCircleShape(0.1f);
		case 1: body.AddBoxShape(0.2f, 0.2f);
		case 2: body.AddCapsuleShape(0.15f, 0.05f);
		default:
			Vector2D[4] sliver = .(.(-0.3f, -0.01f), .(0.3f, -0.01f), .(0.3f, 0.01f), .(-0.3f, 0.01f));
			body.AddPolygonShape(Span<Vector2D>(&sliver[0], 4));
		}
		body.velocity = velocity;
		return body;
	}

	private static float Energy(Rigidbody body)
	{
		float spin = body.angularVelocity;
		return body.mass * body.velocity.LengthSquared + body.inertia * spin * spin;
	}

	// A 0.1 m wall at x = 5: one box, or a column of 0.1 m tiles.
	private static void AddWall(PhysicsWorld world, bool tiles)
	{
		if (!tiles)
		{
			world.AddBody(.(5.0f, 0.0f), isStatic: true).AddBoxShape(0.1f, 20.0f);
			return;
		}
		for (int i = -100; i <= 100; i++)
			world.AddBody(.(5.0f, i * 0.1f), isStatic: true).AddBoxShape(0.1f, 0.1f);
	}

	private static void TestStaticWalls()
	{
		for (int kind = 0; kind < 4; kind++)
		{
			for (bool tiles in bool[2](false, true))
			{
				for (bool flag in bool[2](false, true))
				{
					for (BroadphaseKind broadphaseKind in BroadphaseKind[2](.SAP, .Tree))
					{
						// Head on, onto a tile seam, oblique, and spinning at several phases.
						for (int shot = 0; shot < 8; shot++)
						{
							PhysicsWorld world = NewWorld();
							defer delete world;
							world.broadphaseKind = broadphaseKind;
							AddWall(world, tiles);

							Vector2D start = .(shot * 0.17f, shot == 1 ? 0.05f : 0.0f);
							Vector2D velocity = shot == 2 ? .(Speed * 0.8f, Speed * 0.6f) : .(Speed, 0.0f);
							Rigidbody body = AddShot(world, kind, start, velocity);
							world.SetContinuous(body.id, flag);
							if (shot >= 3)
							{
								body.rotation = shot * 0.4f;
								body.angularVelocity = (shot - 5) * 8.0f;
							}

							float energy = Energy(body);
							float farthest = start.x;
							bool gained = false;
							for (int tick = 0; tick < 60; tick++)
							{
								float startX = body.position.x;
								float velocityX = body.velocity.x;
								world.Step(Dt);
								world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
								farthest = Math.Max(farthest, body.position.x);
								if (impacts > 0)
									farthest = Math.Max(farthest, startX + velocityX * Dt * (float)first);
								gained |= Energy(body) > energy * 1.001f;
							}
							String name = scope $"{shapeNames[kind]} tiles={tiles} flag={flag} {broadphaseKind} shot {shot}";
							Check(farthest < 5.0f && body.position.x < 5.0f, scope $"no tunnelling {name} (farthest {farthest})");
							Check(!gained, scope $"no energy gain {name}");
							Check(farthest > 4.5f, scope $"reached the wall {name} (farthest {farthest})");
						}
					}
				}
			}
		}
	}

	// Fast motion along a tile floor under gravity must not snag on tile seams.
	private static void TestSliding()
	{
		for (int kind = 0; kind < 3; kind++)
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			world.gravity = .(0.0f, -10.0f);
			for (int i = 0; i < 400; i++)
			{
				Rigidbody tile = world.AddBody(.(i * 0.5f, -0.25f), isStatic: true);
				tile.AddBoxShape(0.5f, 0.5f, friction: 0.0f);
			}
			Rigidbody body = AddShot(world, kind, .(1.0f, kind == 2 ? 0.05f : 0.1f), .(30.0f, 0.0f));
			body.SetFreezeRotation(true);
			float lowest = 1.0f;
			for (int tick = 0; tick < 120; tick++)
			{
				world.Step(Dt);
				lowest = Math.Min(lowest, body.position.y);
			}
			// Friction of the shape itself still slows it; it must keep going.
			Check(body.position.x > 20.0f && lowest > 0.0f, scope $"slides over seams {shapeNames[kind]} (x {body.position.x}, y {lowest})");
		}
	}

	private static void TestSegmentsAndKinematic()
	{
		for (int kind = 0; kind < 4; kind++)
		{
			// Zero-thickness geometry: a two-sided segment and a two-sided chain.
			for (bool chain in bool[2](false, true))
			{
				PhysicsWorld world = NewWorld();
				defer delete world;
				Rigidbody wall = world.AddBody(.(5.0f, 0.0f), isStatic: true);
				if (chain)
				{
					Vector2D[3] links = .(.(0.0f, -3.0f), .(0.0f, 1.0f), .(0.0f, 3.0f));
					wall.AddChainShape(.(&links[0], 3), isTwoSided: true);
				}
				else
					wall.AddSegmentShape(.(0.0f, -3.0f), .(0.0f, 3.0f), isTwoSided: true);
				Rigidbody body = AddShot(world, kind, .Zero, .(Speed, 0.0f));
				for (int tick = 0; tick < 30; tick++)
					world.Step(Dt);
				Check(body.position.x < 5.0f, scope $"{shapeNames[kind]} stopped by chain={chain} (x {body.position.x})");
			}

			// Into a resting kinematic wall, and a fast kinematic wall into a resting body.
			for (bool wallMoves in bool[2](false, true))
			{
				PhysicsWorld world = NewWorld();
				defer delete world;
				Rigidbody wall = world.AddBody(.(5.0f, 0.0f));
				wall.AddBoxShape(0.1f, 6.0f);
				world.SetMotion(wall.id, .Kinematic);
				Rigidbody body = AddShot(world, kind, .Zero, wallMoves ? .Zero : .(Speed, 0.0f));
				bool passed = false;
				for (int tick = 0; tick < 30; tick++)
				{
					if (wallMoves)
						wall.velocity = .(-Speed, 0.0f);
					world.Step(Dt);
					passed |= body.position.x > wall.position.x;
				}
				Check(!passed, scope $"{shapeNames[kind]} kinematic wall, wall moves={wallMoves}");
			}
		}

		// A one-sided segment lets fast bodies through from behind.
		PhysicsWorld world = NewWorld();
		defer delete world;
		// Front faces -x.
		world.AddBody(.(5.0f, 0.0f), isStatic: true).AddSegmentShape(.(0.0f, -3.0f), .(0.0f, 3.0f));
		Rigidbody behind = AddShot(world, 0, .(10.0f, 0.0f), .(-Speed, 0.0f));
		for (int tick = 0; tick < 30; tick++)
			world.Step(Dt);
		Check(behind.position.x < 0.0f, "one-sided segment passable from behind");
	}

	private static void TestDynamicPairs()
	{
		for (int kind = 0; kind < 4; kind++)
		{
			// 0 = flag on the bullet, 1 = flag on the target, 2 = both, head-on.
			for (int mode = 0; mode < 3; mode++)
			{
				PhysicsWorld world = NewWorld();
				defer delete world;
				Rigidbody bullet = AddShot(world, kind, .Zero, .(Speed, 0.0f));
				Rigidbody plate = world.AddBody(.(5.0f, 0.0f), mass: 1.0f);
				plate.AddBoxShape(0.1f, 2.0f);
				if (mode == 2)
					plate.velocity = .(-Speed, 0.0f);
				if (mode != 1)
					world.SetContinuous(bullet.id, true);
				if (mode != 0)
					world.SetContinuous(plate.id, true);

				float energy = Energy(bullet) + Energy(plate);
				float momentum = bullet.mass * bullet.velocity.x + plate.mass * plate.velocity.x;
				bool passed = false;
				bool gained = false;
				for (int tick = 0; tick < 30; tick++)
				{
					world.Step(Dt);
					passed |= bullet.position.x > plate.position.x;
					gained |= Energy(bullet) + Energy(plate) > energy * 1.001f;
				}
				String name = scope $"{shapeNames[kind]} mode {mode}";
				Check(!passed, scope $"dynamic-dynamic no tunnelling {name}");
				Check(!gained, scope $"dynamic-dynamic no energy gain {name}");
				Check(Math.Abs(bullet.mass * bullet.velocity.x + plate.mass * plate.velocity.x - momentum) < 0.5f, scope $"momentum {name}");
			}
		}

		// Opt-in: without the flag two dynamic bodies may pass each other.
		PhysicsWorld world = NewWorld();
		defer delete world;
		Rigidbody bullet = AddShot(world, 0, .Zero, .(Speed, 0.0f));
		Rigidbody plate = world.AddBody(.(5.0f, 0.0f), mass: 1.0f);
		plate.AddBoxShape(0.1f, 2.0f);
		for (int tick = 0; tick < 30; tick++)
			world.Step(Dt);
		Check(bullet.position.x > plate.position.x, "dynamic-dynamic CCD is opt-in");
	}

	private static Rigidbody AddElasticBall(PhysicsWorld world, Vector2D position, Vector2D velocity)
	{
		Rigidbody ball = world.AddBody(position, mass: 1.0f);
		ball.AddCircleShape(0.1f, restitution: 1.0f, friction: 0.0f);
		ball.velocity = velocity;
		return ball;
	}

	private static void TestResidualImpacts(CcdConfiguration config)
	{
		for (bool limited in bool[2](false, true))
		{
			PhysicsWorld world = config.CreateWorld();
			defer delete world;
			world.gravity = .(0.0f, -12.0f);
			for (float side in float[2](-1.0f, 1.0f))
				world.AddBody(.(side * 0.55f, 0.0f), isStatic: true).AddBoxShape(0.1f, 4.0f, restitution: 1.0f, friction: 0.0f);

			Rigidbody sensor = world.AddBody(.(-0.25f, 0.0f), isStatic: true);
			world.SetShapeSensor(sensor.AddCircleShape(0.025f), true);
			float speed = limited ? 600.0f : 120.0f;
			Rigidbody ball = AddElasticBall(world, .Zero, .(speed, 0.0f));
			Rigidbody unrelated = AddElasticBall(world, .(0.0f, 6.0f), .(12.0f, 0.0f));
			world.Step(Dt);
			world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
			// The faces are at ±0.5. Each reversal is within 1 cm of the
			// analytic ±0.4 centre; two reversals leave x=0.36 with the allowance.
			float expected = limited ? -0.41f : 0.36f;
			Check(impacts == (limited ? PhysicsWorld.MaxCcdImpactsPerTick : 2) && unresolved == 0 && exhausted == limited,
				scope $"bounded ricochet: {impacts} impacts, {unresolved} unresolved, exhausted={exhausted}");
			Check(Math.Abs(ball.position.x - expected) < 0.001f && Math.Abs(ball.velocity.x - speed) < 0.001f
				&& Math.Abs(first * Dt - 0.4 / speed) <= 0.0101 / speed,
				scope $"ricochet travel and first contact: x={ball.position.x}, vx={ball.velocity.x}, t={first * Dt}");
			Check(Math.Abs(ball.velocity.y + 12.0f * Dt) < 0.00001f && Math.Abs(unrelated.position.x - 12.0f * Dt) < 0.00001f,
				"gravity is integrated once and the unrelated path survives the impact cap");
			Check(Math.Abs(Energy(ball) - (speed * speed + 12.0f * Dt * 12.0f * Dt)) < 0.001f * speed * speed,
				"elastic impacts retain the energy of the once-integrated motion");
			PairEvent[2] events = default;
			Check(world.PairEvents(events) == 2 && IsTransit(world, events[0], events[1], sensor, ball),
				"the ricochet discovers a sensor on the changed path and reports one transit");
		}

		{
			PhysicsWorld world = config.CreateWorld();
			defer delete world;
			world.AddBody(.(0.55f, 0.0f), isStatic: true).AddBoxShape(0.1f, 4.0f, restitution: 1.0f, friction: 0.0f);
			world.AddBody(.(0.0f, 0.55f), isStatic: true).AddBoxShape(4.0f, 0.1f, restitution: 1.0f, friction: 0.0f);
			Rigidbody ball = AddElasticBall(world, .Zero, .(60.0f, 60.0f));
			world.Step(Dt);
			world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
			Check(impacts == 2 && unresolved == 0 && !exhausted && Math.Abs(first - 0.41) < 0.001
				&& (ball.position - Vector2D(-0.18f, -0.18f)).Length < 0.001f
				&& (ball.velocity - Vector2D(-60.0f, -60.0f)).Length < 0.001f,
				scope $"simultaneous corner changes both velocity components: impacts={impacts} x={ball.position.x} y={ball.position.y}");
		}

		{
			PhysicsWorld world = config.CreateWorld();
			defer delete world;
			world.AddBody(.(1.0f, 0.0f), isStatic: true).AddBoxShape(0.1f, 4.0f, restitution: 0.0f, friction: 0.0f);
			Rigidbody a = world.AddBody(.Zero, mass: 1.0f);
			a.AddCircleShape(0.1f, restitution: 0.0f, friction: 0.0f);
			a.velocity = .(120.0f, 0.0f);
			world.SetContinuous(a.id, true);
			Rigidbody b = AddElasticBall(world, .(2.8f, 0.0f), .(-60.0f, 0.0f));
			world.Step(Dt);
			world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
			Check(impacts == 1 && unresolved == 0 && !exhausted && Math.Abs(a.position.x - 0.86f) < 0.001f
				&& a.velocity == .Zero && Math.Abs(b.position.x - 1.8f) < 0.001f && b.velocity.x == -60.0f,
				"an earlier wall impact invalidates the originally predicted moving pair");
		}

		{
			PhysicsWorld world = config.CreateWorld();
			defer delete world;
			Rigidbody a = AddElasticBall(world, .Zero, .(120.0f, 0.0f));
			Rigidbody b = AddElasticBall(world, .(0.7f, 0.0f), .Zero);
			Rigidbody c = AddElasticBall(world, .(1.4f, 0.0f), .Zero);
			world.SetContinuous(a.id, !config.fixedOnly);
			world.SetContinuous(b.id, true);
			world.Step(Dt);
			world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
			Check(impacts == 2 && unresolved == 0 && !exhausted && a.velocity == .Zero && b.velocity == .Zero
				&& Math.Abs(c.velocity.x - 120.0f) < 0.001f && Math.Abs(c.position.x - 2.38f) < 0.001f,
				scope $"a changed dynamic path creates a later equal-mass impact: impacts={impacts} x={c.position.x}");
		}
	}

	private static void TestMovingImpactResweep(CcdConfiguration config)
	{
		PhysicsWorld world = config.CreateWorld();
		defer delete world;
		Rigidbody platform = world.AddBody(.(0.0f, -1.0f));
		platform.AddBoxShape(4.0f, 0.5f, restitution: 1.0f, friction: 0.0f);
		platform.motion = .Kinematic;
		platform.SetKinematicTarget(.(0.0f, 0.6f), 0.0f);
		world.AddBody(.(0.0f, 1.55f), isStatic: true).AddBoxShape(4.0f, 0.1f, restitution: 0.0f, friction: 0.0f);
		Rigidbody ball = AddElasticBall(world, .Zero, .Zero);
		if (config.fixedOnly)
			world.SetContinuous(ball.id, true);
		ball.Sleep();
		Check(world.IsBodySleeping(ball.id), "the platform's partner starts asleep");
		world.Step(Dt);
		world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
		// After 0.66 m the platform launches the ball at 192 m/s. The
		// ceiling reverses it at 1.41 m with half that speed for the rest.
		Check(impacts == 2 && unresolved == 0 && !exhausted && Math.Abs(first - 0.66 / 1.6) < 0.001
			&& Math.Abs(ball.position.y - 1.175f) < 0.001f && Math.Abs(ball.velocity.y + 96.0f) < 0.001f
			&& platform.position.y == 0.6f && !world.IsBodySleeping(ball.id),
			scope $"moving platform wakes the ball and its new path hits the ceiling: impacts={impacts} y={ball.position.y}");
	}

	private static void TestSleepingPartner(CcdConfiguration config)
	{
		for (bool bullet in bool[2](false, true))
		{
			PhysicsWorld world = config.CreateWorld();
			defer delete world;
			Rigidbody shot = AddElasticBall(world, .Zero, .Zero);
			Rigidbody sleeper = AddElasticBall(world, .(1.0f, 0.0f), .Zero);
			shot.Sleep();
			sleeper.Sleep();
			world.SetContinuous(shot.id, bullet);
			world.Step(Dt);
			Check(world.IsBodySleeping(shot.id) && world.IsBodySleeping(sleeper.id),
				"a CCD flag edit preserves sleep");
			shot.velocity = .(120.0f, 0.0f);
			Check(!world.IsBodySleeping(shot.id) && world.IsBodySleeping(sleeper.id),
				"launch wakes only the projectile before the step");
			world.Step(Dt);
			world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
			Check(bullet ? impacts == 1 && !world.IsBodySleeping(sleeper.id)
				&& Math.Abs(sleeper.velocity.x - 120.0f) < 0.001f && Math.Abs(sleeper.position.x - 2.19f) < 0.001f
				: impacts == 0 && world.IsBodySleeping(sleeper.id) && sleeper.position.x == 1.0f,
				scope $"only an eligible swept impact wakes the target, bullet={bullet}, impacts={impacts}, x={sleeper.position.x}");
		}
	}

	private static void TestTinyStepReferences(CcdConfiguration config)
	{
		for (int scene < 3)
		{
			float[2] endpoint = default;
			float[2] velocity = default;
			double[2] firstImpact = .(double.NaN, double.NaN);
			for (int run < 2)
			{
				bool reference = run == 0;
				PhysicsWorld world = config.CreateWorld();
				defer delete world;
				Rigidbody ball;
				switch (scene)
				{
				case 0:
					world.AddBody(.(1.0f, 0.0f), isStatic: true).AddBoxShape(0.1f, 4.0f, restitution: 0.0f, friction: 0.0f);
					ball = world.AddBody(.Zero, mass: 1.0f);
					ball.AddCircleShape(0.1f, restitution: 0.0f, friction: 0.0f);
					ball.velocity = .(Speed, 0.0f);
				case 1:
					ball = AddElasticBall(world, .Zero, .(Speed, 0.0f));
					AddElasticBall(world, .(2.0f, 0.0f), .(-Speed, 0.0f));
					world.SetContinuous(ball.id, true);
				default:
					for (float side in float[2](-1.0f, 1.0f))
						world.AddBody(.(side * 0.55f, 0.0f), isStatic: true).AddBoxShape(0.1f, 4.0f, restitution: 1.0f, friction: 0.0f);
					ball = AddElasticBall(world, .Zero, .(120.0f, 0.0f));
				}
				int steps = reference ? ReferenceSteps : 1;
				float delta = Dt / steps;
				int impacts = 0;
				int unresolved = 0;
				bool exhausted = false;
				int velocityChanges = 0;
				for (int step < steps)
				{
					float before = ball.velocity.x;
					world.Step(delta);
					world.GetCcdDiagnostics(let applied, let stopped, let capped, let first);
					if (!reference && applied > 0)
						firstImpact[run] = first * Dt;
					impacts += applied;
					unresolved += stopped;
					exhausted |= capped;
					if (ball.velocity.x != before)
					{
						if (reference && velocityChanges == 0)
							firstImpact[run] = step * (double)delta;
						velocityChanges++;
					}
				}
				Check(unresolved == 0 && !exhausted && (reference ? impacts == 0 && velocityChanges == (scene == 2 ? 2 : 1)
					: impacts == (scene == 2 ? 2 : 1)), scope $"discrete reference and CCD impact counts, scene={scene}, reference={reference}: {impacts} CCD, {velocityChanges} velocity changes");
				endpoint[run] = ball.position.x;
				velocity[run] = ball.velocity.x;
			}
			// The frozen wall budget allows 15 mm of position error and 150 us
			// of first-impact error. Two elastic reversals can each shift the
			// endpoint by twice the 10 mm overlap, plus tiny-step sampling.
			float positionLimit = scene == 2 ? 0.04f + 4.0f * 120.0f * Dt / ReferenceSteps : 0.015f;
			float positionError = Math.Abs(endpoint[1] - endpoint[0]);
			double timeError = Math.Abs(firstImpact[1] - firstImpact[0]);
			float velocityError = Math.Abs(velocity[1] - velocity[0]);
			Check(positionError <= positionLimit && timeError <= 0.00015 && velocityError < 0.001f,
				scope $"tiny-step trajectory agreement, scene={scene}: dx={positionError}, dt={timeError}, dv={velocityError}");
			Console.WriteLine(scope $"CCD reference scene={scene}: x={endpoint[1]}, refX={endpoint[0]}, dx={positionError} m, dt={timeError} s, dv={velocityError} m/s");
		}
	}

	private static void TestGrazingSensor(CcdConfiguration config)
	{
		for (bool crosses in bool[2](false, true))
		{
			PhysicsWorld world = config.CreateWorld();
			defer delete world;
			Rigidbody sensor = world.AddBody(.(1.0f, crosses ? 0.199f : 0.201f), isStatic: true);
			world.SetShapeSensor(sensor.AddCircleShape(0.1f), true);
			Rigidbody ball = AddElasticBall(world, .Zero, .(120.0f, 0.0f));
			world.Step(Dt);
			PairEvent[2] events = default;
			int count = world.PairEvents(events);
			Check((crosses ? count == 2 && IsTransit(world, events[0], events[1], sensor, ball) : count == 0)
				&& Math.Abs(ball.position.x - 2.0f) < 0.00001f && ball.velocity.x == 120.0f,
				scope $"grazing sensor path: crosses={crosses}, events={count}, x={ball.position.x}");
			world.Step(Dt);
			Check(world.PairEvents(events) == 0, "a completed grazing transit leaves no carried event");
		}
	}

	private static void TestResidualMaterialsAndOverlap()
	{
		for (bool initiallyOverlapping in bool[2](false, true))
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			world.AddBody(.(1.0f, 0.0f), isStatic: true).AddBoxShape(0.1f, 4.0f, restitution: 0.0f, friction: 0.5f);
			Rigidbody body = world.AddBody(.(initiallyOverlapping ? 0.86f : 0.0f, 0.0f), mass: 1.0f);
			body.AddCircleShape(0.1f, restitution: 0.0f, friction: 0.5f);
			body.SetFreezeRotation(true);
			body.velocity = .(120.0f, 40.0f);
			world.Step(Dt);
			world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
			float expectedY = initiallyOverlapping ? 0.0f : 0.86f / 3.0f;
			Check(impacts == (initiallyOverlapping ? 0 : 1) && unresolved == 0 && !exhausted
				&& body.velocity.Length < 0.001f && Math.Abs(body.position.x - 0.86f) < 0.015f
				&& Math.Abs(body.position.y - expectedY) < 0.001f,
				scope $"Coulomb friction and initial contact ownership: overlap={initiallyOverlapping} impulses={impacts} y={body.position.y}");
		}
	}

	private static void TestRelativeMotionPolicy(CcdConfiguration config)
	{
		for (int flags < 4)
		{
			PhysicsWorld world = config.CreateWorld();
			defer delete world;
			Rigidbody a = AddShot(world, 0, .Zero, .(Speed, 0.0f));
			Rigidbody b = AddShot(world, 0, .(2.0f, 0.0f), .(-Speed, 0.0f));
			world.SetContinuous(a.id, (flags & 1) != 0);
			world.SetContinuous(b.id, (flags & 2) != 0);

			world.Step(Dt);
			// The gap closes at 200 m/s. Two 0.1 m radii touch after 9 ms,
			// then CCD permits 0.01 m of overlap across the pair.
			bool swept = flags != 0 && (!config.fixedOnly || flags != 3);
			float expected = swept ? 0.905f - 0.6f * (Speed * Dt - 0.905f) : Speed * Dt;
			Check(Math.Abs(a.position.x - expected) < 0.001f && Math.Abs(b.position.x - (2.0f - expected)) < 0.001f,
				scope $"relative CCD config.fixedOnly={config.fixedOnly} flags={flags}: x={a.position.x}, {b.position.x}");
			float expectedVelocity = swept ? -0.6f * Speed : Speed;
			Check(Math.Abs(a.velocity.x - expectedVelocity) < 0.001f && Math.Abs(b.velocity.x + expectedVelocity) < 0.001f,
				"eligible equal-mass impacts exchange momentum with the configured restitution");
		}
	}

	private static void TestPrescribedMotionAndTeleport(CcdConfiguration config)
	{
		for (BodyMotion motion in BodyMotion[2](.Dynamic, .Kinematic))
		{
			PhysicsWorld world = config.CreateWorld();
			defer delete world;
			world.AddBody(.(1.0f, 0.0f), isStatic: true).AddBoxShape(0.1f, 4.0f);
			Rigidbody driven = AddShot(world, 0, .Zero, .Zero);
			world.SetContinuous(driven.id, true);
			if (motion == .Kinematic)
			{
				world.SetMotion(driven.id, .Kinematic);
				driven.SetKinematicTarget(.(2.0f, 0.0f), 4.0f);
			}
			else
				driven.SetStepTarget(.(2.0f, 0.0f), 4.0f);

			world.Step(Dt);
			Check(driven.position.x == 2.0f && driven.rotation == 4.0f,
				scope $"{motion} prescribed origin pose across static wall");
			Check(Math.Abs(driven.velocity.x - 120.0f) < 0.001f && Math.Abs(driven.angularVelocity - 240.0f) < 0.001f,
				scope $"{motion} target uses the supplied angular displacement above pi");
		}

		for (bool teleport in bool[2](false, true))
		{
			PhysicsWorld world = config.CreateWorld();
			defer delete world;
			Rigidbody wall = world.AddBody(.(1.0f, 0.0f));
			wall.AddBoxShape(0.1f, 4.0f);
			world.SetMotion(wall.id, .Kinematic);
			Rigidbody ball = AddShot(world, 0, .Zero, .Zero);
			if (config.fixedOnly)
				world.SetContinuous(ball.id, true);
			if (teleport)
				world.SetPose(wall.id, .(-1.0f, 0.0f), 0.0f);
			else
				wall.SetKinematicTarget(.(-1.0f, 0.0f), 0.0f);

			world.Step(Dt);
			// Impact occurs after 0.86 m of target travel. The ball leaves at
			// -(1 + 0.55) times the wall speed for the remaining 1.14 m.
			float expected = teleport ? 0.0f : -1.14f * 1.55f;
			Check(wall.position.x == -1.0f && Math.Abs(ball.position.x - expected) < 0.001f,
				scope $"kinematic wall teleport={teleport}: ball x={ball.position.x}");
		}
	}

	private static void SetTarget(Rigidbody body, BodyMotion motion, Vector2D position, float turn)
	{
		if (motion == .Kinematic)
			body.SetKinematicTarget(position, turn);
		else
			body.SetStepTarget(position, turn);
	}

	private static void TestTargetAgainstBullet(CcdConfiguration config)
	{
		for (BodyMotion motion in BodyMotion[2](.Dynamic, .Kinematic))
		{
			for (int flags < 4)
			{
				PhysicsWorld world = config.CreateWorld();
				defer delete world;
				Rigidbody target = AddShot(world, 0, .Zero, .Zero);
				target.motion = motion;
				Rigidbody shot = AddShot(world, 0, .(2.0f, 0.0f), .(-120.0f, 0.0f));
				world.SetContinuous(target.id, (flags & 1) != 0);
				world.SetContinuous(shot.id, (flags & 2) != 0);
				SetTarget(target, motion, .(2.0f, 0.0f), 0.0f);
				world.Step(Dt);

				// The 4 m of relative travel reaches 1 cm of overlap after 1.81 m.
				// A prescribed obstacle is immovable to impulses. Restitution
				// 0.6 gives the shot +264 m/s in the world frame.
				bool cut = motion == .Kinematic ? !config.fixedOnly || (flags & 2) != 0
					: flags != 0 && (!config.fixedOnly || flags != 3);
				float expected = cut ? 1.095f + 1.095f * 264.0f / 120.0f : 0.0f;
				Check(Math.Abs(shot.position.x - expected) < 0.001f && Math.Abs(shot.velocity.x - (cut ? 264.0f : -120.0f)) < 0.001f,
					scope $"target versus shot {motion}, config.fixedOnly={config.fixedOnly}, flags={flags}: x={shot.position.x}");
				Check(target.position.x == 2.0f && Math.Abs(target.velocity.x - 120.0f) < 0.001f,
					"target against a free dynamic reaches its prescribed pose with derived velocity");
			}
		}
	}

	private static void TestRisingPlatformTarget(CcdConfiguration config)
	{
		for (bool bullet in bool[2](false, true))
		{
			PhysicsWorld world = config.CreateWorld();
			defer delete world;
			Rigidbody platform = world.AddBody(.(0.0f, -1.0f));
			platform.AddBoxShape(4.0f, 0.5f);
			platform.motion = .Kinematic;
			platform.SetKinematicTarget(.(0.0f, 1.0f), 0.0f);
			Rigidbody ball = AddShot(world, 0, .Zero, .Zero);
			world.SetContinuous(ball.id, bullet);
			world.Step(Dt);

			// The platform uses 0.66 m to reach the ball. With restitution
			// 0.55 the ball moves at 186 m/s during the remaining travel.
			bool swept = !config.fixedOnly || bullet;
			float expected = swept ? 1.34f * 1.55f : 0.0f;
			Check(platform.position.y == 1.0f && Math.Abs(ball.position.y - expected) < 0.001f
				&& Math.Abs(ball.velocity.y - (swept ? 186.0f : 0.0f)) < 0.001f && Math.Abs(platform.velocity.y - 120.0f) < 0.001f,
				scope $"rising platform target, config.fixedOnly={config.fixedOnly}, bullet={bullet}: ball y={ball.position.y}");
		}
	}

	private static bool IsTransit(PhysicsWorld world, PairEvent enter, PairEvent leave, Rigidbody a, Rigidbody b)
	{
		uint32 tokenA = world.GetBodyToken(a.id);
		uint32 tokenB = world.GetBodyToken(b.id);
		return enter.isSensor && leave.isSensor && enter.started && !leave.started && !enter.removed && !leave.removed
			&& enter.bodyA == tokenA && leave.bodyA == tokenA && enter.bodyB == tokenB && leave.bodyB == tokenB
			&& !world.PairTouching(tokenA, tokenB, true);
	}

	private static void TestTargetSensorTransits(CcdConfiguration config)
	{
		for (BodyMotion motion in BodyMotion[2](.Dynamic, .Kinematic))
		{
			PhysicsWorld world = config.CreateWorld();
			defer delete world;
			Rigidbody farther = world.AddBody(.(1.5f, 0.0f), isStatic: true);
			Rigidbody nearer = world.AddBody(.(0.5f, 0.0f), isStatic: true);
			for (Rigidbody sensor in Rigidbody[2](farther, nearer))
				world.SetShapeSensor(sensor.AddBoxShape(0.1f, 1.0f), true);
			Rigidbody target = AddShot(world, 0, .Zero, .Zero);
			target.motion = motion;
			SetTarget(target, motion, .(2.0f, 0.0f), 0.0f);
			world.Step(Dt);
			PairEvent[4] events = default;
			Check(world.PairEvents(events) == 4 && IsTransit(world, events[0], events[1], farther, target)
				&& IsTransit(world, events[2], events[3], nearer, target),
				scope $"{motion} target passes through static sensors in pair order");

			PhysicsWorld rotating = config.CreateWorld();
			defer delete rotating;
			Rigidbody rotor = rotating.AddBody(.Zero);
			rotor.AddCircleShape(0.1f, offset: .(1.5f, 0.0f));
			rotor.motion = motion;
			Rigidbody point = rotating.AddBody(.(0.0f, 1.5f), isStatic: true);
			rotating.SetShapeSensor(point.AddCircleShape(0.1f), true);
			float turn = 2.0f * Math.PI_f;
			SetTarget(rotor, motion, .Zero, turn);
			rotating.Step(Dt);
			Check(rotating.PairEvents(events) == 2 && IsTransit(rotating, events[0], events[1], rotor, point)
				&& rotor.position == .Zero && rotor.rotation == turn && Math.Abs(rotor.angularVelocity - turn / Dt) < 0.001f,
				scope $"{motion} off-center full turn about the origin reports one angular sensor transit");
		}

		for (BodyMotion first in BodyMotion[2](.Dynamic, .Kinematic))
		{
			for (BodyMotion second in BodyMotion[2](.Dynamic, .Kinematic))
			{
				for (int flags < 4)
				{
					PhysicsWorld world = config.CreateWorld();
					defer delete world;
					Rigidbody a = AddShot(world, 0, .Zero, .Zero);
					Rigidbody b = AddShot(world, 0, .(2.0f, 0.0f), .Zero);
					a.motion = first;
					b.motion = second;
					world.SetShapeSensor(a.AddCircleShape(0.1f), true);
					world.SetContinuous(a.id, (flags & 1) != 0);
					world.SetContinuous(b.id, (flags & 2) != 0);
					SetTarget(a, first, .(2.0f, 0.0f), 0.0f);
					SetTarget(b, second, .Zero, 0.0f);
					world.Step(Dt);
					PairEvent[2] events = default;
					int bullets = ((first == .Dynamic && (flags & 1) != 0) ? 1 : 0)
						+ ((second == .Dynamic && (flags & 2) != 0) ? 1 : 0);
					bool transit = config.fixedOnly ? bullets == 1 : first == .Kinematic || second == .Kinematic || bullets > 0;
					int count = world.PairEvents(events);
					Check(transit ? count == 2 && IsTransit(world, events[0], events[1], a, b) : count == 0,
						scope $"crossing targets {first}/{second}, config.fixedOnly={config.fixedOnly}, flags={flags}: events={count}");
					Check(a.position.x == 2.0f && b.position == .Zero && Math.Abs(a.velocity.x - 120.0f) < 0.001f
						&& Math.Abs(b.velocity.x + 120.0f) < 0.001f, "crossing solid targets keep both poses and velocities");
				}
			}
		}
	}

	private static void TestTargetSensorCutoff(CcdConfiguration config)
	{
		for (bool wall in bool[2](false, true))
		{
			PhysicsWorld world = config.CreateWorld();
			defer delete world;
			Rigidbody target = world.AddBody(.(2.0f, 0.0f));
			world.SetShapeSensor(target.AddCircleShape(0.1f), true);
			target.motion = .Kinematic;
			target.SetKinematicTarget(.(1.4f, 0.0f), 0.0f);
			Rigidbody shot = world.AddBody(.Zero, mass: 1.0f);
			shot.AddCircleShape(0.1f, restitution: 0.0f);
			if (config.fixedOnly)
				world.SetContinuous(shot.id, true);
			shot.velocity = .(120.0f, 0.0f);
			if (wall)
				world.AddBody(.(1.0f, 0.0f), isStatic: true).AddBoxShape(0.1f, 4.0f, restitution: 0.0f);
			world.Step(Dt);
			PairEvent[2] events = default;
			int count = world.PairEvents(events);
			Check(wall ? count == 0 && Math.Abs(shot.position.x - 0.86f) < 0.001f
				: count == 2 && IsTransit(world, events[0], events[1], target, shot),
				scope $"moving target sensor transit respects the free body's cutoff, wall={wall}");
		}
	}

	private static void TestTargetCommands()
	{
		uint64[4] expected = default;
		for (int config < 4)
		{
			bool singleWorker = (config % 2) == 0;
			PhysicsWorld world = NewWorld(singleWorker ? 0 : 4);
			defer delete world;
			world.broadphaseKind = config < 2 ? .SAP : .Tree;
			SolverSettings settings = world.solverSettings;
			settings.subSteps = 4;
			Check(world.SetSolverSettings(settings), "four-substep target profile accepted");
			Rigidbody sensor = world.AddBody(.(-1.5f, 0.0f), isStatic: true);
			world.SetShapeSensor(sensor.AddBoxShape(0.1f, 1.0f), true);
			Rigidbody target = AddShot(world, 0, .(-2.0f, 0.0f), .Zero);
			target.motion = .Kinematic;
			PhysicsCommand[6] commands = .(
				PhysicsCommand.SetKinematicTarget(target.id, .(2.0f, 0.0f), 0.0f, 1, 1),
				PhysicsCommand.SetKinematicTarget(target.id, .Zero, 0.0f, 1, 2, ticks: 2),
				PhysicsCommand.SetMotion(target.id, .Static, 2, 1),
				PhysicsCommand.SetMotion(target.id, .Kinematic, 3, 1),
				PhysicsCommand.SetKinematicTarget(target.id, .(2.0f, 0.0f), 0.0f, 3, 2),
				PhysicsCommand.SetPose(target.id, .(-2.0f, 0.0f), 0.0f, 3, 3));
			for (int i < commands.Count)
				world.QueueCommand(commands[singleWorker ? i : commands.Count - 1 - i]);

			PairEvent[2] events = default;
			uint64[4] hashes = default;
			world.Step(Dt);
			hashes[0] = world.ComputeStateHash();
			Check(target.position.x == -2.0f && world.PairEvents(events) == 0, "future targets wait for their tick");
			world.Step(Dt);
			hashes[1] = world.ComputeStateHash();
			Check(Math.Abs(target.position.x + 1.0f) < 0.00001f && Math.Abs(target.velocity.x - 60.0f) < 0.001f
				&& world.PairEvents(events) == 2 && IsTransit(world, events[0], events[1], sensor, target),
				"same-tick replacement determines the first tick of a multi-tick sweep");
			world.Step(Dt);
			hashes[2] = world.ComputeStateHash();
			Check(Math.Abs(target.position.x + 1.0f) < 0.00001f && target.velocity == .Zero && world.PairEvents(events) == 0,
				"changing motion cancels the remaining target");
			world.Step(Dt);
			hashes[3] = world.ComputeStateHash();
			Check(target.position.x == -2.0f && target.velocity == .Zero && world.PairEvents(events) == 0,
				"queued teleport replaces the standing target and emits no sensor transit");
			if (config == 0)
				expected = hashes;
			else
				for (int tick < hashes.Count)
					Check(hashes[tick] == expected[tick], "target commands match across enqueue orders, broadphases and workers");
		}
	}

	private static void TestCompoundClipping(CcdConfiguration config)
	{
		PhysicsWorld world = config.CreateWorld();
		defer delete world;
		world.AddBody(.(1.0f, 0.0f), isStatic: true).AddBoxShape(0.1f, 4.0f);
		Rigidbody body = world.AddBody(.(-2.0f, 0.0f), mass: 1.0f);
		body.AddCircleShape(0.1f, offset: .(2.0f, -0.25f));
		body.AddCircleShape(0.1f, offset: .(2.0f, 0.25f));
		world.SetAngularDamping(body.id, 0.0f);
		body.velocity = .(Speed, 0.0f);
		body.angularVelocity = 2.0f * Math.PI_f / Dt;

		world.Step(Dt);
		// The rightmost moving child touches when x + 0.25 |sin(theta)| = 0.85.
		// This support moves monotonically because 100*dt exceeds 0.25*2*pi.
		float lo = 0.0f;
		float hi = 1.0f;
		for (int i = 0; i < 24; i++)
		{
			float t = (lo + hi) * 0.5f;
			if (Speed * Dt * t + 0.25f * Math.Abs(Math.Sin(2.0f * Math.PI_f * t)) < 0.85f)
				lo = t;
			else
				hi = t;
		}
		// The angular cut permits at most 7.5 mm of relative point travel
		// beyond contact at the bounded point speed of the child.
		float cut = hi + 0.0075f / (Speed * Dt + 0.25f * 2.0f * Math.PI_f);
		float turn = 2.0f * Math.PI_f * cut;
		world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
		float firstTurn = 2.0f * Math.PI_f * (float)first;
		Check(impacts > 0 && Math.Abs(firstTurn - turn) < 0.005f && firstTurn > Math.PI_f,
			scope $"compound TOI uses the COM chord and keeps the unwrapped turn: {firstTurn}");
	}

	private static void TestSweptSensorOrderAndCutoff(CcdConfiguration config)
	{
		PhysicsWorld world = config.CreateWorld();
		defer delete world;
		Rigidbody farther = world.AddBody(.(0.5f, 0.0f), isStatic: true);
		Rigidbody nearer = world.AddBody(.(0.25f, 0.0f), isStatic: true);
		Rigidbody beyondWall = world.AddBody(.(1.4f, 0.0f), isStatic: true);
		for (Rigidbody sensor in Rigidbody[3](farther, nearer, beyondWall))
			world.SetShapeSensor(sensor.AddBoxShape(0.1f, 4.0f), true);
		world.AddBody(.(1.0f, 0.0f), isStatic: true).AddBoxShape(0.1f, 4.0f, restitution: 0.0f);
		Rigidbody ball = world.AddBody(.Zero, mass: 1.0f);
		ball.AddCircleShape(0.1f, restitution: 0.0f);
		ball.velocity = .(Speed, 0.0f);

		world.Step(Dt);
		Check(Math.Abs(ball.position.x - 0.86f) < 0.001f, "sensors leave the solid wall's travel cutoff intact");
		PairEvent[4] events = default;
		int count = world.PairEvents(events);
		Check(count == 4, scope $"two transit pairs and no events behind the wall: {count}");
		uint32 ballToken = world.GetBodyToken(ball.id);
		for (int i < 2)
		{
			uint32 sensor = world.GetBodyToken(i == 0 ? farther.id : nearer.id);
			PairEvent enter = events[2 * i];
			PairEvent leave = events[2 * i + 1];
			Check(enter.isSensor && leave.isSensor && enter.started && !leave.started && !enter.removed && !leave.removed
				&& enter.bodyA == sensor && leave.bodyA == sensor && enter.bodyB == ballToken && leave.bodyB == ballToken
				&& !world.PairTouching(sensor, ballToken, true), "transit start and stop are adjacent in pair order");
		}
		world.Step(Dt);
		count = world.PairEvents(events);
		bool repeated = false;
		for (int i < Math.Min(count, events.Count))
			repeated |= events[i].isSensor;
		Check(count <= events.Count && !repeated, "finished transits do not reappear on the following tick");
	}

	private static void TestOneSidedTravel(CcdConfiguration config)
	{
		for (bool chain in bool[2](false, true))
		{
			for (bool fromFront in bool[2](false, true))
			{
				PhysicsWorld world = config.CreateWorld();
				defer delete world;
				Rigidbody wall = world.AddBody(.(1.0f, 0.0f), isStatic: true);
				if (chain)
				{
					Vector2D[3] links = .(.(0.0f, -3.0f), .(0.0f, 1.0f), .(0.0f, 3.0f));
					wall.AddChainShape(.(&links[0], 3), isTwoSided: false);
				}
				else
					wall.AddSegmentShape(.(0.0f, -3.0f), .(0.0f, 3.0f));
				Rigidbody ball = AddShot(world, 0, .(fromFront ? 0.0f : 2.0f, 0.0f), .(fromFront ? Speed : -Speed, 0.0f));

				world.Step(Dt);
				float expected = fromFront ? 0.91f - 0.55f * (Speed * Dt - 0.91f) : 2.0f - Speed * Dt;
				Check(Math.Abs(ball.position.x - expected) < 0.001f,
					scope $"one-sided travel chain={chain} fromFront={fromFront}: x={ball.position.x}");
			}
		}
	}

	private static void TestFlag()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		Rigidbody body = AddShot(world, 0, .Zero, .Zero);
		Check(!world.IsContinuous(body.id), "off by default");
		Check(world.SetContinuous(body.id, true) && world.IsContinuous(body.id), "set");
		BodyStatus2D status;
		Check(world.TryGetBodyStatus(body.id, out status) && status.HasFlag(.Continuous), "status bit");
		body.SetFreezeRotation(true);
		world.SetMotion(body.id, .Kinematic);
		world.SetMotion(body.id, .Dynamic);
		world.Step(Dt);
		Check(world.IsContinuous(body.id), "survives motion and freeze-rotation changes");
		Check(world.SetContinuous(body.id, false) && !world.IsContinuous(body.id), "clear");
		world.DestroyBody(body.id);
		world.Step(Dt);
		Check(!world.SetContinuous(body.id, true) && !world.IsContinuous(body.id), "stale handle");
	}

	// Fast mixed bodies in a closed arena of thin walls.
	private static uint64 ArenaHash(int32 workers, BroadphaseKind broadphaseKind, ref int escaped)
	{
		PhysicsWorld world = NewWorld(workers);
		defer delete world;
		world.broadphaseKind = broadphaseKind;
		world.gravity = .(0.0f, -10.0f);
		world.AddBody(.(0.0f, -8.0f), isStatic: true).AddBoxShape(16.1f, 0.1f);
		world.AddBody(.(0.0f, 8.0f), isStatic: true).AddBoxShape(16.1f, 0.1f);
		world.AddBody(.(-8.0f, 0.0f), isStatic: true).AddBoxShape(0.1f, 16.1f);
		world.AddBody(.(8.0f, 0.0f), isStatic: true).AddBoxShape(0.1f, 16.1f);

		Rigidbody[80] bodies = default;
		for (int i = 0; i < bodies.Count; i++)
		{
			Vector2D position = .((i % 10) * 1.2f - 5.4f, (i / 10) * 1.2f - 4.2f);
			Vector2D velocity = .(((i * 37) % 11 - 5) * 20.0f, ((i * 53) % 13 - 6) * 16.0f);
			bodies[i] = AddShot(world, i % 4, position, velocity);
			world.SetContinuous(bodies[i].id, i % 3 == 0);
		}

		uint64 hash = 14695981039346656037UL;
		for (int tick = 0; tick < 600; tick++)
		{
			world.Step(Dt);
			hash = (hash ^ world.ComputeStateHash()) * 1099511628211UL;
		}

		escaped = 0;
		for (Rigidbody body in bodies)
		{
			if (!(Math.Abs(body.position.x) < 8.0f && Math.Abs(body.position.y) < 8.0f))
				escaped++;
		}
		return hash;
	}

	private static void TestParity()
	{
		int escapedSingle = 0;
		int escapedMulti = 0;
		int escapedTree = 0;
		uint64 single = ArenaHash(0, .SAP, ref escapedSingle);
		Check(single == ArenaHash(4, .SAP, ref escapedMulti), "ST/MT hashes equal over 600 ticks");
		Check(single == ArenaHash(4, .Tree, ref escapedTree), "SAP/Tree hashes equal over 600 ticks");
		Check(escapedSingle + escapedMulti + escapedTree == 0, scope $"nothing leaves the arena ({escapedSingle} escaped)");
	}
}
