using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Collision;
using Stampede2D.Colliders;
using Stampede2D.Globals;

namespace Example;

// Headless checks for the warm-started sequential impulse solver, the NGS
// position solver and the contact/sensor event buffers. Run with
// `Example --test-solver-stack`; no window is created.
//
// The suite verifies that a 10-box vertical stack stays put for 600 ticks under
// gravity, that the warm-start cache makes a mid-run snapshot restore reproduce
// the uninterrupted run bit for bit, that a sensor reports overlaps without
// deflecting anything, and that a steady-state Step() never grows a reusable
// buffer (the zero-allocation contract).
public static class SolverStackTests
{
	private static int checks;
	private static int failures;

	const int StackBoxCount = 10;
	const int StackTicks = 600;
	const float StackBoxSize = 0.5f;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestStackStability();
		TestWarmStartRestore();
		TestSensorDoesNotDeflect();
		TestContactEvents();
		TestSteadyStateAllocationFree();
		TestRollingResistanceAndImpact();
		TestWorldBoundsTopplesAndSettles();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// A 10-box tower on a static floor. Every tick wakes all boxes so sleeping
	// cannot mask solver instability; the tower must stay upright, keep its
	// height, stay out of the floor, and stop jittering once settled.
	private static void TestStackStability()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.Zero, 1.0f, true, 0.0f);
		floor.SetBoxShape(16.0f, 1.0f, 0.0f, 0.6f);

		List<Rigidbody> stack = scope .();
		BuildStack(world, stack);

		// Tower top at rest: 0.5 m floor surface + StackBoxCount boxes of 0.5 m,
		// minus the small per-contact slop penetration.
		float expectedTopY = 0.5f + StackBoxSize * (float)StackBoxCount - 0.25f;
		bool ordered = true;

		List<Vector2D> previous = scope .();
		for (int i = 0; i < stack.Count; i++)
			previous.Add(stack[i].position);

		float maxDriftX = 0.0f;
		float maxSettledMovement = 0.0f;
		float maxFinalSpeed = 0.0f;
		float lowestBottomY = 1000.0f;
		bool finite = true;

		for (int tick = 0; tick < StackTicks; tick++)
		{
			for (int i = 0; i < stack.Count; i++)
				world.WakeBody(stack[i].id);

			world.Step(PhysicsSettings.DeltaTime);

			for (int i = 0; i < stack.Count; i++)
			{
				Vector2D position = stack[i].position;
				Vector2D velocity = stack[i].velocity;

				if (position.x.IsNaN || position.y.IsNaN || velocity.x.IsNaN || velocity.y.IsNaN)
					finite = false;

				maxDriftX = Math.Max(maxDriftX, Math.Abs(position.x));
				if (tick >= StackTicks - 100)
					maxSettledMovement = Math.Max(maxSettledMovement, (position - previous[i]).Length);

				previous[i] = position;
			}

			lowestBottomY = Math.Min(lowestBottomY, stack[0].position.y);
			if (tick == StackTicks - 1)
			{
				for (int i = 0; i < stack.Count; i++)
					maxFinalSpeed = Math.Max(maxFinalSpeed, stack[i].velocity.Length);
			}
		}

		Check(finite, "stack positions and velocities stay finite for 600 ticks");
		Check(maxDriftX < 0.05f, scope $"stack does not slide or topple (max |x| drift {maxDriftX})");
		Check(stack[0].position.y > 0.5f + StackBoxSize * 0.5f - 0.03f,
			scope $"bottom box does not sink into the floor (y {stack[0].position.y})");
		Check(lowestBottomY > 0.5f + StackBoxSize * 0.5f - 0.06f,
			scope $"bottom box never sinks more than 6 cm (lowest y {lowestBottomY})");
		for (int i = 1; i < stack.Count; i++)
		{
			if (stack[i].position.y <= stack[i - 1].position.y)
				ordered = false;
		}

		Check(ordered, "stack boxes stay in their original order");
		Check(Math.Abs(stack[StackBoxCount - 1].position.y - expectedTopY) < 0.1f,
			scope $"top box keeps the stack height (y {stack[StackBoxCount - 1].position.y}, expected {expectedTopY})");
		Check(maxFinalSpeed < 0.05f, scope $"stack is at rest after 600 ticks (max speed {maxFinalSpeed})");
		Check(maxSettledMovement < 0.01f, scope $"stack does not jitter in the last 100 ticks (max movement {maxSettledMovement})");
		Check(world.GetSleepingBodyCount() == 0, "forced wakes keep all stack bodies awake during the stability run");
	}

	// Snapshot restore must reproduce the uninterrupted run bit for bit, which is
	// only possible if the warm-start cache is part of the restored state.
	private static void TestWarmStartRestore()
	{
		PhysicsWorld worldA = scope .();
		PhysicsWorld worldB = scope .();
		worldA.useWorldBounds = false;
		worldB.useWorldBounds = false;

		Rigidbody floorA = worldA.AddBody(.Zero, 1.0f, true, 0.0f);
		floorA.SetBoxShape(16.0f, 1.0f, 0.0f, 0.6f);
		Rigidbody floorB = worldB.AddBody(.Zero, 1.0f, true, 0.0f);
		floorB.SetBoxShape(16.0f, 1.0f, 0.0f, 0.6f);

		List<Rigidbody> stackA = scope .();
		List<Rigidbody> stackB = scope .();
		BuildStack(worldA, stackA);
		BuildStack(worldB, stackB);

		for (int tick = 0; tick < 200; tick++)
		{
			WakeStack(worldA, stackA);
			WakeStack(worldB, stackB);
			worldA.Step(PhysicsSettings.DeltaTime);
			worldB.Step(PhysicsSettings.DeltaTime);
		}

		Check(worldA.ComputeStateHash() == worldB.ComputeStateHash(),
			"identical stacks with warm-started contacts hash equally after 200 ticks");

		int constraintCount = worldA.GetSolverConstraintCount();
		int warmStartedCount = worldA.GetWarmStartedConstraintCount();
		Check(constraintCount > 0, scope $"settled stack builds contact constraints ({constraintCount})");
		Check(warmStartedCount == constraintCount,
			scope $"every settled constraint is warm started ({warmStartedCount}/{constraintCount})");

		worldA.SaveSnapshot();
		uint64 savedHash = worldA.ComputeStateHash();
		List<WarmStartImpulse> savedImpulses = scope .();
		for (int i = 0; i < worldA.warmStartImpulses.Count; i++)
			savedImpulses.Add(worldA.warmStartImpulses[i]);
		int cachedBefore = worldA.GetManifoldCacheCount();
		Check(cachedBefore > 0, scope $"warm-start cache holds contacts ({cachedBefore} manifolds)");

		int nonZeroImpulses = 0;
		for (int i = 0; i < worldA.warmStartImpulses.Count; i++)
		{
			if (worldA.warmStartImpulses[i].normalImpulse > 0.0f)
				nonZeroImpulses++;
		}
		Check(nonZeroImpulses > 0, scope $"cached normal impulses are non-zero ({nonZeroImpulses})");

		// Forward reference: keep worldA running and record where it was 30 ticks
		// after the snapshot.
		for (int tick = 0; tick < 30; tick++)
		{
			WakeStack(worldA, stackA);
			WakeStack(worldB, stackB);
			worldA.Step(PhysicsSettings.DeltaTime);
			worldB.Step(PhysicsSettings.DeltaTime);
		}

		uint64 expectedHash = worldB.ComputeStateHash();
		Check(worldA.ComputeStateHash() == expectedHash,
			"both stacks stay identical for 30 ticks after the snapshot");

		Check(worldA.RestoreSnapshot(), "snapshot restore succeeds on the stacked world");
		Check(worldA.ComputeStateHash() == savedHash, "restore reproduces the saved state hash");
		bool impulsesEqual = worldA.warmStartImpulses.Count == savedImpulses.Count;
		if (impulsesEqual)
		{
			for (int i = 0; i < savedImpulses.Count; i++)
			{
				WarmStartImpulse a = worldA.warmStartImpulses[i];
				WarmStartImpulse b = savedImpulses[i];
				if (a.pairKey != b.pairKey || a.subKey != b.subKey || a.featureId != b.featureId
					|| a.normalImpulse != b.normalImpulse || a.tangentImpulse != b.tangentImpulse
					|| a.position.x != b.position.x || a.position.y != b.position.y)
				{
					impulsesEqual = false;
				}
			}
		}
		Check(impulsesEqual, "restore reproduces every warm-start impulse");
		Check(worldA.GetManifoldCacheCount() == cachedBefore, "restore rebuilds the warm-start cache");

		// Re-simulate the restored world and compare against the uninterrupted
		// reference. This only matches when the warm-start cache round-trips.
		for (int tick = 0; tick < 30; tick++)
		{
			WakeStack(worldA, stackA);
			worldA.Step(PhysicsSettings.DeltaTime);
		}

		Check(worldA.ComputeStateHash() == expectedHash,
			"restored world re-simulates bit-identically to the uninterrupted world");
	}

	// A static sensor slab in the fall path must produce SensorEvents but leave a
	// falling circle's trajectory bit-identical to a control world without it.
	private static void TestSensorDoesNotDeflect()
	{
		PhysicsWorld control = scope .();
		PhysicsWorld sensorWorld = scope .();
		control.useWorldBounds = false;
		sensorWorld.useWorldBounds = false;

		Rigidbody floorA = control.AddBody(.Zero, 1.0f, true, 0.0f);
		floorA.SetBoxShape(16.0f, 1.0f, 0.0f, 0.5f);
		Rigidbody floorB = sensorWorld.AddBody(.Zero, 1.0f, true, 0.0f);
		floorB.SetBoxShape(16.0f, 1.0f, 0.0f, 0.5f);

		Rigidbody controlBall = control.AddBody(.(0.0f, 4.0f), 1.0f, false, 1.0f);
		controlBall.SetCircleShape(0.25f, 0.0f, 0.4f);
		Rigidbody sensorBall = sensorWorld.AddBody(.(0.0f, 4.0f), 1.0f, false, 1.0f);
		sensorBall.SetCircleShape(0.25f, 0.0f, 0.4f);

		Rigidbody sensor = sensorWorld.AddBody(.(0.0f, 2.5f), 1.0f, true, 0.0f);
		ShapeId sensorShape = sensor.AddBoxShape(4.0f, 0.4f, 0.0f, 0.4f);
		Check(sensorWorld.SetShapeSensor(sensorShape, true), "sensor flag can be applied to a shape");
		Check(sensorWorld.IsShapeSensor(sensorShape), "sensor flag reads back");

		bool identical = true;
		bool sawSensorEvent = false;
		bool sensorEventWellFormed = true;
		bool sensorPairInContactEvents = false;
		bool passedThrough = false;

		for (int tick = 0; tick < 150; tick++)
		{
			control.Step(PhysicsSettings.DeltaTime);
			sensorWorld.Step(PhysicsSettings.DeltaTime);

			Vector2D controlPosition = controlBall.position;
			Vector2D sensorPosition = sensorBall.position;
			if (controlPosition.x != sensorPosition.x || controlPosition.y != sensorPosition.y)
				identical = false;

			if (sensorBall.position.y < 2.1f)
				passedThrough = true;

			for (int i = 0; i < sensorWorld.GetSensorEventCount(); i++)
			{
				SensorEvent sensorEvent;
				if (!sensorWorld.TryGetSensorEvent(i, out sensorEvent))
					continue;

				sawSensorEvent = true;
				if (sensorEvent.sensorBody != sensor.id || sensorEvent.otherBody != sensorBall.id)
					sensorEventWellFormed = false;
			}

			for (int i = 0; i < sensorWorld.GetContactEventCount(); i++)
			{
				ContactEvent contactEvent;
				if (!sensorWorld.TryGetContactEvent(i, out contactEvent))
					continue;

				if ((contactEvent.bodyA == sensor.id && contactEvent.bodyB == sensorBall.id)
					|| (contactEvent.bodyA == sensorBall.id && contactEvent.bodyB == sensor.id))
				{
					sensorPairInContactEvents = true;
				}
			}
		}

		Check(identical, "sensor does not change the falling body's trajectory");
		Check(sawSensorEvent, "sensor overlap emits SensorEvents");
		Check(sensorEventWellFormed, "SensorEvent names the sensor and the other body");
		Check(!sensorPairInContactEvents, "sensor pairs are kept out of the solid ContactEvent buffer");
		Check(passedThrough, "falling body passes through the sensor zone");
		Check(Math.Abs(sensorBall.position.y - controlBall.position.y) < 0.0001f,
			"sensor and control balls settle at the same height");
		Check(sensorWorld.GetSensorEventCount() == 0, "sensor events are cleared once the overlap ends");

		sensorWorld.SaveSnapshot();
		Check(sensorWorld.RestoreSnapshot(), "sensor world snapshot restore succeeds");
		Check(sensorWorld.IsShapeSensor(sensorShape), "sensor flag round-trips through a snapshot");
	}

	private static void TestContactEvents()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.Zero, 1.0f, true, 0.0f);
		floor.SetBoxShape(16.0f, 1.0f, 0.0f, 0.5f);

		Rigidbody body = world.AddBody(.(0.0f, 0.8f), 1.0f, false, 1.0f);
		body.SetBoxShape(0.5f, 0.5f, 0.0f, 0.5f);

		bool sawContact = false;
		bool wellFormed = true;

		for (int tick = 0; tick < 30; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);

			for (int i = 0; i < world.GetContactEventCount(); i++)
			{
				ContactEvent contactEvent;
				if (!world.TryGetContactEvent(i, out contactEvent))
					continue;

				sawContact = true;
				if (contactEvent.pointCount <= 0 || contactEvent.pointCount > ContactManifold.MaxPoints)
					wellFormed = false;
				if (contactEvent.penetration.IsNaN || contactEvent.point.x.IsNaN || contactEvent.point.y.IsNaN)
					wellFormed = false;
				if (contactEvent.normal.x.IsNaN || contactEvent.normal.y.IsNaN)
					wellFormed = false;
				if ((contactEvent.bodyA != floor.id || contactEvent.bodyB != body.id)
					&& (contactEvent.bodyA != body.id || contactEvent.bodyB != floor.id))
				{
					wellFormed = false;
				}
			}
		}

		Check(sawContact, "resting box reports ContactEvents");
		Check(wellFormed, "ContactEvents carry valid points, normals and body pairs");

		// Move the box far away: its pair disappears and the per-tick buffer is
		// empty again on the next step.
		world.SetPosition(body.id, .(0.0f, 20.0f));
		world.Step(PhysicsSettings.DeltaTime);

		bool pairStillPresent = false;
		for (int i = 0; i < world.GetContactEventCount(); i++)
		{
			ContactEvent contactEvent;
			if (!world.TryGetContactEvent(i, out contactEvent))
				continue;
			if (contactEvent.bodyA == body.id || contactEvent.bodyB == body.id)
				pairStillPresent = true;
		}

		Check(!pairStillPresent, "contact events are rebuilt every tick and drop separated pairs");
	}

	// Once the scene has settled, Step() must not grow any reusable buffer and the
	// warm-start cache must not exceed its warm-up high-water mark. Any List or
	// Dictionary growth inside Step would raise one of these numbers.
	private static void TestSteadyStateAllocationFree()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.Zero, 1.0f, true, 0.0f);
		floor.SetBoxShape(16.0f, 1.0f, 0.0f, 0.6f);

		List<Rigidbody> stack = scope .();
		BuildStack(world, stack);

		int warmupTicks = 180;
		int warmupCacheMax = 0;
		for (int tick = 0; tick < warmupTicks; tick++)
		{
			WakeStack(world, stack);
			world.Step(PhysicsSettings.DeltaTime);
			warmupCacheMax = Math.Max(warmupCacheMax, world.GetManifoldCacheCount());
		}

		int capacity = world.GetReusableBufferCapacity();
		int grownTicks = 0;
		int cacheOverflowTicks = 0;

		for (int tick = 0; tick < StackTicks; tick++)
		{
			WakeStack(world, stack);
			world.Step(PhysicsSettings.DeltaTime);

			if (world.GetReusableBufferCapacity() != capacity)
				grownTicks++;

			if (world.GetManifoldCacheCount() > warmupCacheMax)
				cacheOverflowTicks++;
		}

		Check(capacity > 0, "reusable buffer capacity is tracked");
		Check(world.GetSolverConstraintCount() > 0,
			scope $"the measured steps still solve live contacts ({world.GetSolverConstraintCount()} constraints)");
		Check(world.GetContactEventCount() > 0, "the measured steps still emit contact events");
		Check(grownTicks == 0, scope $"Step() never grows a reusable buffer across {StackTicks} ticks ({grownTicks} growth ticks)");
		Check(cacheOverflowTicks == 0, scope $"warm-start cache stays within its warm-up capacity ({cacheOverflowTicks} overflow ticks, warm-up max {warmupCacheMax})");
	}

	// The screen edges must behave like real static surfaces. A tilted capsule or
	// box dropped onto the bottom bound has to topple onto a face and sleep, and a
	// box shoved into the side wall has to stop spinning, rather than freezing
	// tilted on an AABB midpoint or spinning there forever.
	private static void TestWorldBoundsTopplesAndSettles()
	{
		PhysicsWorld world = scope .();
		world.SetWorldBounds(20.0f, 14.0f);

		Rigidbody capsule = world.AddBody(.(4.0f, 6.0f), 1.0f);
		capsule.AddCapsuleShape(0.5f, 0.25f, 0.1f, 0.8f);
		capsule.rotation = 0.7f;

		Rigidbody boxBody = world.AddBody(.(10.0f, 6.0f), 1.0f);
		boxBody.AddBoxShape(0.6f, 0.3f, 0.1f, 0.8f);
		boxBody.rotation = 0.7f;

		Rigidbody wallBox = world.AddBody(.(1.0f, 6.0f), 1.0f);
		wallBox.AddBoxShape(0.6f, 0.3f, 0.1f, 0.8f);
		wallBox.rotation = 0.7f;
		wallBox.velocity = .(-3.0f, 0.0f);

		for (int tick = 0; tick < 360; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		Check(capsule.IsSleeping, "a tilted capsule at the bottom bound settles to sleep");
		Check(Math.Abs(Math.Sin(capsule.rotation)) < 0.15f,
			scope $"the capsule topples flat instead of staying tilted (rotation {capsule.rotation})");

		Check(boxBody.IsSleeping, "a tilted box at the bottom bound settles to sleep");
		Check(Math.Abs(Math.Sin(boxBody.rotation)) < 0.15f,
			scope $"the box topples onto its wide face instead of staying tilted (rotation {boxBody.rotation})");

		Check(wallBox.IsSleeping, "a box pushed into the side wall comes to rest");
		Check(Math.Abs(wallBox.angularVelocity) < 0.05f,
			scope $"the wall box stops spinning (w {wallBox.angularVelocity})");
		Check(wallBox.position.x > 0.0f && wallBox.position.x < 20.0f,
			scope $"the wall box stays inside the bounds (x {wallBox.position.x})");
	}

	// A purely rolling body has zero contact slip, so Coulomb friction cannot slow
	// it. Contacts add a rolling-resistance torque bounded by the normal impulse,
	// so a resting roll drags to a natural stop and a hard landing kills spin. The
	// strength follows angular damping, so drag 0 leaves the body free-spinning.
	private static void TestRollingResistanceAndImpact()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.Zero, 1.0f, true, 0.0f);
		floor.SetBoxShape(200.0f, 1.0f, 0.0f, 0.8f);

		Rigidbody ball = world.AddBody(.(0.0f, 1.4f), 1.0f);
		ball.SetCircleShape(0.4f, 0.1f, 0.8f);
		ball.velocity = .(2.0f, 0.0f);
		ball.angularVelocity = -5.0f; // rolling without slipping at v = 2 m/s
		Check(ball.angularDamping > 0.0f, "a fresh body starts with the default angular damping");

		int stopTick = -1;
		for (int tick = 0; tick < 600; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			if (stopTick < 0 && Math.Abs(ball.angularVelocity) < 0.1f && Math.Abs(ball.velocity.x) < 0.1f)
				stopTick = tick;
		}

		Check(stopTick > 0, "the default rolling resistance brings a rolling ball to rest");
		Check(stopTick > 60 && stopTick < 360,
			scope $"the rolling ball slows at a natural pace rather than instantly (~{stopTick / 60.0f}s)");

		// Impact: a spinning ball dropped onto the floor loses most of its spin at
		// the landing tick, because the normal impulse spikes and the rolling bound
		// with it.
		PhysicsWorld dropWorld = scope .();
		dropWorld.useWorldBounds = false;
		Rigidbody dropFloor = dropWorld.AddBody(.Zero, 1.0f, true, 0.0f);
		dropFloor.SetBoxShape(50.0f, 1.0f, 0.0f, 0.8f);
		Rigidbody dropBall = dropWorld.AddBody(.(0.0f, 8.0f), 1.0f);
		dropBall.SetCircleShape(0.4f, 0.4f, 0.8f);
		dropBall.angularVelocity = 12.0f;

		float spinBeforeLanding = 0.0f;
		float spinAfterLanding = 0.0f;
		float largestSpinDrop = 0.0f;
		for (int tick = 0; tick < 180; tick++)
		{
			float previousSpin = dropBall.angularVelocity;
			dropWorld.Step(PhysicsSettings.DeltaTime);
			float spinDrop = Math.Abs(previousSpin) - Math.Abs(dropBall.angularVelocity);
			if (spinDrop > largestSpinDrop)
			{
				largestSpinDrop = spinDrop;
				spinBeforeLanding = previousSpin;
				spinAfterLanding = dropBall.angularVelocity;
			}
		}

		Check(largestSpinDrop > 1.0f, "the dropped ball lands on the floor");
		Check(Math.Abs(spinAfterLanding) < Math.Abs(spinBeforeLanding) * 0.5f,
			scope $"the landing impact kills most of the dropped ball's spin ({spinBeforeLanding} -> {spinAfterLanding})");

		// Setting the drag to zero must restore ideal free spin, including on the
		// ground: a rolling ball with no drag keeps rolling without slipping.
		PhysicsWorld freeWorld = scope .();
		freeWorld.useWorldBounds = false;
		Rigidbody freeFloor = freeWorld.AddBody(.Zero, 1.0f, true, 0.0f);
		freeFloor.SetBoxShape(200.0f, 1.0f, 0.0f, 0.8f);
		Rigidbody freeBall = freeWorld.AddBody(.(0.0f, 1.4f), 1.0f);
		freeBall.SetCircleShape(0.4f, 0.1f, 0.8f);
		freeBall.angularDamping = 0.0f;
		freeBall.velocity = .(2.0f, 0.0f);
		freeBall.angularVelocity = -5.0f;

		for (int tick = 0; tick < 600; tick++)
			freeWorld.Step(PhysicsSettings.DeltaTime);

		Check(Math.Abs(freeBall.angularVelocity + 5.0f) < 0.01f,
			scope $"angularDamping = 0 keeps a rolling body spinning freely (w {freeBall.angularVelocity})");
	}

	private static void BuildStack(PhysicsWorld world, List<Rigidbody> stack)
	{
		stack.Clear();
		for (int i = 0; i < StackBoxCount; i++)
		{
			// Small initial gaps let the tower settle under gravity.
			float y = 0.5f + StackBoxSize * 0.5f + (float)i * StackBoxSize;
			Rigidbody body = world.AddBody(.(0.0f, y), 1.0f, false, 1.0f);
			body.SetBoxShape(StackBoxSize, StackBoxSize, 0.0f, 0.6f);
			stack.Add(body);
		}
	}

	private static void WakeStack(PhysicsWorld world, List<Rigidbody> stack)
	{
		for (int i = 0; i < stack.Count; i++)
			world.WakeBody(stack[i].id);
	}

	private static void Check(bool condition, String message)
	{
		checks++;
		if (!condition)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {message}");
		}
	}
}
