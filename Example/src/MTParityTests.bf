using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Globals;
using Stampede2D.Threading;

namespace Example;

// Headless multi-thread determinism check for the 11-stage parallel Step()
// pipeline. Run with `Example --test-mt-parity`; no window is created.
//
// A complex scene (chain terrain, compound bodies, circles, boxes, capsules,
// polygons, a resting stack, a sensor and world-bounds clamping) is simulated by
// three identical worlds: workerCount 0 (inline parity mode), workerCount 4 and
// the automatic logical-CPUs-1 pool. The state hash must be bit-identical on
// every one of the 1,200 ticks for both parallel worlds, which is only possible
// when the constraint-graph coloring, the ordered narrowphase merge and every
// parallel stage are deterministic.
public static class MTParityTests
{
	private const int TickCount = 1200;

	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		int32 logicalCpus = Platform.BfpSystem_GetNumLogicalCPUs(null);
		Console.WriteLine(scope $"mt-parity test: {logicalCpus} logical CPUs, {JobSystem.ComputeAutomaticWorkerCount()} automatic workers, {TickCount} ticks");

		TestWorkerConfiguration();
		TestParity(.());
		TestParity(SolverSettings.HighQuality);

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	private static void TestWorkerConfiguration()
	{
#if STAMPEDE_NO_THREADS
		const int32 expectedQuad = 0;
		const int32 expectedMax = 0;
#else
		const int32 expectedQuad = 4;
		const int32 expectedMax = JobSystem.MaxWorkers;
#endif
		PhysicsWorld single = scope .(0);
		Check(single.WorkerCount == 0, "workerCount 0 selects the inline parity pool");

		PhysicsWorld quad = scope .(4);
		Check(quad.WorkerCount == expectedQuad, scope $"workerCount 4 selects {expectedQuad} workers (got {quad.WorkerCount})");

		PhysicsWorld automatic = scope .(-1);
		Check(automatic.WorkerCount == JobSystem.ComputeAutomaticWorkerCount(),
			scope $"workerCount -1 uses the automatic maximum ({automatic.WorkerCount} workers)");

		PhysicsWorld clamped = scope .(100000);
		Check(clamped.WorkerCount == expectedMax,
			scope $"implausible worker counts clamp to {expectedMax} (got {clamped.WorkerCount})");

		// Replacing the pool must preserve simulation state and keep stepping.
		Rigidbody body = single.AddBody(.(0.0f, 1.0f));
		body.SetBoxShape(0.5f, 0.5f, 0.0f, 0.5f);
		PhysicsWorld reference = scope .(4);
		Rigidbody referenceBody = reference.AddBody(.(0.0f, 1.0f));
		referenceBody.SetBoxShape(0.5f, 0.5f, 0.0f, 0.5f);

		for (int tick = 0; tick < 30; tick++)
		{
			single.Step(PhysicsSettings.DeltaTime);
			reference.Step(PhysicsSettings.DeltaTime);
		}

		single.SetWorkerCount(4);
		Check(single.WorkerCount == expectedQuad, scope $"SetWorkerCount selects {expectedQuad} workers");

		bool identical = true;
		for (int tick = 0; tick < 30; tick++)
		{
			single.Step(PhysicsSettings.DeltaTime);
			reference.Step(PhysicsSettings.DeltaTime);
			if (single.ComputeStateHash() != reference.ComputeStateHash())
				identical = false;
		}

		Check(identical, "a world switched from parity mode to 4 workers matches a 4-worker world");
	}

	private static void TestParity(SolverSettings settings)
	{
		PhysicsWorld single = scope .(0);
		PhysicsWorld quad = scope .(4);
		PhysicsWorld automatic = scope .(-1);
		if (settings.subSteps != 1)
		{
			bool singleApplied = single.SetSolverSettings(settings);
			bool quadApplied = quad.SetSolverSettings(settings);
			bool automaticApplied = automatic.SetSolverSettings(settings);
			Check(singleApplied && quadApplied && automaticApplied, "all workers accept the higher-quality solver profile");
		}
		Console.WriteLine(scope $"  substeps={settings.subSteps}");

		BuildScene(single);
		BuildScene(quad);
		BuildScene(automatic);

		uint64 initialHash = single.ComputeStateHash();
		Check(initialHash == quad.ComputeStateHash(), "identical scenes hash equally before the first step");
		Check(initialHash == automatic.ComputeStateHash(), "the automatic-worker scene starts with the same hash");

		int quadMismatches = 0;
		int automaticMismatches = 0;
		int firstQuadMismatch = -1;
		int firstAutomaticMismatch = -1;
		int solvedTicks = 0;
		int maxColorCount = 0;
		int maxConstraintCount = 0;
		int validationChecks = 0;
		int validationFailures = 0;

		for (int tick = 0; tick < TickCount; tick++)
		{
			single.Step(PhysicsSettings.DeltaTime);
			quad.Step(PhysicsSettings.DeltaTime);
			automatic.Step(PhysicsSettings.DeltaTime);

			uint64 referenceHash = single.ComputeStateHash();

			if (quad.ComputeStateHash() != referenceHash)
			{
				quadMismatches++;
				if (firstQuadMismatch < 0)
					firstQuadMismatch = tick;
			}

			if (automatic.ComputeStateHash() != referenceHash)
			{
				automaticMismatches++;
				if (firstAutomaticMismatch < 0)
					firstAutomaticMismatch = tick;
			}

			int constraintCount = single.GetSolverConstraintCount();
			if (constraintCount > 0)
				solvedTicks++;
			maxConstraintCount = Math.Max(maxConstraintCount, constraintCount);
			maxColorCount = Math.Max(maxColorCount, single.GetConstraintColorCount());

			if ((tick % 60) == 0)
			{
				validationChecks++;
				if (!single.ValidateConstraintColoring()
					|| !quad.ValidateConstraintColoring()
					|| !automatic.ValidateConstraintColoring())
				{
					validationFailures++;
				}
			}
		}

		Check(quadMismatches == 0,
			scope $"workerCount 0 and workerCount 4 hashes match on every tick ({quadMismatches} mismatches, first at {firstQuadMismatch})");
		Check(automaticMismatches == 0,
			scope $"workerCount 0 and the automatic pool match on every tick ({automaticMismatches} mismatches, first at {firstAutomaticMismatch})");
		Check(solvedTicks > TickCount / 2,
			scope $"the scene keeps the solver busy ({solvedTicks}/{TickCount} ticks with constraints, peak {maxConstraintCount})");
		Check(maxColorCount >= 2,
			scope $"the constraint graph needs several color batches (peak {maxColorCount})");
		Check(validationChecks > 0 && validationFailures == 0,
			scope $"coloring is valid on every sampled tick ({validationFailures}/{validationChecks} invalid)");
		Check(AreBodiesFinite(single), "all body transforms stay finite");
	}

	// Deterministic ordering matters here: every world must create the same body
	// and shape sequence so the handles and slot indices line up.
	private static void BuildScene(PhysicsWorld world)
	{
		world.SetWorldBounds(20.0f, 14.0f);
		Check(world.useWorldBounds, "the parity scene enables world bounds");

		// Chain terrain: a shallow bowl that keeps every falling body on screen.
		List<Vector2D> groundVertices = scope .();
		groundVertices.Add(.(0.0f, 2.0f));
		groundVertices.Add(.(3.0f, 1.0f));
		groundVertices.Add(.(7.0f, 0.8f));
		groundVertices.Add(.(13.0f, 0.8f));
		groundVertices.Add(.(17.0f, 1.0f));
		groundVertices.Add(.(20.0f, 2.0f));

		Rigidbody ground = world.AddBody(.Zero, mass: 1.0f, isStatic: true);
		ground.AddChainShape(groundVertices, false, 0.0f, 0.7f);

		// Two static slopes plus a platform, all boxes.
		Rigidbody leftRamp = world.AddBody(.(6.5f, 4.5f), mass: 1.0f, isStatic: true);
		leftRamp.AddBoxShape(3.0f, 0.3f, 0.0f, 0.6f);
		leftRamp.rotation = 0.35f;

		Rigidbody platform = world.AddBody(.(13.5f, 3.6f), mass: 1.0f, isStatic: true);
		platform.AddBoxShape(4.0f, 0.4f, 0.0f, 0.6f);

		Rigidbody rightRamp = world.AddBody(.(17.0f, 5.5f), mass: 1.0f, isStatic: true);
		rightRamp.AddBoxShape(2.5f, 0.3f, 0.0f, 0.5f);
		rightRamp.rotation = -0.4f;

		// A static sensor slab in the drop path. It produces SensorEvents but never
		// deflects anything (and never adds solver constraints).
		Rigidbody sensor = world.AddBody(.(10.0f, 8.0f), mass: 1.0f, isStatic: true);
		ShapeId sensorShape = sensor.AddBoxShape(3.0f, 0.5f, 0.0f, 0.5f);
		world.SetShapeSensor(sensorShape, true);

		// A five-box resting stack in the bowl.
		for (int i = 0; i < 5; i++)
		{
			float y = 1.4f + 0.52f * (float)i;
			Rigidbody stacked = world.AddBody(.(9.5f, y), mass: 1.0f);
			stacked.AddBoxShape(0.5f, 0.5f, 0.0f, 0.6f);
		}

		// Circles of several radii, including one thrown into the left wall.
		Rigidbody leftBall = world.AddBody(.(2.5f, 6.0f), mass: 1.0f);
		leftBall.SetCircleShape(0.35f, 0.3f, 0.4f);
		leftBall.velocity = .(-6.0f, -1.0f);

		Rigidbody smallBall = world.AddBody(.(5.0f, 7.5f), mass: 0.7f);
		smallBall.SetCircleShape(0.28f, 0.4f, 0.35f);

		Rigidbody bigBall = world.AddBody(.(14.0f, 8.0f), mass: 1.5f);
		bigBall.SetCircleShape(0.4f, 0.35f, 0.45f);

		Rigidbody tinyBall = world.AddBody(.(16.0f, 6.0f), mass: 0.4f);
		tinyBall.SetCircleShape(0.22f, 0.5f, 0.3f);

		Rigidbody highBall = world.AddBody(.(11.0f, 10.0f), mass: 0.8f);
		highBall.SetCircleShape(0.3f, 0.45f, 0.4f);
		highBall.velocity = .(0.5f, -1.0f);

		// Boxes with different rotations and aspect ratios.
		Rigidbody tiltedBox = world.AddBody(.(4.0f, 8.5f), mass: 1.0f);
		tiltedBox.AddBoxShape(0.6f, 0.6f, 0.0f, 0.5f);
		tiltedBox.rotation = 0.4f;

		Rigidbody plank = world.AddBody(.(12.0f, 9.0f), mass: 0.6f);
		plank.AddBoxShape(0.7f, 0.4f, 0.0f, 0.5f);
		plank.rotation = -0.3f;

		// Capsule and convex polygon.
		Rigidbody capsule = world.AddBody(.(7.5f, 10.0f), mass: 0.8f);
		capsule.AddCapsuleShape(0.35f, 0.18f, 0.4f, 0.4f);
		capsule.rotation = 0.25f;

		Vector2D[5] pentagon = .(
			.(0.5f, 0.0f),
			.(0.154f, 0.475f),
			.(-0.404f, 0.294f),
			.(-0.404f, -0.294f),
			.(0.154f, -0.475f));

		Rigidbody polygonBody = world.AddBody(.(15.5f, 10.0f), mass: 0.9f);
		polygonBody.AddPolygonShape(Span<Vector2D>(&pentagon[0], 5), 0.3f, 0.5f);
		polygonBody.rotation = 0.2f;

		// Compound bodies: two shapes each, so the broadphase AABB is a union of
		// two colliders and the mass properties include both.
		Rigidbody compoundBox = world.AddBody(.(17.5f, 7.0f), mass: 1.2f);
		compoundBox.AddBoxShape(0.5f, 0.5f, 0.0f, 0.5f);
		compoundBox.AddCircleShape(0.2f, 0.4f, 0.4f, .(0.45f, 0.0f));

		Rigidbody compoundCircle = world.AddBody(.(3.0f, 10.0f), mass: 1.0f);
		compoundCircle.AddCircleShape(0.22f, 0.5f, 0.4f);
		compoundCircle.AddBoxShape(0.35f, 0.35f, 0.0f, 0.5f, .(0.3f, 0.0f));
		compoundCircle.rotation = -0.15f;

		// Worker-parity scene: keep every dynamic body moving for the whole run so
		// the parallel solver stays loaded. Disabling the rolling drag does that
		// without changing which contacts and constraints are built.
		for (int slot = 0; slot < world.GetBodySlotCount(); slot++)
		{
			BodyId id = world.GetBodyIdAtSlot(slot);
			if (id.IsValid && !world.IsStatic(id))
				world.SetAngularDamping(id, 0.0f);
		}
	}

	private static bool AreBodiesFinite(PhysicsWorld world)
	{
		for (int i = 0; i < world.GetBodySlotCount(); i++)
		{
			BodyId id = world.GetBodyIdAtSlot(i);
			if (!id.IsValid)
				continue;

			Vector2D position;
			Vector2D velocity;
			float rotation;
			float angularVelocity;
			if (!world.TryGetPosition(id, out position))
				continue;
			world.TryGetVelocity(id, out velocity);
			world.TryGetRotation(id, out rotation);
			world.TryGetAngularVelocity(id, out angularVelocity);

			if (position.x.IsNaN || position.y.IsNaN || velocity.x.IsNaN || velocity.y.IsNaN)
				return false;
			if (rotation.IsNaN || angularVelocity.IsNaN)
				return false;
		}

		return true;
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
