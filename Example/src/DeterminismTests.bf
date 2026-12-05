using System;
using System.Collections;
using System.Diagnostics;
using System.IO;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Collision;
using Stampede2D.Globals;

namespace Example;

// Headless determinism and stress suite. Run with `Example --test-determinism`
// or as part of `Example --test-all`; no window is created.
//
// Four independent checks back the lockstep/rollback contract:
//   1. 512 mixed dynamic bodies (circle, rectangle, capsule, polygon and two
//      compound variants) pile onto ChainShape terrain and three SegmentShape
//      ramps for 1,800 ticks without exploding, with a timing report and a
//      separate steady-state zero-allocation check.
//   2. workerCount 0 and workerCount 4 produce a bit-identical
//      ComputeStateHash() on every one of those 1,800 stress ticks.
//   3. Commands delivered out of order (ENet-style unreliable arrival) are
//      reordered by (targetTick, sequenceId) and reach the same hash.
//   4. PhysicsSnapshot save/restore rewinds a mixed scene and resimulates it
//      bit-identically, in single-thread and in parallel mode.
public static class DeterminismTests
{
	public const int StressBodyCount = 512;
	public const int StressTicks = 1800;
	private const int StaticBodyCount = 7;
	private const int LockstepBodyCount = 96;
	private const int LockstepTicks = 300;
	private const int RollbackBodyCount = 160;
	private const int RollbackTicks = 240;
	private const int AllocationBlockCount = 10;
	private const int AllocationWarmupTicks = 240;
	private const int AllocationTicks = 600;
	private const float AllocationBlockSize = 0.5f;

	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestLockstepOutOfOrderCommands();
		TestSnapshotRollback(0);
		TestSnapshotRollback(4);
		TestTerrainStackingStress();
		TestSteadyStateAllocationFree();
		TestWorkerParity();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// Three worlds share one command script, but the reference receives it in
	// order while the other two receive the same twelve tagged commands in two
	// different shuffled orders (ENet-style unreliable delivery). One of the
	// shuffled worlds also runs on four workers. All three must end with the
	// same hash.
	private static void TestLockstepOutOfOrderCommands()
	{
		PhysicsWorld reference = scope .(0);
		PhysicsWorld shuffledSingle = scope .(0);
		PhysicsWorld shuffledParallel = scope .(4);
		List<Rigidbody> referenceBodies = scope .();
		List<Rigidbody> singleBodies = scope .();
		List<Rigidbody> parallelBodies = scope .();

		BuildStressScene(reference, referenceBodies, LockstepBodyCount);
		BuildStressScene(shuffledSingle, singleBodies, LockstepBodyCount);
		BuildStressScene(shuffledParallel, parallelBodies, LockstepBodyCount);

		uint64 initialHash = reference.ComputeStateHash();
		Check(initialHash == shuffledSingle.ComputeStateHash(), "identical lockstep scenes start with identical hashes");
		Check(initialHash == shuffledParallel.ComputeStateHash(), "the four-worker lockstep scene starts with the same hash");
		Check(initialHash != 0, "lockstep state hash is non-zero");

		List<PhysicsCommand> referenceCommands = scope .();
		List<PhysicsCommand> singleCommands = scope .();
		List<PhysicsCommand> parallelCommands = scope .();
		BuildCommands(referenceBodies, referenceCommands);
		BuildCommands(singleBodies, singleCommands);
		BuildCommands(parallelBodies, parallelCommands);
		Check(referenceCommands.Count == 12, "command script has twelve entries");

		int count = referenceCommands.Count;
		for (int i = 0; i < count; i++)
			reference.QueueCommand(referenceCommands[i]);

		// Stride 5 is coprime with 12, so this visits every entry exactly once.
		for (int i = 0; i < count; i++)
			shuffledSingle.QueueCommand(singleCommands[(3 + i * 5) % count]);

		// A different coprime stride (7) for the parallel world.
		for (int i = 0; i < count; i++)
			shuffledParallel.QueueCommand(parallelCommands[(8 + i * 7) % count]);

		Check(reference.GetPendingCommandCount() == count, "the reference world buffered every command");
		Check(shuffledSingle.GetPendingCommandCount() == count, "the shuffled world buffered every command");
		Check(shuffledParallel.GetPendingCommandCount() == count, "the shuffled parallel world buffered every command");

		for (int tick = 0; tick < LockstepTicks; tick++)
		{
			reference.Step(PhysicsSettings.DeltaTime);
			shuffledSingle.Step(PhysicsSettings.DeltaTime);
			shuffledParallel.Step(PhysicsSettings.DeltaTime);
		}

		Check(reference.GetPendingCommandCount() == 0, "the reference world applied every command");
		Check(shuffledSingle.GetPendingCommandCount() == 0, "the shuffled world applied every command");
		Check(shuffledParallel.GetPendingCommandCount() == 0, "the shuffled parallel world applied every command");

		uint64 referenceHash = reference.ComputeStateHash();
		Check(shuffledSingle.ComputeStateHash() == referenceHash, "out-of-order arrival produces an identical state hash");
		Check(shuffledParallel.ComputeStateHash() == referenceHash, "out-of-order arrival plus four workers produces an identical state hash");
		Check(referenceHash != initialHash, "commands and simulation changed the state");
	}

	// Save at tick 240, simulate 240 more ticks, restore and simulate the same
	// 240 ticks again. The restored tick, intermediate hash and final hash must
	// all match bit for bit, with and without a worker pool.
	private static void TestSnapshotRollback(int32 workerCount)
	{
		PhysicsWorld world = scope .(workerCount);
		List<Rigidbody> bodies = scope .();
		BuildStressScene(world, bodies, RollbackBodyCount);

		for (int tick = 0; tick < RollbackTicks; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		uint64 hashAtSave = world.ComputeStateHash();
		uint64 tickAtSave = world.TickCount;
		world.SaveSnapshot();

		for (int tick = 0; tick < RollbackTicks; tick++)
			world.Step(PhysicsSettings.DeltaTime);
		uint64 hashAfterFirstRun = world.ComputeStateHash();

		Check(world.RestoreSnapshot(), scope $"snapshot restores successfully ({workerCount} workers)");
		Check(world.TickCount == tickAtSave, scope $"snapshot restores the tick count ({workerCount} workers)");
		Check(world.ComputeStateHash() == hashAtSave, scope $"restored state hashes identically ({workerCount} workers)");

		for (int tick = 0; tick < RollbackTicks; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		Check(world.TickCount == tickAtSave + RollbackTicks, scope $"restored world advances to the same tick ({workerCount} workers)");
		Check(world.ComputeStateHash() == hashAfterFirstRun, scope $"post-restore resimulation is bit-identical ({workerCount} workers)");
	}

	// The heavy scene: 512 mixed bodies dropped onto chain terrain with three
	// one-sided segment ramps, two static side walls and a thick catch floor
	// under the chain. The bodies must stay finite and on the ground, keep the
	// solver busy and eventually sleep.
	private static void TestTerrainStackingStress()
	{
		PhysicsWorld world = scope .();
		List<Rigidbody> bodies = scope .();
		BuildStressScene(world, bodies, StressBodyCount);

		Check(bodies.Count == StressBodyCount, scope $"the stress scene holds {StressBodyCount} dynamic bodies");
		Check(world.GetBodySlotCount() == StressBodyCount + StaticBodyCount,
			scope $"the scene adds {StaticBodyCount} static terrain bodies (slot count {world.GetBodySlotCount()})");

		Stopwatch timer = scope .();
		timer.Start();

		bool finite = true;
		float lowestY = 1000.0f;
		int finiteChecks = 0;
		int solvedTicks = 0;
		int peakConstraintCount = 0;
		int contactEventTicks = 0;

		for (int tick = 0; tick < StressTicks; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);

			int constraintCount = world.GetSolverConstraintCount();
			if (constraintCount > 0)
				solvedTicks++;
			peakConstraintCount = Math.Max(peakConstraintCount, constraintCount);
			if (world.GetContactEventCount() > 0)
				contactEventTicks++;

			if ((tick % 30) == 0)
			{
				finiteChecks++;
				for (int i = 0; i < bodies.Count; i++)
				{
					Vector2D position = bodies[i].position;
					Vector2D velocity = bodies[i].velocity;
					float rotation = bodies[i].rotation;
					float angularVelocity = bodies[i].angularVelocity;

					if (position.x.IsNaN || position.y.IsNaN || velocity.x.IsNaN || velocity.y.IsNaN)
						finite = false;
					if (rotation.IsNaN || angularVelocity.IsNaN)
						finite = false;
					lowestY = Math.Min(lowestY, position.y);
				}
			}
		}

		timer.Stop();
		double elapsedMs = timer.Elapsed.TotalMilliseconds;
		int ticksPerSecond = (int)(StressTicks * 1000.0 / elapsedMs);
		int sleepingCount = world.GetSleepingBodyCount();

		float maxSpeed = 0.0f;
		float maxAngular = 0.0f;
		float minSleepTimer = float.MaxValue;
		float maxSleepTimer = 0.0f;
		for (int i = 0; i < bodies.Count; i++)
		{
			if (world.IsBodySleeping(bodies[i].id))
				continue;
			maxSpeed = Math.Max(maxSpeed, bodies[i].velocity.Length);
			maxAngular = Math.Max(maxAngular, Math.Abs(bodies[i].angularVelocity));
			float sleepTimer;
			if (world.TryGetSleepTimer(bodies[i].id, out sleepTimer))
			{
				minSleepTimer = Math.Min(minSleepTimer, sleepTimer);
				maxSleepTimer = Math.Max(maxSleepTimer, sleepTimer);
			}
		}

		Console.WriteLine(scope $"stress: {StressBodyCount} mixed bodies, chain terrain + 3 segment ramps, {StressTicks} ticks in {(int)elapsedMs} ms ({ticksPerSecond} ticks/s, {world.WorkerCount} workers)");
		Console.WriteLine(scope $"stress sleep: {sleepingCount}/{StressBodyCount} asleep, awake max speed {maxSpeed}, max angular {maxAngular}, sleep timer range [{minSleepTimer}, {maxSleepTimer}]");

		Check(finiteChecks > 0 && finite, "all stress bodies stay finite for 1,800 ticks");
		Check(lowestY > 4.5f, scope $"no stress body escapes the terrain (lowest y {lowestY})");
		Check(solvedTicks > StressTicks / 5, scope $"the stress scene keeps the solver busy ({solvedTicks}/{StressTicks} solved ticks)");
		Check(peakConstraintCount > 0, scope $"contacts generate constraints (peak {peakConstraintCount})");
		Check(contactEventTicks > StressTicks / 5, scope $"contacts emit events on many ticks ({contactEventTicks}/{StressTicks})");
		Check(sleepingCount > 0, scope $"the settled pile sleeps ({sleepingCount}/{StressBodyCount} bodies asleep)");
	}

	// A ten-block tower on a static floor, woken every tick so sleeping cannot
	// hide work. After a warm-up the reusable-buffer capacity must stay exactly
	// constant: any per-tick heap growth inside Step() would move it.
	private static void TestSteadyStateAllocationFree()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.Zero, mass: 1.0f, isStatic: true);
		floor.AddBoxShape(16.0f, 1.0f, 0.0f, 0.6f);

		List<Rigidbody> tower = scope .();
		for (int i = 0; i < AllocationBlockCount; i++)
		{
			float y = 0.5f + AllocationBlockSize * 0.5f + (float)i * AllocationBlockSize;
			Rigidbody block = world.AddBody(.(0.0f, y), mass: 1.0f);
			block.AddBoxShape(AllocationBlockSize, AllocationBlockSize, 0.0f, 0.6f);
			tower.Add(block);
		}

		for (int tick = 0; tick < AllocationWarmupTicks; tick++)
		{
			WakeBodies(world, tower);
			world.Step(PhysicsSettings.DeltaTime);
		}

		int capacity = world.GetReusableBufferCapacity();
		int grownTicks = 0;
		int solvedTicks = 0;
		Stopwatch timer = scope .();
		timer.Start();
		for (int tick = 0; tick < AllocationTicks; tick++)
		{
			WakeBodies(world, tower);
			world.Step(PhysicsSettings.DeltaTime);

			if (world.GetReusableBufferCapacity() != capacity)
				grownTicks++;
			if (world.GetSolverConstraintCount() > 0)
				solvedTicks++;
		}
		timer.Stop();
		double elapsedMs = timer.Elapsed.TotalMilliseconds;
		int ticksPerSecond = (int)(AllocationTicks * 1000.0 / elapsedMs);

		Console.WriteLine(scope $"alloc: {AllocationBlockCount}-block tower, {AllocationTicks} ticks in {(int)elapsedMs} ms ({ticksPerSecond} ticks/s, {world.WorkerCount} workers), reusable capacity {capacity}");

		Check(capacity > 0, "reusable buffer capacity is tracked");
		Check(grownTicks == 0, scope $"Step() never grows a reusable buffer across {AllocationTicks} ticks ({grownTicks} growth ticks)");
		Check(solvedTicks == AllocationTicks, scope $"the allocation window is fully loaded ({solvedTicks}/{AllocationTicks} solved ticks)");
		Check(world.GetContactEventCount() > 0, "the allocation window still emits contact events");
	}

	private static void WakeBodies(PhysicsWorld world, List<Rigidbody> bodies)
	{
		for (int i = 0; i < bodies.Count; i++)
			world.WakeBody(bodies[i].id);
	}

	// Two identical stress worlds, one inline and one with four workers, must
	// produce the same ComputeStateHash() after every single Step(). Comparing
	// every tick catches a divergence at the tick it happens instead of only at
	// the end of the run.
	private static void TestWorkerParity()
	{
		PhysicsWorld single = scope .(0);
		PhysicsWorld parallel = scope .(4);
		List<Rigidbody> singleBodies = scope .();
		List<Rigidbody> parallelBodies = scope .();

		BuildStressScene(single, singleBodies, StressBodyCount);
		BuildStressScene(parallel, parallelBodies, StressBodyCount);

		uint64 initialHash = single.ComputeStateHash();
		Check(initialHash == parallel.ComputeStateHash(), "the 512-body parity scenes start with the same hash");
		Check(initialHash != 0, "the parity state hash is non-zero");

		Stopwatch timer = scope .();
		timer.Start();

		int mismatches = 0;
		int firstMismatchTick = -1;
		int peakConstraintCount = 0;
		int peakColorCount = 0;
		int coloringChecks = 0;
		int coloringFailures = 0;

		for (int tick = 0; tick < StressTicks; tick++)
		{
			single.Step(PhysicsSettings.DeltaTime);
			parallel.Step(PhysicsSettings.DeltaTime);

			if (parallel.ComputeStateHash() != single.ComputeStateHash())
			{
				mismatches++;
				if (firstMismatchTick < 0)
					firstMismatchTick = tick;
			}

			peakConstraintCount = Math.Max(peakConstraintCount, single.GetSolverConstraintCount());
			peakColorCount = Math.Max(peakColorCount, single.GetConstraintColorCount());

			if ((tick % 120) == 0)
			{
				coloringChecks++;
				if (!single.ValidateConstraintColoring() || !parallel.ValidateConstraintColoring())
					coloringFailures++;
			}
		}

		timer.Stop();
		double elapsedMs = timer.Elapsed.TotalMilliseconds;
		int ticksPerSecond = (int)(StressTicks * 1000.0 / elapsedMs);

		Console.WriteLine(scope $"parity: workerCount 0 vs 4 over {StressBodyCount} bodies, {StressTicks} ticks in {(int)elapsedMs} ms ({ticksPerSecond} ticks/s)");

		Check(mismatches == 0,
			scope $"workerCount 0 and workerCount 4 match on every tick ({mismatches} mismatches, first at {firstMismatchTick})");
		Check(peakConstraintCount > 0, scope $"the parity run is solver-bound (peak {peakConstraintCount} constraints)");
		Check(peakColorCount >= 2, scope $"the constraint graph needs several color batches (peak {peakColorCount})");
		Check(coloringChecks > 0 && coloringFailures == 0,
			scope $"coloring is valid on every sampled tick ({coloringFailures}/{coloringChecks} invalid)");

		bool finite = true;
		for (int i = 0; i < singleBodies.Count; i++)
		{
			Vector2D position = singleBodies[i].position;
			if (position.x.IsNaN || position.y.IsNaN)
				finite = false;
		}

		Check(finite, "the parity stress run ends with finite transforms");
	}

	// Static chain terrain spanning the arena, three one-sided segment ramps and
	// two static side walls. Everyone is created in the same order in every
	// world so body handles and slot indices line up exactly.
	// Records one ComputeStateHash() per 100 ticks of the 512-body stress scene.
	private static void RecordGolden(int32 workerCount, String output, BroadphaseKind kind = .SAP)
	{
		PhysicsWorld world = scope .(workerCount);
		world.broadphaseKind = kind;
		List<Rigidbody> bodies = scope .();
		BuildStressScene(world, bodies, StressBodyCount);
		for (int tick = 1; tick <= StressTicks; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			if ((tick % 100) == 0)
				output.AppendF("{} 0x{:X16}\n", tick, world.ComputeStateHash());
		}
	}

	// --golden-hash prints the golden run; --golden-hash --check [path] compares the
	// single-thread and 4-worker runs against the stored file.
	public static int GoldenHash(bool check, StringView path)
	{
		String extensions = scope .();
		if (!ExtensionCertificationTests.Record(0, extensions))
		{
			Console.WriteLine("golden: extension scene failed");
			return 1;
		}
		String single = scope .(extensions);
		RecordGolden(0, single);
		if (!check)
		{
			Console.Write(single);
			return 0;
		}

		String parallel = scope .(extensions);
		RecordGolden(4, parallel);
		String stored = scope .();
		if (File.ReadAllText(path, stored) case .Err)
		{
			Console.WriteLine(scope $"golden: cannot read {path}");
			return 1;
		}
		stored.Replace("\r\n", "\n");
		String tree = scope .(extensions);
		RecordGolden(0, tree, .Tree);
		String treeParallel = scope .(extensions);
		RecordGolden(4, treeParallel, .Tree);
		bool treeMatches = (tree == stored) && (treeParallel == stored);
		Console.WriteLine(scope $"golden: broadphase tree ST+MT {treeMatches ? "match" : "MISMATCH"}");
		bool stMatches = (single == stored) && treeMatches;
		bool mtMatches = (parallel == stored);
		Console.WriteLine(scope $"golden: ST {stMatches ? "match" : "MISMATCH"}, MT {mtMatches ? "match" : "MISMATCH"} ({path})");
		return (stMatches && mtMatches) ? 0 : 1;
	}

	public static void BuildStressScene(PhysicsWorld world, List<Rigidbody> bodies, int bodyCount)
	{
		world.useWorldBounds = false;

		List<Vector2D> groundVertices = scope .();
		groundVertices.Add(.(0.0f, 6.0f));
		groundVertices.Add(.(5.25f, 5.6f));
		groundVertices.Add(.(10.5f, 6.1f));
		groundVertices.Add(.(15.75f, 5.4f));
		groundVertices.Add(.(21.0f, 5.9f));
		groundVertices.Add(.(26.25f, 5.2f));
		groundVertices.Add(.(31.5f, 5.8f));
		groundVertices.Add(.(36.75f, 5.3f));
		groundVertices.Add(.(42.0f, 5.7f));

		Rigidbody ground = world.AddBody(.Zero, mass: 1.0f, isStatic: true);
		ground.AddChainShape(groundVertices, false, 0.05f, 0.85f);

		AddRamp(world, .(8.0f, 10.0f), 0.25f);
		AddRamp(world, .(21.0f, 11.5f), -0.30f);
		AddRamp(world, .(34.0f, 9.5f), 0.20f);

		Rigidbody leftWall = world.AddBody(.(-0.6f, 10.0f), mass: 1.0f, isStatic: true);
		leftWall.AddBoxShape(1.2f, 30.0f, 0.0f, 0.6f);

		Rigidbody rightWall = world.AddBody(.(42.6f, 10.0f), mass: 1.0f, isStatic: true);
		rightWall.AddBoxShape(1.2f, 30.0f, 0.0f, 0.6f);

		// A thick catch floor 20 cm under the lowest chain vertex. It never touches
		// resting bodies, but a fast body that tunnels through a zero-thickness
		// chain segment in one discrete step still lands on terrain.
		Rigidbody catchFloor = world.AddBody(.(21.0f, 4.0f), mass: 1.0f, isStatic: true);
		catchFloor.AddBoxShape(50.0f, 2.0f, 0.0f, 0.6f);

		bodies.Clear();
		int columns = Math.Min(bodyCount, 32);
		for (int index = 0; index < bodyCount; index++)
		{
			int column = index % columns;
			int row = index / columns;
			Vector2D position = .(2.0f + 1.28f * (float)column, 7.2f + 1.05f * (float)row);
			AddMixedBody(world, bodies, index, position);
		}
	}

	private static void AddRamp(PhysicsWorld world, Vector2D center, float rotation)
	{
		Rigidbody ramp = world.AddBody(center, mass: 1.0f, isStatic: true);
		ramp.rotation = rotation;
		ramp.AddSegmentShape(.(-2.4f, 0.0f), .(2.4f, 0.0f), 0.05f, 0.7f);
	}

	// Deterministic shape sequence: circle, rectangle, capsule, hexagon and two
	// compound layouts, all with index-derived sizes, rotations and masses so
	// every build of the scene is byte-for-byte the same.
	private static void AddMixedBody(PhysicsWorld world, List<Rigidbody> bodies, int index, Vector2D position)
	{
		int kind = index % 6;
		float mass = 0.8f + 0.1f * (float)(index % 5);
		float rotation = 0.01f * (float)((index * 37) % 628);
		float velocityX = 0.15f * (float)((index % 3) - 1);

		Rigidbody body;
		if (kind == 0)
		{
			float radius = 0.30f + 0.02f * (float)(index % 3);
			body = world.AddBody(position, mass: mass);
			body.SetCircleShape(radius, 0.15f, 0.55f);
		}
		else if (kind == 1)
		{
			float width = 0.56f + 0.02f * (float)(index % 4);
			float height = 0.46f + 0.02f * (float)(index % 3);
			body = world.AddBody(position, mass: mass);
			body.AddBoxShape(width, height, 0.15f, 0.55f);
		}
		else if (kind == 2)
		{
			body = world.AddBody(position, mass: mass);
			body.AddCapsuleShape(0.26f, 0.16f, 0.15f, 0.55f);
		}
		else if (kind == 3)
		{
			Vector2D[6] hexagon = .(
				.(0.34f, 0.0f),
				.(0.17f, 0.294f),
				.(-0.17f, 0.294f),
				.(-0.34f, 0.0f),
				.(-0.17f, -0.294f),
				.(0.17f, -0.294f));
			body = world.AddBody(position, mass: mass);
			body.AddPolygonShape(Span<Vector2D>(&hexagon[0], 6), 0.15f, 0.55f);
		}
		else if (kind == 4)
		{
			// Hammer-like compound: a slab with an offset circular head.
			body = world.AddBody(position, mass: mass * 1.3f);
			body.AddBoxShape(0.56f, 0.30f, 0.15f, 0.55f);
			body.AddCircleShape(0.17f, 0.15f, 0.55f, .(0.38f, 0.0f));
		}
		else
		{
			// Dumbbell-like compound: a bar with two offset circular weights.
			body = world.AddBody(position, mass: mass * 1.2f);
			body.AddBoxShape(0.55f, 0.16f, 0.15f, 0.55f);
			body.AddCircleShape(0.16f, 0.15f, 0.55f, .(-0.34f, 0.0f));
			body.AddCircleShape(0.16f, 0.15f, 0.55f, .(0.34f, 0.0f));
		}

		// Free spin: this scene is a deterministic solver-load stress, so it opts
		// out of the new rolling drag to keep the pile moving for the whole run.
		body.angularDamping = 0.0f;
		body.rotation = rotation;
		body.velocity = .(velocityX, 0.0f);
		bodies.Add(body);
	}

	// A fixed command script. Every entry carries an explicit (targetTick,
	// sequenceId) so the same sequence can be replayed in any arrival order.
	private static void BuildCommands(List<Rigidbody> bodies, List<PhysicsCommand> commands)
	{
		commands.Clear();
		BodyId bodyA = bodies[5].id;
		BodyId bodyB = bodies[17].id;
		BodyId bodyC = bodies[29].id;
		BodyId bodyD = bodies[41].id;

		commands.Add(PhysicsCommand.SetVelocity(bodyB, .(1.25f, -0.5f), 2, 1));
		commands.Add(PhysicsCommand.ApplyImpulse(bodyC, .(-0.8f, 0.4f), 2, 2));
		commands.Add(PhysicsCommand.ApplyForce(bodyD, .(3.0f, 0.0f), 3, 3));
		commands.Add(PhysicsCommand.ApplyTorque(bodyC, 1.5f, 3, 4));
		commands.Add(PhysicsCommand.SetPosition(bodyA, .(-1.0f, 2.5f), 4, 5));
		commands.Add(PhysicsCommand.SetAngularVelocity(bodyD, 2.0f, 4, 6));
		commands.Add(PhysicsCommand.ApplyImpulse(bodyB, .(0.3f, 0.2f), 5, 7));
		commands.Add(PhysicsCommand.ApplyAngularImpulse(bodyA, 0.5f, 5, 8));
		commands.Add(PhysicsCommand.SetMass(bodyC, 2.5f, 6, 9));
		commands.Add(PhysicsCommand.SetGravityScale(bodyB, 1.5f, 6, 10));
		commands.Add(PhysicsCommand.ApplyForceAtPoint(bodyD, .(1.0f, 0.0f), .(0.0f, 1.0f), 7, 11));
		commands.Add(PhysicsCommand.SetLinearDamping(bodyC, 0.2f, 7, 12));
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
