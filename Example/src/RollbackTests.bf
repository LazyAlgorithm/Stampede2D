using System;
using System.Collections;
using System.Diagnostics;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Joints;

namespace Example;

// Headless checks for the snapshot ring, command replay and desync diagnostics,
// plus the rollback cost printout. Run with `Example --test-rollback`.
public static class RollbackTests
{
	private const int Ticks = 120;
	private const int Rewind = 8;
	private const int HeaderSize = 20;
	private static int checks;
	private static int failures;

	private struct Scene
	{
		public BodyId ball;
		public BodyId arm;
		public JointId hinge;
		public JointId weak;
	}

	public static int Run()
	{
		checks = 0;
		failures = 0;

		Resimulation();
		Incremental();
		Diagnostics();
		LocalCallLeavesQueue();
		for (int bodies in int[](1000, 5000))
		{
			Cost(bodies, false);
			Cost(bodies, true);
		}

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	private static void LocalCallLeavesQueue()
	{
		PhysicsWorld world = new .(0);
		defer delete world;
		BodyId queued = world.CreateBody(.(0, 0));
		BodyId local = world.CreateBody(.(5, 0));
		world.QueueCommand(.SetVelocity(queued, .(5, 0), world.TickCount, 42));
		world.SetVelocity(local, .(1, 0));
		Check(world.GetPendingCommandCount() == 1, "a local call leaves queued commands for Step");
		world.Step();
		Check(world.GetPendingCommandCount() == 0, "Step applies them");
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

	private static Scene Build(PhysicsWorld world)
	{
		Scene scene = .();
		world.gravity = .(0.0f, -10.0f);
		Rigidbody ground = world.AddBody(.(0.0f, -1.0f), isStatic: true);
		ground.AddBoxShape(40.0f, 1.0f);
		for (int i < 6)
		{
			Rigidbody crate = world.AddBody(.(-3.0f, 0.1f + i * 1.01f));
			crate.AddBoxShape(1.0f, 1.0f);
		}
		Rigidbody ball = world.AddBody(.(2.0f, 3.0f));
		ball.AddCircleShape(0.4f);
		scene.ball = ball.id;

		Rigidbody anchor = world.AddBody(.(5.0f, 4.0f), isStatic: true);
		anchor.AddCircleShape(0.1f);
		Rigidbody arm = world.AddBody(.(6.0f, 4.0f));
		arm.AddBoxShape(1.0f, 0.2f);
		scene.arm = arm.id;
		scene.hinge = world.CreateHingeJoint(anchor.id, arm.id, .Zero, .(-1.0f, 0.0f));
		return scene;
	}

	// The host's input for one tick, including a command aimed five ticks ahead.
	private static void Input(PhysicsWorld world, CommandLog log, Scene scene, int tick)
	{
		if (tick % 7 == 0)
			log.Queue(world, PhysicsCommand.ApplyImpulse(scene.ball, .((tick % 3 - 1) * 0.5f, 1.5f)));
		if (tick % 11 == 0)
			log.Queue(world, PhysicsCommand.ApplyImpulse(scene.arm, .(0.0f, 0.4f), world.TickCount + 5));
	}

	private static bool Same(SubsystemHashes a, SubsystemHashes b) => a.bodies == b.bodies && a.shapes == b.shapes
		&& a.joints == b.joints && a.pairs == b.pairs && a.queue == b.queue;

	private static void Resimulation()
	{
		PhysicsWorld world = scope .(0);
		Scene scene = Build(world);
		SnapshotRing ring = scope .(16);
		CommandLog log = scope .();
		uint64[] hashes = scope uint64[Ticks + 1];
		SubsystemHashes[] parts = scope SubsystemHashes[Ticks + 1];

		for (int tick < Ticks)
		{
			ring.Save(world);
			Input(world, log, scene, tick);
			world.Step();
			hashes[tick + 1] = world.ComputeStateHash();
			parts[tick + 1] = world.ComputeSubsystemHashes();
		}
		Check(ring.Count == 16 && ring.NewestTick == Ticks - 1 && ring.OldestTick == Ticks - 16, "ring keeps the last 16 ticks");
		Check(!ring.Restore(world, 3) && world.ComputeStateHash() == hashes[Ticks], "evicted tick refused, world untouched");

		uint64 from = Ticks - Rewind;
		for (int round < 2)
		{
			Check(ring.Restore(world, from) && world.TickCount == from && world.ComputeStateHash() == hashes[(int)from], "rolled back 8 ticks");
			log.Replay(world, from);
			for (int tick = (int)from; tick < Ticks; tick++)
			{
				ring.Save(world);
				world.Step();
				Check(world.ComputeStateHash() == hashes[tick + 1], scope $"round {round}: hash at tick {tick + 1}");
				// The queue still holds the logged future commands, which were not
				// queued yet at the same point of the first run.
				SubsystemHashes now = world.ComputeSubsystemHashes();
				now.queue = parts[tick + 1].queue;
				Check(Same(now, parts[tick + 1]), scope $"round {round}: subsystem hashes at tick {tick + 1}");
			}
		}

		// Queue hash: sees a pending command, ignores arrival order.
		uint64 empty = world.ComputeSubsystemHashes().queue;
		PhysicsWorld other = scope .(0);
		Build(other);
		PhysicsCommand first = PhysicsCommand.ApplyImpulse(scene.ball, .(1.0f, 0.0f), 500, 1);
		PhysicsCommand second = PhysicsCommand.ApplyImpulse(scene.arm, .(0.0f, 1.0f), 500, 2);
		world.QueueCommand(first);
		world.QueueCommand(second);
		other.QueueCommand(second);
		other.QueueCommand(first);
		Check(world.ComputeSubsystemHashes().queue != empty, "queue hash sees pending commands");
		Check(world.ComputeSubsystemHashes().queue == other.ComputeSubsystemHashes().queue, "queue hash ignores arrival order");

		log.Replay(world, Ticks + 100);
		Check(world.GetPendingCommandCount() == 0, "replay past the log clears pending commands");
		log.DiscardBefore(from);
		Check(log.Count > 0 && log.Count < 28, scope $"log trimmed: {log.Count}");
	}

	// Rebuilt states equal full saves, across bodies falling asleep and a spawn
	// that changes the state size.
	private static void Incremental()
	{
		PhysicsWorld world = scope .(0);
		world.gravity = .(0.0f, -10.0f);
		Rigidbody ground = world.AddBody(.(0.0f, -1.0f), isStatic: true);
		ground.AddBoxShape(400.0f, 1.0f);
		for (int i < 100)
		{
			Rigidbody pebble = world.AddBody(.(-150.0f + i * 3.0f, 0.0f));
			pebble.AddCircleShape(0.5f);
		}

		SnapshotRing ring = scope .(6);
		List<uint8>[6] full = ?;
		for (int i < 6)
			full[i] = new .();
		defer { for (int i < 6) delete full[i]; }

		bool equal = true;
		List<uint8> rebuilt = scope .();
		for (int tick < 200)
		{
			if (tick == 150)
			{
				Rigidbody late = world.AddBody(.(0.0f, 5.0f));
				late.AddCircleShape(0.5f);
			}
			List<uint8> copy = full[tick % 6];
			copy.Resize(world.StateSize);
			world.SaveState(copy);
			ring.Save(world);
			for (int age < ring.Count)
			{
				List<uint8> expected = full[(tick - age) % 6];
				equal &= ring.CopyState(ring.NewestTick - (uint64)age, rebuilt) && rebuilt.Count == expected.Count - HeaderSize
					&& Internal.MemCmp(rebuilt.Ptr, expected.Ptr + HeaderSize, rebuilt.Count) == 0;
			}
			if (tick == 149)
			{
				int size = full[tick % 6].Count;
				Check(ring.StoredBytes < size + size / 2, scope $"sleeping scene deltas are small: {ring.StoredBytes} for 6 states of {size}");
			}
			world.Step();
		}
		Check(equal, "every held state equals its full snapshot");

		uint64 target = ring.OldestTick;
		Check(ring.Restore(world, target) && ring.Count == 1, "restore to the oldest entry");
		List<uint8> now = scope .();
		now.Resize(world.StateSize);
		world.SaveState(now);
		// The trailer's token counter never rewinds, so compare everything before it.
		List<uint8> expected = full[(int)(target % 6)];
		Check(now.Count == expected.Count && Internal.MemCmp(now.Ptr + HeaderSize, expected.Ptr + HeaderSize, now.Count - HeaderSize - 4) == 0, "restored world re-saves the same state");
	}

	private static void Save(PhysicsWorld world, List<uint8> output)
	{
		output.Resize(world.StateSize);
		world.SaveState(output);
	}

	private static void FlipBit(ref float value)
	{
		*(uint32*)&value ^= 1;
	}

	private static void Diagnostics()
	{
		PhysicsWorld world = scope .(0);
		Scene scene = Build(world);
		for (int i < 20)
			world.Step();

		List<uint8> before = scope .();
		List<uint8> after = scope .();
		Save(world, before);
		String field = scope .();
		int index;
		Check(PhysicsWorld.DiffState(before, before, field, out index) == .Same && field.IsEmpty, "identical states");
		Check(PhysicsWorld.DiffState(before, .(), field, out index) == .Invalid, "invalid input");

		// A separately built peer differs only in tokens, which are ignored.
		PhysicsWorld peer = scope .(0);
		Build(peer);
		for (int i < 20)
			peer.Step();
		Save(peer, after);
		StateDiffKind kind = PhysicsWorld.DiffState(before, after, field, out index);
		Check(kind == .Same, scope $"peer matches: {kind} {field} {index}");

		SubsystemHashes clean = world.ComputeSubsystemHashes();
		int ball = (int)scene.ball.index;
		FlipBit(ref world.[Friend]storage.velocities[ball].x);
		Save(world, after);
		kind = PhysicsWorld.DiffState(before, after, field, out index);
		Check(kind == .Body && index == ball && field == "velocities", scope $"one-bit body perturbation named: {kind} {field} {index}");
		SubsystemHashes dirty = world.ComputeSubsystemHashes();
		Check(dirty.bodies != clean.bodies && dirty.shapes == clean.shapes && dirty.joints == clean.joints
			&& dirty.pairs == clean.pairs, "only the body hash moved");
		FlipBit(ref world.[Friend]storage.velocities[ball].x);

		FlipBit(ref world.[Friend]joints.revoluteJoints[0].pointImpulse.y);
		Save(world, after);
		kind = PhysicsWorld.DiffState(before, after, field, out index);
		Check(kind == .Joint && index == (int)scene.hinge.index && field.StartsWith("revoluteJoints.pointImpulse"), scope $"joint field named: {kind} {field} {index}");
		Check(world.ComputeSubsystemHashes().joints != clean.joints, "joint hash moved");
		FlipBit(ref world.[Friend]joints.revoluteJoints[0].pointImpulse.y);

		world.gravity = .(0.0f, -5.0f);
		Save(world, after);
		kind = PhysicsWorld.DiffState(before, after, field, out index);
		Check(kind == .Settings && field == "worldGravity", scope $"setting named: {kind} {field}");
	}

	// Awake: stacks of ten crates that may not sleep. Resting: single circles.
	private static void Cost(int bodies, bool resting)
	{
		PhysicsWorld world = scope .(0);
		world.gravity = .(0.0f, -10.0f);
		int columns = resting ? bodies : bodies / 10;
		Rigidbody ground = world.AddBody(.(0.0f, -1.0f), isStatic: true);
		ground.AddBoxShape(columns * 1.5f + 10.0f, 1.0f);
		for (int i < bodies)
		{
			Rigidbody crate = world.AddBody(.((i % columns - columns / 2) * 1.5f, (i / columns) * 1.01f));
			if (resting)
				crate.AddCircleShape(0.5f);
			else
			{
				crate.AddBoxShape(1.0f, 1.0f);
				world.SetAllowSleep(crate.id, false);
			}
		}
		for (int i < (resting ? 120 : 10))
			world.Step();

		SnapshotRing ring = scope .(Rewind + 1);
		Stopwatch watch = scope .();
		uint64[] hashes = scope uint64[Rewind + 1];
		double saveMs = 0;
		// Two laps so the ring's buffers are warm when timed.
		for (int tick < (Rewind + 1) * 2)
		{
			watch.Restart();
			ring.Save(world);
			saveMs += watch.Elapsed.TotalMilliseconds;
			if (tick >= Rewind + 1)
				hashes[tick - Rewind - 1] = world.ComputeStateHash();
			world.Step();
		}
		int asleep = 0;
		for (int i < world.[Friend]storage.flags.Count)
			asleep += world.[Friend]storage.flags[i].HasFlag(.IsSleeping) ? 1 : 0;
		Check(resting ? asleep == bodies : asleep == 0, scope $"{bodies}: {asleep} asleep");
		int stored = ring.StoredBytes;
		int stateBytes = world.StateSize;
		uint64 from = ring.OldestTick;

		watch.Restart();
		bool restored = ring.Restore(world, from);
		double restoreMs = watch.Elapsed.TotalMilliseconds;
		Check(restored && world.ComputeStateHash() == hashes[0], scope $"{bodies}: restore");

		watch.Restart();
		for (int i < Rewind)
			world.Step();
		double resimMs = watch.Elapsed.TotalMilliseconds;
		Check(world.ComputeStateHash() == hashes[Rewind], scope $"{bodies}: resimulation");

		Console.WriteLine(scope $"cost {bodies} bodies ({(resting ? "asleep" : "awake")}): state {stateBytes / 1024} KiB, save {saveMs / ((Rewind + 1) * 2):F2} ms, restore {Rewind} back {restoreMs:F2} ms, resim {Rewind} ticks {resimMs:F2} ms, ring of {Rewind + 1} {stored / 1024} KiB");
	}
}
