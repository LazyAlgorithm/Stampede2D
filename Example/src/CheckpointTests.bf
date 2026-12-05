using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Example;

// Headless checks for the replay checkpoint. Run with `Example --test-checkpoint`.
// The digest line must match between builds (threads and STAMPEDE_NO_THREADS).
public static class CheckpointTests
{
	private const int Warmup = 30;
	private const int Ticks = 120;
	private const float Dt = 1.0f / 60.0f;
	private static int checks;
	private static int failures;

	private struct Scene
	{
		public BodyId ball;
		public BodyId weight;
		public BodyId doomed;
		public JointId breakable;
		public JointId queued;
	}

	// Stands for gameplay state that steers the simulation.
	private class Gameplay : ICheckpointPayload
	{
		public uint32 score;
		public uint32 version = 3;
		public int applied;

		public uint32 PayloadId => 7;
		public uint32 PayloadVersion => version;

		public void Save(List<uint8> output)
		{
			for (int i < 4)
				output.Add((uint8)(score >> (i * 8)));
		}

		public bool Validate(Span<uint8> data) => data.Length == 4;

		public void Apply(Span<uint8> data)
		{
			score = 0;
			for (int i < 4)
				score |= (uint32)data[i] << (i * 8);
			applied++;
		}
	}

	private class Host
	{
		public CharacterController2D character = .();
		public float fall;
		public Gameplay gameplay = new .() ~ delete _;
		public CharacterCheckpoint characterHook ~ delete _;
		public ICheckpointPayload[] hooks ~ delete _;

		public this()
		{
			characterHook = new .(1, &character);
			hooks = new ICheckpointPayload[](characterHook, gameplay);
		}
	}

	public static int Run()
	{
		checks = 0;
		failures = 0;

		Replay();
		Rejection();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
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

	private static Scene Build(PhysicsWorld world, Host host)
	{
		Scene scene = .();
		Rigidbody ground = world.AddBody(.(0.0f, -1.0f), isStatic: true);
		ground.AddBoxShape(40.0f, 1.0f);
		for (int i < 4)
			world.AddBody(.(-3.0f, 0.1f + i * 1.01f)).AddBoxShape(1.0f, 1.0f);

		Rigidbody ball = world.AddBody(.(2.0f, 3.0f));
		ball.AddCircleShape(0.4f);
		scene.ball = ball.id;
		world.SetShapeSensor(world.AddBody(.(2.0f, 1.0f), isStatic: true).AddCircleShape(0.8f), true);

		Rigidbody weight = world.AddBody(.(6.0f, 4.0f), mass: 5.0f);
		weight.AddCircleShape(0.3f);
		scene.weight = weight.id;
		Rigidbody doomed = world.AddBody(.(9.0f, 2.0f));
		doomed.AddCircleShape(0.3f);
		scene.doomed = doomed.id;

		host.character.position = .(-8.0f, 0.82f);
		for (int i < Warmup)
			Tick(world, host);

		// Breaks on its first solved tick, so its destroy command is pending at the save.
		DistanceJointDef rope = .Default();
		rope.bodyA = scene.weight;
		rope.bodyB = BodyId.Invalid;
		rope.worldAnchorB = .(6.0f, 6.0f);
		rope.breakable = true;
		rope.breakForce = 0.001f;
		scene.breakable = world.ReserveJointSlot();
		world.QueueCommand(PhysicsCommand.CreateJoint(rope, scene.breakable, world.TickCount, 1));

		// Pending at the save and due during the replay, some sharing a tick.
		uint64 now = world.TickCount;
		scene.queued = world.ReserveJointSlot();
		DistanceJointDef late = .Default();
		late.bodyA = scene.ball;
		late.bodyB = BodyId.Invalid;
		late.worldAnchorB = .(2.0f, 6.0f);
		world.QueueCommand(PhysicsCommand.CreateJoint(late, scene.queued, now + 40, 5));
		world.QueueCommand(PhysicsCommand.ApplyImpulse(scene.ball, .(1.0f, 4.0f), now + 20, 3));
		world.QueueCommand(PhysicsCommand.SetVelocity(scene.ball, .(-2.0f, 1.0f), now + 20, 2));
		world.QueueCommand(PhysicsCommand.DestroyBody(scene.doomed, now + 60, 4));
		world.QueueCommand(PhysicsCommand.DestroyJoint(scene.queued, now + 90, 6));
		Tick(world, host);
		return scene;
	}

	// Gameplay state feeds back into the world, so a missed payload changes hashes.
	private static void Tick(PhysicsWorld world, Host host)
	{
		world.Step(Dt);
		host.fall = host.character.grounded ? 0.0f : host.fall - 9.81f * Dt;
		host.character.Move(world, .(2.0f, host.fall), Dt);
		host.gameplay.score++;
		if (host.gameplay.score % 25 == 0)
			world.QueueCommand(PhysicsCommand.ApplyTorque(default, 0.0f, world.TickCount, host.gameplay.score));
	}

	private static uint64 Mix(uint64 hash, uint64 value) => PhysicsMath.Fnv1aHash(hash, value);

	// One digest per tick over state, queue, events and host state.
	private static void Trace(PhysicsWorld world, Host host, List<uint64> trace, ref int pairEvents, ref int breaks)
	{
		trace.Clear();
		for (int i < Ticks)
		{
			Tick(world, host);
			uint64 hash = Mix(world.ComputeStateHash(), (uint64)world.GetPendingCommandCount());
			PairEvent[32] pairs = default;
			int count = world.PairEvents(pairs);
			pairEvents += count;
			hash = Mix(hash, (uint64)count);
			for (int e < Math.Min(count, pairs.Count))
			{
				hash = Mix(hash, ((uint64)pairs[e].bodyA << 32) | pairs[e].bodyB);
				hash = Mix(hash, (pairs[e].started ? 1UL : 0) | (pairs[e].removed ? 2UL : 0) | (pairs[e].isSensor ? 4UL : 0));
			}
			JointBreakEvent[4] broken = default;
			int breakCount = world.JointBreakEvents(broken);
			breaks += breakCount;
			hash = Mix(hash, (uint64)breakCount);
			for (int e < Math.Min(breakCount, broken.Count))
				hash = Mix(hash, broken[e].joint.index);
			hash = PhysicsMath.Fnv1aHash(hash, host.character.position.x);
			hash = PhysicsMath.Fnv1aHash(hash, host.character.position.y);
			trace.Add(Mix(hash, host.gameplay.score));
		}
	}

	private static bool Same(List<uint64> a, List<uint64> b)
	{
		if (a.Count != b.Count)
			return false;
		for (int i < a.Count)
			if (a[i] != b[i])
				return false;
		return true;
	}

	private static void Replay()
	{
		PhysicsWorld world = scope .(0);
		Host host = scope .();
		Scene scene = Build(world, host);

		List<uint8> checkpoint = scope .();
		uint64 tick = world.TickCount;
		uint64 hash = world.ComputeStateHash();
		uint64 queueHash = world.ComputeSubsystemHashes().queue;
		int pending = world.GetPendingCommandCount();
		Check(pending == 6, scope $"five host commands and one joint break pending: {pending}");
		Check(world.SaveCheckpoint(checkpoint, 1234, host.hooks) == .Ok, "save");
		Check(PhysicsWorld.ReadCheckpointInfo(checkpoint, var info) == .Ok && info.tick == tick && info.sequence == 1234
			&& info.configFingerprint == world.ComputeConfigFingerprint() && !info.hasFilter, "envelope info");

		List<uint64> expected = scope .();
		int pairEvents = 0;
		int breaks = 0;
		Trace(world, host, expected, ref pairEvents, ref breaks);
		Check(pairEvents > 0 && !world.IsJointValid(scene.breakable) && world.GetPendingCommandCount() == 0,
			scope $"replayed span has events, a break and drains the queue ({pairEvents}, {breaks})");

		// Same world, after it moved on and gathered unrelated commands.
		world.QueueCommand(PhysicsCommand.SetVelocity(scene.ball, .(50.0f, 0.0f), world.TickCount + 3, 99));
		Check(world.RestoreCheckpoint(checkpoint, host.hooks) == .Ok, "rollback");
		Check(world.ComputeStateHash() == hash && world.TickCount == tick && world.GetPendingCommandCount() == pending
			&& world.ComputeSubsystemHashes().queue == queueHash, "state and queue restored");
		List<uint8> again = scope .();
		Check(world.SaveCheckpoint(again, 1234, host.hooks) == .Ok && again.Count == checkpoint.Count
			&& Internal.MemCmp(again.Ptr, checkpoint.Ptr, again.Count) == 0, "save after restore gives the same bytes");
		List<uint64> actual = scope .();
		Trace(world, host, actual, ref pairEvents, ref breaks);
		Check(Same(expected, actual), "rollback replays identically");

		// Fresh worlds and hosts with other worker counts.
		for (int32 workers in int32[?](0, 1, 2, 4, 7))
		{
			PhysicsWorld other = scope .(workers);
			Host otherHost = scope .();
			Check(other.RestoreCheckpoint(checkpoint, otherHost.hooks) == .Ok, scope $"fresh restore, {workers} workers");
			Trace(other, otherHost, actual, ref pairEvents, ref breaks);
			Check(Same(expected, actual), scope $"identical replay, {workers} workers");
		}

		uint64 digest = PhysicsMath.FnvOffsetBasis;
		for (uint64 value in expected)
			digest = Mix(digest, value);
		Console.WriteLine(scope $"checkpoint: {checkpoint.Count} bytes, {pending} pending, replay digest {digest}");
	}

	private static void Seal(List<uint8> data)
	{
		uint64 hash = 0xCBF29CE484222325UL;
		for (int i = 20; i < data.Count; i++)
			hash = (hash ^ data[i]) &* 0x100000001B3UL;
		for (int i < 4)
			data[8 + i] = (uint8)((uint64)data.Count >> (i * 8));
		for (int i < 8)
			data[12 + i] = (uint8)(hash >> (i * 8));
	}

	private static void Rejection()
	{
		PhysicsWorld world = scope .(0);
		Host host = scope .();
		Scene scene = Build(world, host);
		List<uint8> checkpoint = scope .();
		world.SaveCheckpoint(checkpoint, 0, host.hooks);
		for (int i < 10)
			Tick(world, host);

		uint64 hash = world.ComputeStateHash();
		uint64 queue = world.ComputeSubsystemHashes().queue;
		uint32 score = host.gameplay.score;
		Vector2D position = host.character.position;
		void Refused(Span<uint8> data, Span<ICheckpointPayload> hooks, CheckpointResult expected, StringView name)
		{
			CheckpointResult result = world.RestoreCheckpoint(data, hooks);
			Check(result == expected && world.ComputeStateHash() == hash && world.ComputeSubsystemHashes().queue == queue
				&& host.gameplay.score == score && host.gameplay.applied == 0 && host.character.position == position,
				scope $"{name}: {result}, expected {expected}, nothing changed");
		}

		List<uint8> bad = scope .();
		void Reset()
		{
			bad.Clear();
			bad.AddRange(checkpoint);
		}

		Refused(default, host.hooks, .BadHeader, "empty");
		Refused(.(checkpoint.Ptr, checkpoint.Count - 1), host.hooks, .BadHeader, "truncated");
		Reset();
		bad[bad.Count - 1] ^= 1;
		Refused(bad, host.hooks, .BadHeader, "flipped byte");
		Reset();
		bad[4]++;
		Refused(bad, host.hooks, .UnsupportedVersion, "version");
		Reset();
		bad.Add(0);
		Seal(bad);
		Refused(bad, host.hooks, .Corrupt, "trailing byte");
		Reset();
		bad[28]++; // envelope tick
		Seal(bad);
		Refused(bad, host.hooks, .Corrupt, "tick differs from state");

		// Layout: header 20, envelope 37, state length 4, state, command count.
		int stateLength = 0;
		for (int i < 4)
			stateLength |= (int)checkpoint[57 + i] << (i * 8);
		int commandCount = 61 + stateLength;
		Reset();
		bad[commandCount + 3] = 0x7F;
		Seal(bad);
		Refused(bad, host.hooks, .Corrupt, "huge command count");
		Reset();
		bad[commandCount + 4] = 0xFF; // first command's type
		Seal(bad);
		Refused(bad, host.hooks, .Corrupt, "unknown command type");
		Reset();
		bad[61 + 20] ^= 0x55; // inside the state, past its own checksum
		Seal(bad);
		Refused(bad, host.hooks, .Corrupt, "damaged state");

		// Every truncation, resealed, is refused without a trap.
		int accepted = 0;
		for (int length = 20; length < checkpoint.Count; length += 7)
		{
			bad.Clear();
			bad.AddRange(Span<uint8>(checkpoint.Ptr, length));
			Seal(bad);
			if (world.RestoreCheckpoint(bad, host.hooks) == .Ok)
				accepted++;
		}
		Check(accepted == 0 && world.ComputeStateHash() == hash, "resealed truncations refused");

		Refused(checkpoint, default, .MissingPayloadHandler, "no hooks");
		ICheckpointPayload[1] one = .(host.characterHook);
		Refused(checkpoint, one, .MissingPayloadHandler, "one hook missing");
		CharacterCheckpoint extra = scope .(9, &host.character);
		ICheckpointPayload[3] three = .(host.characterHook, host.gameplay, extra);
		Refused(checkpoint, three, .MissingPayload, "hook without data");
		ICheckpointPayload[3] twice = .(host.characterHook, host.gameplay, host.gameplay);
		Refused(checkpoint, twice, .DuplicatePayload, "duplicate hook");
		host.gameplay.version = 4;
		Refused(checkpoint, host.hooks, .PayloadVersionMismatch, "payload version");
		host.gameplay.version = 3;
		CharacterCheckpoint wrong = scope .(7, &host.character);
		ICheckpointPayload[2] swapped = .(host.characterHook, wrong);
		Refused(checkpoint, swapped, .PayloadVersionMismatch, "wrong hook type");

		ContactFilterFunc filter = scope (modification) => {};
		world.SetContactFilter(filter, 11);
		Refused(checkpoint, host.hooks, .FilterMismatch, "unexpected filter");
		List<uint8> filtered = scope .();
		world.SaveCheckpoint(filtered, 0, host.hooks);
		world.SetContactFilter(filter, 12);
		Refused(filtered, host.hooks, .FilterMismatch, "filter id");
		world.SetContactFilter(null);
		Refused(filtered, host.hooks, .FilterMismatch, "missing filter");
		world.hostBehaviorId = 5;
		Refused(checkpoint, host.hooks, .ConfigMismatch, "host behaviour id");
		world.hostBehaviorId = 0;
		world.reportFixedPairs = !world.reportFixedPairs;
		Refused(checkpoint, host.hooks, .ConfigMismatch, "reportFixedPairs");
		world.reportFixedPairs = !world.reportFixedPairs;
		int maxBytes = world.maxStateBytes;
		world.maxStateBytes = 64;
		Refused(checkpoint, host.hooks, .Corrupt, "state over maxStateBytes");
		List<uint8> unused = scope .();
		Check(world.SaveCheckpoint(unused) == .TooLarge && unused.IsEmpty, "save over maxStateBytes");
		world.maxStateBytes = maxBytes;
		Check(world.SaveCheckpoint(unused, 0, twice) == .DuplicatePayload && unused.IsEmpty, "save with duplicate hook");
		while (world.GetPendingCommandCount() <= PhysicsWorld.MaxCheckpointCommands)
			world.QueueCommand(PhysicsCommand.WakeBody(scene.ball, uint64.MaxValue));
		Check(world.SaveCheckpoint(unused) == .TooLarge && unused.IsEmpty, "save over the command limit");

		// Settings the state carries may differ before the restore: it replaces them.
		world.gravity = .(1.0f, -2.0f);
		Check(world.RestoreCheckpoint(checkpoint, host.hooks) == .Ok && host.gameplay.applied == 1
			&& world.gravity.x == 0.0f, "valid checkpoint still restores");
	}
}
