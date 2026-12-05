using System;
using System.Collections;
using System.IO;
using Stampede2D;
using Stampede2D.Bodies;

namespace Example;

static class DebugReplayTests
{
	private const float Dt = 1.0f / 60.0f;
	private const uint64 Seed = 23;
	private static int checks;
	private static int failures;

	private class HostData : ICheckpointPayload
	{
		public uint8 value;
		public uint32 PayloadId => 23;
		public uint32 PayloadVersion => 1;
		public void Save(List<uint8> output) => output.Add(value);
		public bool Validate(Span<uint8> data) => data.Length == 1;
		public void Apply(Span<uint8> data) => value = data[0];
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

	private static Rigidbody CreateFixture(PhysicsWorld world)
	{
		world.useWorldBounds = false;
		world.gravity = .(0.0f, -12.0f);
		for (float side in float[2](-1.0f, 1.0f))
			world.AddBody(.(side * 0.55f, 0.0f), isStatic: true).AddBoxShape(0.1f, 4.0f, restitution: 1.0f, friction: 0.0f);
		world.AddBody(.(37.0f, -0.5f), isStatic: true).AddBoxShape(62.0f, 1.0f);
		for (int i < 20)
			world.AddBody(.(8.0f + 3.0f * i, 0.49f)).AddBoxShape(1.0f, 1.0f);
		let ball = world.AddBody(.Zero);
		ball.AddCircleShape(0.1f, restitution: 1.0f, friction: 0.0f);
		world.Step(Dt);
		world.QueueCommand(PhysicsCommand.SetVelocity(ball.id, .(600.0f, 0.0f), world.TickCount, 99));
		return ball;
	}

	private static void Format(PhysicsWorld world, String output)
	{
		CcdWitness[PhysicsWorld.MaxCcdWitnesses] witnesses = default;
		int count = world.GetStepDebug(witnesses, let stats);
		output.AppendF(scope $"debug replay tick={stats.tick} hash={world.ComputeStateHash()} casts={stats.toiCasts} iterations={stats.toiIterations} iterationLimits={stats.toiIterationLimits} impacts={stats.impacts} unresolved={stats.unresolved} impactLimit={stats.impactLimit} dropped={stats.droppedWitnesses}\n");
		output.AppendF(scope $"solver points={stats.contactPoints} jointRows={stats.jointRows} blocks={stats.blocks} colors={stats.colors} normalError={stats.maxNormalVelocityError} penetration={stats.maxPenetrationBeyondSlop}\n");
		for (int i < count)
		{
			let w = witnesses[i];
			output.AppendF(scope $"TOI {w.fraction} bodies={w.bodySlotA}/{w.generationA},{w.bodySlotB}/{w.generationB} shapes={w.shapeSlotA}:{w.partA},{w.shapeSlotB}:{w.partB} confirmed={w.confirmed} applied={w.appliedImpact} impactLimit={w.impactLimit} geometry={w.hasGeometry} A=({w.pointA.x},{w.pointA.y}) B=({w.pointB.x},{w.pointB.y}) normal=({w.normal.x},{w.normal.y})\n");
		}
	}

	public static int WriteFixture(StringView path)
	{
		PhysicsWorld world = scope .(0);
		CreateFixture(world);
		List<uint8> data = scope .();
		if (world.SaveReplayCapture(data, Dt, Seed) != .Ok || File.WriteAll(path, data) case .Err)
		{
			Console.WriteLine("Could not write replay fixture.");
			return 1;
		}
		return 0;
	}

	public static int Reproduce(StringView path)
	{
		FileStream file = scope .();
		if (file.Open(path, .Read) case .Err)
		{
			Console.WriteLine("Could not open replay capture.");
			return 1;
		}
		int64 size = file.Length;
		if (size <= 0 || size > PhysicsWorld.MaxReplayCaptureBytes)
		{
			Console.WriteLine("Replay capture size is out of range.");
			return 1;
		}
		List<uint8> bytes = scope .();
		if (file.ReadBytesSized32((int)size, bytes) case .Err || bytes.Count != size)
		{
			Console.WriteLine("Could not read the complete replay capture.");
			return 1;
		}
		PhysicsWorld world = scope .(0);
		let restored = world.RestoreReplayCapture(bytes, let info);
		if (restored != .Ok)
		{
			Console.WriteLine(scope $"Replay capture restore failed ({restored}).");
			return 1;
		}
		Console.WriteLine(scope $"Stampede2D {Stampede2D.Version.Text} capture v{PhysicsWorld.ReplayCaptureVersion} seed={info.seed} startTick={info.checkpoint.tick} config={info.checkpoint.configFingerprint} dt={info.deltaTime}");
		world.ConfigureStepDebug(PhysicsWorld.MaxCcdWitnesses);
		world.Step(info.deltaTime);
		String trace = scope .();
		Format(world, trace);
		Console.Write(trace);
		return 0;
	}

	private static void PassContact(ref ContactModification modification)
	{
	}

	private static void ReplayAndWitnesses()
	{
		PhysicsWorld source = scope .(0);
		let ball = CreateFixture(source);
		HostData host = scope .() { value = 81 };
		ICheckpointPayload[1] hooks = .(host);
		source.hostBehaviorId = 777;
		source.reportFixedPairs = true;
		ContactFilterFunc filter = scope => PassContact;
		source.SetContactFilter(filter, 31);
		List<uint8> data = scope .();
		Check(source.SaveReplayCapture(data, float.NaN, Seed, hooks) == .Corrupt && data.IsEmpty, "invalid step duration");
		Check(source.SaveReplayCapture(data, Dt, Seed, hooks) == .Ok, "save with a pending command and host data");
		Check(PhysicsWorld.ReadReplayCaptureInfo(data, let saved) == .Ok && saved.seed == Seed && saved.deltaTime == Dt
			&& saved.checkpoint.tick == 1 && saved.checkpoint.configFingerprint == source.ComputeConfigFingerprint()
			&& saved.hostBehaviorId == 777 && saved.reportFixedPairs && saved.checkpoint.hasFilter
			&& saved.checkpoint.filterId == 31, "capture metadata");

		source.Step(Dt);
		uint64 silentHash = source.ComputeStateHash();
		Check(source.GetStepDebug(default, let disabled) == 0 && disabled.tick == 0, "disabled by default");

		String expected = scope .();
		for (int32 workers in int32[2](0, 4))
		{
			PhysicsWorld world = scope .(workers);
			Check(world.RestoreReplayCapture(data, let mismatch, hooks) == .ConfigMismatch && host.value == 81,
				"host configuration must match");
			world.hostBehaviorId = saved.hostBehaviorId;
			world.reportFixedPairs = saved.reportFixedPairs;
			uint64 beforeRestore = world.ComputeStateHash();
			Check(world.RestoreReplayCapture(data, let filterMismatch, hooks) == .FilterMismatch
				&& world.ComputeStateHash() == beforeRestore, "missing filter leaves world untouched");
			world.SetContactFilter(filter, saved.checkpoint.filterId);
			Check(world.RestoreReplayCapture(data, let missing) == .MissingPayloadHandler
				&& world.ComputeStateHash() == beforeRestore, "missing payload leaves world untouched");
			host.value = 0;
			Check(world.RestoreReplayCapture(data, let restored, hooks) == .Ok && host.value == 81
				&& world.GetPendingCommandCount() == 1 && restored.checkpoint.tick == world.TickCount, "restore with matching hook");
			Check(world.ConfigureStepDebug(PhysicsWorld.MaxCcdWitnesses)
				&& !world.ConfigureStepDebug(PhysicsWorld.MaxCcdWitnesses + 1), "bounded buffer configuration");
			world.Step(restored.deltaTime);
			Check(world.ComputeStateHash() == silentHash, "instrumentation preserves state and queued command result");
			world.GetCcdDiagnostics(let impacts, let unresolved, let exhausted, let first);
			CcdWitness[PhysicsWorld.MaxCcdWitnesses] witnesses = default;
			int count = world.GetStepDebug(witnesses, let stats);
			Check(count == impacts + 1 && count == PhysicsWorld.MaxCcdWitnesses && exhausted && stats.impactLimit
				&& unresolved == 0 && stats.unresolved == 0 && stats.impacts == impacts && stats.droppedWitnesses == 0, "all ricochet cutoffs including the capped encounter");
			Check(stats.tick == world.TickCount && stats.toiCasts >= (uint64)count
				&& stats.toiIterations >= stats.toiCasts && stats.toiIterationLimits == 0, "linear TOI work");
			Check(stats.contactPoints == world.GetSolverConstraintCount() && stats.contactPoints == 40
				&& stats.blocks == 20 && stats.colors == 1 && stats.jointRows == 0
				&& stats.maxNormalVelocityError >= 0.0f && stats.maxNormalVelocityError < 0.001f
				&& stats.maxPenetrationBeyondSlop > 0.0f && stats.maxPenetrationBeyondSlop < 0.005f, "resting box solver statistics");
			double previous = 0.0;
			for (int i < count)
			{
				CcdWitness w = witnesses[i];
				bool rightWall = i % 2 == 0;
				float side = rightWall ? 1.0f : -1.0f;
				Check(w.fraction > previous && w.fraction < 1.0 && w.confirmed && w.hasGeometry
					&& w.bodySlotA == (rightWall ? 1 : 0) && w.bodySlotB == ball.id.index
					&& w.appliedImpact == (i < impacts) && w.impactLimit == (i == impacts) && w.normal.x * side > 0.99f
					&& Math.Abs(w.pointA.x - side * 0.5f) < 0.012f
					&& Math.Abs(w.pointB.x - side * 0.5f) < 0.012f, "witness order, orientation and analytic wall face");
				previous = w.fraction;
			}
			Check(witnesses[0].fraction == first && Math.Abs(first * Dt - 0.4 / 600.0) <= 0.0101 / 600.0,
				"first TOI matches analytic circle/face impact within existing allowance");
			CcdWitness[1] prefix = default;
			Check(world.GetStepDebug(prefix, let prefixStats) == count && prefix[0].fraction == first
				&& prefixStats.tick == stats.tick, "short copy returns retained count and first witness");

			String trace = scope .();
			Format(world, trace);
			if (workers == 0)
				expected.Append(trace);
			else
				Check(trace == expected, "full ordered output matches across workers");

			Check(world.RestoreReplayCapture(data, let replay, hooks) == .Ok && world.ConfigureStepDebug(1), "resize capture");
			world.Step(replay.deltaTime);
			Check(world.GetStepDebug(prefix, let small) == 1 && small.droppedWitnesses == count - 1
				&& small.impactLimit && prefix[0].fraction == first && world.ComputeStateHash() == silentHash,
				"bounded overflow retains earliest witness and summary");
			Check(world.ConfigureStepDebug(0), "disable diagnostics");
			Check(world.GetStepDebug(default, let off) == 0 && off.tick == 0, "cleared on disable");
		}
		Console.Write(expected);

		uint64 original = source.ComputeStateHash();
		Span<uint8> bytes = data;
		Check(source.RestoreReplayCapture(bytes.Slice(0, bytes.Length - 1), let truncated, hooks) == .BadHeader, "truncation refused");
		data[4] ^= 1;
		Check(source.RestoreReplayCapture(data, let badVersion, hooks) == .UnsupportedVersion, "capture version mismatch");
		data[4] ^= 1;
		data[12] ^= 1;
		Check(source.RestoreReplayCapture(data, let badEngine, hooks) == .UnsupportedVersion, "engine version mismatch");
		data[12] ^= 1;
		data[data.Count - 1] ^= 1;
		Check(source.RestoreReplayCapture(data, let corrupt, hooks) == .BadHeader && source.ComputeStateHash() == original
			&& host.value == 81, "corruption leaves world and host untouched");
	}

	private static void AngularLimits()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;
		world.gravity = .Zero;
		world.ConfigureStepDebug(1);
		let bar = world.AddBody(.Zero);
		bar.AddBoxShape(4.0f, 0.1f);
		bar.angularDamping = 0.0f;
		bar.angularVelocity = 128.0f * Math.PI_f / Dt;
		world.AddBody(.(1.49f, 1.49f), isStatic: true).AddCircleShape(0.1f);
		world.Step(Dt);
		CcdWitness[1] witness = default;
		Check(world.GetStepDebug(witness, let stats) == 1 && stats.toiCasts == 1 && stats.toiIterations == 32
			&& stats.toiIterationLimits == 1 && !stats.impactLimit && !witness[0].confirmed
			&& !witness[0].hasGeometry && !witness[0].appliedImpact && stats.unresolved == 1 && witness[0].fraction > 0.0 && witness[0].fraction < 1.0,
			"angular iteration cap reports a safe cutoff without contact geometry");
	}

	private static void WarmAllocations()
	{
#if BF_PLATFORM_LINUX
		PhysicsWorld world = scope .(0);
		let ball = CreateFixture(world);
		world.ConfigureStepDebug(PhysicsWorld.MaxCcdWitnesses);
		for (int i < 100)
		{
			ball.position = .Zero;
			ball.velocity = .(600.0f, 0.0f);
			world.Step(Dt);
		}
		int witnesses = 0;
		HeapCounter.Start();
		for (int i < 100)
		{
			ball.position = .Zero;
			ball.velocity = .(600.0f, 0.0f);
			world.Step(Dt);
			witnesses += world.GetStepDebug(default, let stats);
		}
		HeapCounter.Stop();
		Check(HeapCounter.Allocations == 0 && witnesses == 100 * PhysicsWorld.MaxCcdWitnesses,
			scope $"warmed CCD steps retain {witnesses} witnesses with {HeapCounter.Allocations} heap calls");
		Console.WriteLine(scope $"debug replay warmed CCD: {witnesses} witnesses, {HeapCounter.Allocations} heap calls");
#endif
	}

	public static int Run()
	{
		checks = 0;
		failures = 0;
		ReplayAndWitnesses();
		AngularLimits();
		WarmAllocations();
		Console.WriteLine(scope $"debug replay: {checks - failures}/{checks} checks passed");
		return failures == 0 ? 0 : 1;
	}
}
