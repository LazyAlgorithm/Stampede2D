using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Globals;
using Stampede2D.Serialization;

namespace Example;

// Configuration fingerprint: encoding, sensitivity per option, worker and
// save/restore parity. Run with `Example --test-config-fingerprint`.
public static class ConfigFingerprintTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		Encoding();
		Options();
		HostOwned();
		WorkersAndRestore();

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

	private static void Put(List<uint8> bytes, uint64 value, int count)
	{
		for (int i < count)
			bytes.Add((uint8)(value >> (i * 8)));
	}

	// The documented version 5 layout of a default world, written out by hand.
	private static void Encoding()
	{
		List<uint8> bytes = scope .();
		Put(bytes, 5, 4);
		Put(bytes, (uint64)Stampede2D.Version.Major, 4);
		Put(bytes, (uint64)Stampede2D.Version.Minor, 4);
		Put(bytes, (uint64)Stampede2D.Version.Patch, 4);
		Put(bytes, 6, 4); // state version
		Put(bytes, 26, 4); // snapshot format
		Put(bytes, 0, 4); // gravity x
		Put(bytes, 0xC11CF5C3, 4); // -9.81
		Put(bytes, 0x3C888889, 4); // 1/60
		Put(bytes, 1, 1); // useWorldBounds
		Put(bytes, 1, 1); // Unbounded
		Put(bytes, 0, 4);
		Put(bytes, 0, 4);
		Put(bytes, 0x41800000, 4); // 16
		Put(bytes, 0x41400000, 4); // 12
		Put(bytes, 0x47C35000, 4); // 100000
		Put(bytes, 8, 4);
		Put(bytes, 3, 4);
		Put(bytes, 1, 4);
		Put(bytes, 0, 4); // contactHertz
		Put(bytes, 0x41200000, 4); // 10
		Put(bytes, 0x3E4CCCCD, 4); // 0.2
		Put(bytes, 0x3E800000, 4); // 0.25
		Put(bytes, 0x3E4CCCCD, 4); // 0.2
		Put(bytes, 0x3D4CCCCD, 4); // 0.05
		Put(bytes, 0x3D4CCCCD, 4); // 0.05
		Put(bytes, 0, 4); // speculativeDistance
		Put(bytes, 0, 1); // internalEdgeRemoval
		Put(bytes, 0, 1); // fixedOnlyAutomaticCcd
		Put(bytes, 0, 1); // reportFixedPairs
		Put(bytes, 0, 1); // no filter
		Put(bytes, 0, 8); // filter id
		Put(bytes, 0, 8); // host id
		Put(bytes, 0, 1); // soft bodies disabled
		Put(bytes, 0, 1); // fluids disabled

		uint64 expected = 0xCBF29CE484222325UL;
		for (uint8 value in bytes)
			expected = (expected ^ value) &* 0x100000001B3UL;

		PhysicsWorld world = scope .(0);
		Check(world.ComputeConfigFingerprint() == expected, "default world matches the version 5 layout");

		world.gravity = .(-0.0f, -9.81f);
		Check(world.ComputeConfigFingerprint() == expected, "-0 and +0 encode alike");

		world.maxCoordinate = BitConverter.Convert<uint32, float>(0x7FC00000);
		uint64 quiet = world.ComputeConfigFingerprint();
		world.maxCoordinate = BitConverter.Convert<uint32, float>(0xFFC00001);
		Check(world.ComputeConfigFingerprint() == quiet && quiet != expected, "every NaN encodes alike");
	}

	// Each option alone must move the fingerprint, and never the state hash.
	private static void Options()
	{
		PhysicsWorld world = scope .(0);
		world.AddBody(.(1.0f, 2.0f)).AddCircleShape(0.5f);
		uint64 stateHash = world.ComputeStateHash();
		List<uint64> seen = scope .();
		seen.Add(world.ComputeConfigFingerprint());

		void Changed(StringView name)
		{
			uint64 value = world.ComputeConfigFingerprint();
			Check(!seen.Contains(value), scope $"{name} changes the fingerprint");
			Check(world.ComputeStateHash() == stateHash, scope $"{name} leaves the state hash");
			seen.Add(value);
		}

		void Solver(StringView name, delegate void(ref SolverSettings) edit)
		{
			SolverSettings settings = .();
			edit(ref settings);
			Check(world.SetSolverSettings(settings), scope $"{name} accepted");
			Changed(name);
			world.SetSolverSettings(.());
			Check(world.ComputeConfigFingerprint() == seen[0], scope $"{name} reverts");
		}

		world.gravity = .(1.0f, -9.81f); Changed("gravity.x");
		world.gravity = .(0.0f, -10.0f); Changed("gravity.y");
		world.gravity = .(0.0f, PhysicsSettings.GravityConstant);
		world.fixedDeltaTime = 1.0f / 120.0f; Changed("fixedDeltaTime");
		world.fixedDeltaTime = PhysicsSettings.DeltaTime;
		world.useWorldBounds = false; Changed("useWorldBounds");
		world.useWorldBounds = true;
		world.worldBoundsMode = .Clamp; Changed("worldBoundsMode");
		world.worldBoundsMode = .Unbounded;
		world.worldBounds.min.x = -1.0f; Changed("worldBounds.min.x");
		world.worldBounds.min.x = 0.0f;
		world.worldBounds.min.y = -1.0f; Changed("worldBounds.min.y");
		world.worldBounds.min.y = 0.0f;
		world.worldBounds.max.x = 17.0f; Changed("worldBounds.max.x");
		world.worldBounds.max.x = 16.0f;
		world.worldBounds.max.y = 13.0f; Changed("worldBounds.max.y");
		world.worldBounds.max.y = 12.0f;
		world.maxCoordinate = 5000.0f; Changed("maxCoordinate");
		world.maxCoordinate = 100000.0f;
		Check(world.ComputeConfigFingerprint() == seen[0], "world options revert");

		Solver("velocityIterations", scope (s) => { s.velocityIterations = 9; });
		Solver("positionIterations", scope (s) => { s.positionIterations = 4; });
		Solver("subSteps", scope (s) => { s.subSteps = 2; });
		Solver("contactHertz", scope (s) => { s.contactHertz = 30.0f; });
		Solver("contactDampingRatio", scope (s) => { s.contactDampingRatio = 9.0f; });
		Solver("maxCorrection", scope (s) => { s.maxCorrection = 0.3f; });
		Solver("restitutionThreshold", scope (s) => { s.restitutionThreshold = 0.5f; });
		Solver("jointRecovery", scope (s) => { s.jointRecovery = 0.3f; });
		Solver("linearSleepThreshold", scope (s) => { s.linearSleepThreshold = 0.1f; });
		Solver("angularSleepThreshold", scope (s) => { s.angularSleepThreshold = 0.1f; });
		Solver("speculativeDistance", scope (s) => { s.speculativeDistance = 0.01f; });
		Solver("internalEdgeRemoval", scope (s) => { s.internalEdgeRemoval = true; });

		world.fixedOnlyAutomaticCcd = true; Changed("fixedOnlyAutomaticCcd");
		world.fixedOnlyAutomaticCcd = false;
		world.reportFixedPairs = true; Changed("reportFixedPairs");
		world.reportFixedPairs = false;
		world.hostBehaviorId = 7; Changed("hostBehaviorId");
		world.hostBehaviorId = 7UL << 32; Changed("hostBehaviorId high word");
		world.hostBehaviorId = 0;
		Check(world.ComputeConfigFingerprint() == seen[0], "policies revert");

		world.broadphaseKind = .SAP;
		Check(world.ComputeConfigFingerprint() == seen[0], "broadphase kind is not configuration");
	}

	private static void HostOwned()
	{
		PhysicsWorld world = scope .(0);
		PhysicsWorld peer = scope .(0);
		uint64 plain = world.ComputeConfigFingerprint();
		ContactFilterFunc first = scope (modification) => {};
		ContactFilterFunc second = scope (modification) => {};

		world.SetContactFilter(first);
		Check(world.ComputeConfigFingerprint() != plain, "an unnamed filter is detected");
		world.SetContactFilter(first, 11);
		peer.SetContactFilter(second, 11);
		Check(world.ComputeConfigFingerprint() == peer.ComputeConfigFingerprint(), "the id, not the delegate, is hashed");
		peer.SetContactFilter(second, 12);
		Check(world.ComputeConfigFingerprint() != peer.ComputeConfigFingerprint(), "filter ids differ");
		world.SetContactFilter(null, 11);
		Check(world.ComputeConfigFingerprint() == plain, "no filter, no id");
	}

	private static void Configure(PhysicsWorld world)
	{
		world.gravity = .(0.5f, -12.0f);
		world.fixedDeltaTime = 1.0f / 90.0f;
		world.SetWorldBounds(40.0f, 30.0f);
		world.maxCoordinate = 4000.0f;
		world.SetSolverSettings(.HighQuality);
		world.fixedOnlyAutomaticCcd = true;
	}

	private static void Build(PhysicsWorld world)
	{
		world.AddBody(.(5.0f, 0.5f), isStatic: true).AddBoxShape(10.0f, 1.0f);
		for (int i < 24)
			world.AddBody(.(2.0f + (i % 6) * 0.9f, 2.0f + (i / 6) * 0.9f)).AddBoxShape(0.8f, 0.8f);
	}

	private static void WorkersAndRestore()
	{
		PhysicsWorld inlined = scope .(0);
		PhysicsWorld threaded = scope .(4);
		for (PhysicsWorld world in PhysicsWorld[](inlined, threaded))
		{
			Configure(world);
			world.reportFixedPairs = true;
			world.hostBehaviorId = 42;
			Build(world);
		}
		threaded.broadphaseKind = .SAP;
		uint64 fingerprint = inlined.ComputeConfigFingerprint();
		Check(threaded.ComputeConfigFingerprint() == fingerprint, "worker count does not matter");
		for (int tick < 120)
		{
			inlined.Step();
			threaded.Step();
		}
		threaded.SetWorkerCount(2);
		Check(inlined.ComputeConfigFingerprint() == fingerprint && threaded.ComputeConfigFingerprint() == fingerprint, "stepping does not matter");
		Check(inlined.ComputeStateHash() == threaded.ComputeStateHash(), "equal fingerprints, equal states");

		List<uint8> saved = scope .();
		saved.Count = inlined.StateSize;
		Check(inlined.SaveState(saved) == saved.Count, "saved");

		PhysicsWorld restored = scope .(2);
		Check(restored.RestoreState(saved), "restored");
		Check(restored.ComputeConfigFingerprint() != fingerprint, "host-owned settings are not restored");
		restored.reportFixedPairs = true;
		restored.hostBehaviorId = 42;
		Check(restored.ComputeConfigFingerprint() == fingerprint, "saved configuration survives restore");

		restored.gravity = .(0.0f, 0.0f);
		saved[saved.Count - 1] ^= 1;
		uint64 edited = restored.ComputeConfigFingerprint();
		Check(!restored.RestoreState(saved) && restored.ComputeConfigFingerprint() == edited, "rejected restore keeps the configuration");
	}
}
