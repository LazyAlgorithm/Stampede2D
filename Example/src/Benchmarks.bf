using System;
using System.Collections;
using System.Diagnostics;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Joints;

namespace Example;

// Keep the shared scenes and measurement windows in sync with tools/bench_rapier.cpp.
public static class Benchmarks
{
	private const int Warmup = 60;
	private const int Frames = 240;
	private const int Samples = 5;
	private const int Characters = 100;
	private const int Rays = 1000;
	private const int Casts = 200;
	private const int Shots = 4;
	private const float Dt = 1.0f / 60.0f;

	private static readonly int32[4] WorkerCounts = .(0, 1, 4, 8);
	private static readonly String[8] Names = .("pyramid-1000", "circles-5000", "ragdolls-128", "tiles-100k", "queries", "characters-100", "rollback", "ccd-wall");

	private static BodyId AddBox(PhysicsWorld world, Vector2D position, float width, float height, bool isStatic = false)
	{
		BodyId body = world.CreateBody(position, 1.0f, isStatic, 1.0f, false, true);
		world.AddBoxShape(body, width, height, 0.0f, 0.4f);
		if (!isStatic)
			world.SetAllowSleep(body, false);
		return body;
	}

	private static BodyId AddCircle(PhysicsWorld world, Vector2D position, float radius, bool isStatic = false)
	{
		BodyId body = world.CreateBody(position, 1.0f, isStatic, 1.0f, false, true);
		world.AddCircleShape(body, radius, 0.0f, 0.4f);
		if (!isStatic)
			world.SetAllowSleep(body, false);
		return body;
	}

	private static void Pyramid(PhysicsWorld world)
	{
		AddBox(world, .(0, -0.5f), 200, 1, true);
		int placed = 0;
		for (int row = 0; row < 45; row++)
		{
			for (int i = 0; i < 45 - row && placed < 1000; i++, placed++)
				AddBox(world, .((i - (44 - row) * 0.5f) * 1.05f, 0.5f + row), 1, 1);
		}
	}

	private static void Circles(PhysicsWorld world)
	{
		AddBox(world, .(0, -0.5f), 62, 1, true);
		AddBox(world, .(-30.5f, 50), 1, 100, true);
		AddBox(world, .(30.5f, 50), 1, 100, true);
		for (int i = 0; i < 5000; i++)
			AddCircle(world, .(-29.7f + (i % 100) * 0.6f + (i / 100 % 2) * 0.05f, 0.3f + (i / 100) * 0.55f), 0.25f);
	}

	private static void Joint(PhysicsWorld world, BodyId a, BodyId b, Vector2D anchor)
	{
		JointId joint = world.AddRevoluteJoint(a, b, anchor);
		world.SetJointLimits(joint, true, -1.0f, 1.0f);
	}

	public static void Ragdolls(PhysicsWorld world)
	{
		AddBox(world, .(0, -0.5f), 200, 1, true);
		for (int i = 0; i < 128; i++)
		{
			Vector2D at = .((i % 16) * 3.0f - 22.5f, 2.0f + (i / 16) * 3.0f);
			BodyId torso = AddBox(world, at, 0.4f, 0.8f);
			Joint(world, torso, AddCircle(world, at + .(0, 0.62f), 0.2f), at + .(0, 0.42f));
			for (int s = -1; s <= 1; s += 2)
			{
				BodyId upperArm = AddBox(world, at + .(s * 0.4f, 0.3f), 0.4f, 0.15f);
				Joint(world, torso, upperArm, at + .(s * 0.2f, 0.3f));
				Joint(world, upperArm, AddBox(world, at + .(s * 0.8f, 0.3f), 0.4f, 0.15f), at + .(s * 0.6f, 0.3f));
				BodyId thigh = AddBox(world, at + .(s * 0.12f, -0.65f), 0.18f, 0.45f);
				Joint(world, torso, thigh, at + .(s * 0.12f, -0.41f));
				Joint(world, thigh, AddBox(world, at + .(s * 0.12f, -1.12f), 0.18f, 0.45f), at + .(s * 0.12f, -0.89f));
			}
		}
	}

	private static void Tiles(PhysicsWorld world)
	{
		world.Reserve(100500, 100500, 0, 4000);
		for (int row = 0; row < 100; row++)
		{
			for (int column = 0; column < 1000; column++)
				AddBox(world, .(column - 499.5f, -0.5f - row), 1, 1, true);
		}
		for (int i = 0; i < 500; i++)
		{
			Vector2D at = .(-400.0f + i * 1.6f, 2.0f);
			if (i % 2 == 0)
				AddCircle(world, at, 0.4f);
			else
				AddBox(world, at, 0.8f, 0.8f);
		}
	}

	private static void QueryField(PhysicsWorld world)
	{
		for (int i = 0; i < 2000; i++)
		{
			Vector2D at = .((i % 50) * 4.0f, (i / 50) * 4.0f);
			if (i % 2 == 0)
				AddCircle(world, at, 0.5f, true);
			else
				AddBox(world, at, 1, 1, true);
		}
	}

	private static void CharacterFloor(PhysicsWorld world)
	{
		for (int column = 0; column < 240; column++)
			AddBox(world, .(column - 119.5f, (column % 10 == 0) ? -0.3f : -0.5f), 1, 1, true);
	}

	private static int QueryFrame(PhysicsWorld world, bool verify = false)
	{
		int found = 0;
		RayHit ray = default;
		RayHit[1] cast = default;
		for (int i = 0; i < Rays + Casts; i++)
		{
			int cell = i * 37 % 2000;
			bool miss = i % 4 == 0;
			Vector2D origin = .((cell % 50) * 4.0f - 1.5f, (cell / 50) * 4.0f + (miss ? 2.0f : 0.0f));
			bool sweep = i >= Rays;
			int count = sweep
				? world.QueryShape(.Circle(0.5f), origin, 0, .(1, 0), 6.0f, cast)
				: world.Raycast(origin, .(1, 0), 6.0f, ref ray);
			found += count > 0 ? 1 : 0;
			if (verify)
			{
				RayHit hit = sweep ? cast[0] : ray;
				if (count < 0 || (count > 0) == miss ||
					(!miss && !(Math.Abs(hit.distance - (sweep ? 0.5f : 1.0f)) <= 0.001f && hit.normal.x < -0.99f)))
					Runtime.FatalError(scope $"query {i} count={count} distance={hit.distance} normalX={hit.normal.x}");
			}
		}
		return found;
	}

	private static void ContinuousWall(PhysicsWorld world, Span<BodyId> shots)
	{
		world.gravity = .Zero;
		for (int i = 0; i < Shots; i++)
		{
			float y = i * 6.0f;
			world.AddBody(.(1, y), isStatic: true).AddBoxShape(0.1f, 4, restitution: 0, friction: 0);
			Rigidbody shot = world.AddBody(.(0, y), mass: 1);
			shot.AddCircleShape(0.1f, restitution: 0, friction: 0);
			world.SetAllowSleep(shot.id, false);
			shots[i] = shot.id;
		}
	}

	public static float JointGap(PhysicsWorld world)
	{
		float maximum = 0;
		if (world.GetJointCount() != 1152)
			Runtime.FatalError("missing ragdoll joints");
		for (int slot = 0; slot < world.GetJointSlotCount(); slot++)
		{
			JointId id = world.GetJointIdAtSlot(slot);
			RevoluteJoint joint = default;
			BodyId a = default, b = default;
			Vector2D pa = default, pb = default;
			float ra = 0, rb = 0;
			if (!world.TryGetRevoluteJoint(id, out joint) || !world.TryGetJointBodies(id, out a, out b) ||
				!world.TryGetPosition(a, out pa) || !world.TryGetPosition(b, out pb) ||
				!world.TryGetRotation(a, out ra) || !world.TryGetRotation(b, out rb))
				Runtime.FatalError("cannot read ragdoll joint");
			float gap = (pa + joint.localAnchorA.Rotate(ra) - pb - joint.localAnchorB.Rotate(rb)).Length;
			// Recorded, not gated: the report labels the ragdoll comparison from this value.
			if (!gap.IsFinite)
				Runtime.FatalError("non-finite ragdoll anchor gap");
			maximum = Math.Max(maximum, gap);
		}
		return maximum;
	}

	private static uint64 ProfilerClock() => (.)Stopwatch.GetTimestamp();

	private static void Run(int scene, int32 workers, int sample)
	{
		bool audit = sample == Samples;
#if BF_PLATFORM_LINUX
		if (audit)
			HeapCounter.Start();
#endif
		int64 start = Stopwatch.GetTimestamp();
		PhysicsWorld world = new .(workers);
		defer delete world;
		world.useWorldBounds = false;
		world.gravity = .(0, -9.81f);
		world.SetSolverSettings(.());
		BodyId[Shots] shots = default;
		switch (scene)
		{
		case 0: Pyramid(world);
		case 1: Circles(world);
		case 2, 6: Ragdolls(world);
		case 3: Tiles(world);
		case 4: QueryField(world);
		case 5: CharacterFloor(world);
		case 7: ContinuousWall(world, shots);
		}
		int64 construction = Stopwatch.GetTimestamp() - start;
		int constructionCalls = -1;
#if BF_PLATFORM_LINUX
		if (audit)
		{
			HeapCounter.Stop();
			constructionCalls = HeapCounter.Allocations;
		}
#endif
		int workloadCalls = 0;
		// Stage totals come from the untimed audit run, so the clock costs the timings nothing.
		if (audit)
			world.profilerClock = => ProfilerClock;
		uint64[StepTimings.StageCount] stages = default;
		int64[Frames] times = default;
		uint64 bytesBefore = 0;
		float ccdError = 0;
		CharacterController2D[Characters] characters = default;
		float[Characters] fall = default;
		for (int i = 0; i < Characters; i++)
		{
			characters[i] = .();
			characters[i].position = .(-95.0f + i * 1.9f, 1.2f);
		}
		if (scene == 4)
		{
			world.Step(Dt);
			QueryFrame(world, verify: true);
		}
		int found = 0;
		for (int frame = 0; frame < Warmup + Frames; frame++)
		{
			bool measured = frame >= Warmup;
			if (frame == Warmup)
				bytesBefore = (.)world.GetMemoryStats().TotalBytes;
			if (scene == 7)
			{
				for (int i = 0; i < Shots; i++)
				{
					world.SetPosition(shots[i], .(0, i * 6.0f));
					world.SetVelocity(shots[i], .(100, 0));
				}
			}
			if (scene == 6)
				world.Step(Dt);
#if BF_PLATFORM_LINUX
			if (audit && measured)
				HeapCounter.Start();
#endif
			if (!audit && measured)
				start = Stopwatch.GetTimestamp();
			switch (scene)
			{
			case 4: found = QueryFrame(world);
			case 6:
				world.SaveSnapshot();
				if (!world.RestoreSnapshot())
					Runtime.FatalError("snapshot restore failed");
			default:
				world.Step(Dt);
				if (scene == 5)
				{
					for (int i = 0; i < Characters; i++)
					{
						fall[i] = characters[i].grounded ? 0.0f : fall[i] - 9.81f * Dt;
						characters[i].Move(world, .((i % 2 == 0) ? 2.0f : -2.0f, characters[i].grounded ? -1.0f : fall[i]), Dt);
					}
				}
			}
			if (!audit && measured)
				times[frame - Warmup] = Stopwatch.GetTimestamp() - start;
#if BF_PLATFORM_LINUX
			if (audit && measured)
			{
				HeapCounter.Stop();
				workloadCalls += HeapCounter.Allocations;
			}
#endif
			if (audit && measured && scene != 4 && scene != 6)
			{
				StepTimings timings = world.LastStepTimings;
				for (int i = 0; i < StepTimings.StageCount; i++)
					stages[i] += timings.stages[i];
			}
			if (scene == 7)
			{
				for (BodyId shot in shots)
				{
					Vector2D position;
					if (!world.TryGetPosition(shot, out position) || !(Math.Abs(position.x - 0.85f) <= 0.015f))
						Runtime.FatalError(scope $"CCD contact x={position.x}");
					ccdError = Math.Max(ccdError, Math.Abs(position.x - 0.85f));
				}
			}
			if (scene == 4 && found != 900)
				Runtime.FatalError(scope $"query batch returned {found} hits");
		}

		float check = float.MaxValue;
		if (scene == 4)
			check = found;
		else if (scene == 7)
			check = ccdError;
		else if (scene == 5)
		{
			for (int i = 0; i < Characters; i++)
				check = Math.Min(check, characters[i].position.y);
		}
		else
		{
			for (int slot = 0; slot < world.GetBodySlotCount(); slot++)
			{
				BodyId id = world.GetBodyIdAtSlot(slot);
				Vector2D position;
				if (!world.IsStatic(id) && world.TryGetPosition(id, out position))
				{
					if (!(position.y >= -0.05f && position.y < 100.0f))
						Runtime.FatalError(scope $"{Names[scene]} body {slot} y={position.y}");
					check = Math.Min(check, position.y);
				}
			}
		}
		float gap = scene == 2 ? JointGap(world) : 0;
		uint64 bytesAfter = (.)world.GetMemoryStats().TotalBytes;
		uint64 hash = world.ComputeStateHash();
		if (audit)
		{
			if (scene != 4 && scene != 6)
			{
				String row = scope $"stages {Names[scene]} {workers}";
				for (int i = 0; i < StepTimings.StageCount; i++)
					row.AppendF(" {}={}", (StepStage)i, stages[i] / Frames);
				Console.WriteLine(row);
			}
#if BF_PLATFORM_LINUX
			Console.WriteLine(scope $"audit {Names[scene]} {workers} {constructionCalls} {workloadCalls} {bytesBefore} {bytesAfter} {check:0.000000} {gap:0.000000} {hash}");
#endif
		}
		else
		{
			Console.WriteLine(scope $"sample {Names[scene]} {workers} {sample} {construction} {check:0.000000} {gap:0.000000} {hash}");
			String row = scope .("times");
			for (int64 time in times)
				row.AppendF(" {}", time);
			Console.WriteLine(row);
		}
	}

	public static int Run()
	{
#if DEBUG
		Console.WriteLine("--bench requires Release");
		return 1;
#else
		Console.WriteLine(scope $"stampede {Stampede2D.Version.Text} warmup={Warmup} frames={Frames} samples={Samples} units=us");
		for (int scene = 0; scene < Names.Count; scene++)
			for (int32 workers in WorkerCounts)
				for (int sample = 0; sample <= Samples; sample++)
					Run(scene, workers, sample);
		return 0;
#endif
	}
}
