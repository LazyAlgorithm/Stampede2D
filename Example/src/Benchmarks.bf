using System;
using System.Collections;
using System.Diagnostics;
using System.IO;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Joints;

namespace Example;

// --bench: fixed scenes, mean ms per frame at several worker counts, written to
// docs/benchmarks.md. tools/bench_rapier.cpp builds the same scenes with the
// same constants for Rapier2D; change both together.
public static class Benchmarks
{
	private const int Warmup = 60;
	private const int Frames = 240;
	private const int Characters = 100;
	private const int Rays = 1000;
	private const int Casts = 200;
	private const float RegressionLimit = 1.25f;
	private const String DocPath = "docs/benchmarks.md";
	private const String RapierPath = "build/bench_rapier.txt";

	private static readonly int32[4] WorkerCounts = .(0, 1, 4, 8);
	private static readonly String[7] Names = .("pyramid-1000", "circles-5000", "ragdolls-128", "tiles-100k", "queries", "characters-100", "rollback");

	private struct Result
	{
		public double ms;
		public double mib;
		// Final state sanity: the lowest dynamic body, or a hit count for queries.
		public double check;
	}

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

	private static void Ragdolls(PhysicsWorld world)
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
			Vector2D at = .((i % 50) * 3.0f, (i / 50) * 3.0f);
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

	private static int QueryFrame(PhysicsWorld world)
	{
		int found = 0;
		RayHit hit = .();
		RayHit[32] hits = default;
		for (int i = 0; i < Rays + Casts; i++)
		{
			Vector2D origin = .((i * 37 % 1500) * 0.1f, (i * 91 % 1200) * 0.1f);
			float angle = i * 0.7391f;
			Vector2D direction = .(Math.Cos(angle), Math.Sin(angle));
			if (i < Rays)
				found += world.Raycast(origin, direction, 20.0f, ref hit) > 0 ? 1 : 0;
			else
				found += world.QueryShape(.Circle(0.5f), origin, 0, direction, 10.0f, hits) > 0 ? 1 : 0;
		}
		return found;
	}

	private static Result Run(int scene, int32 workers)
	{
		PhysicsWorld world = new .(workers);
		defer delete world;
		switch (scene)
		{
		case 0: Pyramid(world);
		case 1: Circles(world);
		case 2, 6: Ragdolls(world);
		case 3: Tiles(world);
		case 4: QueryField(world);
		case 5: CharacterFloor(world);
		}

		CharacterController2D[] characters = scope CharacterController2D[Characters];
		float[] fall = scope float[Characters];
		for (int i = 0; i < Characters; i++)
		{
			characters[i] = .();
			characters[i].position = .(-95.0f + i * 1.9f, 1.2f);
		}

		Result result = default;
		Stopwatch watch = scope .();
		for (int frame = 0; frame < Warmup + Frames; frame++)
		{
			bool timed = frame >= Warmup;
			// Rollback times only the save and restore, not the step between frames.
			if (scene == 6)
				world.Step();
			if (timed)
				watch.Start();
			if (scene == 6)
			{
				world.SaveSnapshot();
				if (!world.RestoreSnapshot())
					Runtime.FatalError("snapshot restore failed");
			}
			else
				world.Step();
			if (scene == 4)
				result.check = QueryFrame(world);
			if (scene == 5)
			{
				for (int i = 0; i < Characters; i++)
				{
					fall[i] = characters[i].grounded ? 0.0f : fall[i] - 9.81f / 60.0f;
					characters[i].Move(world, .((i % 2 == 0) ? 2.0f : -2.0f, characters[i].grounded ? -1.0f : fall[i]), 1.0f / 60.0f);
				}
			}
			if (timed)
				watch.Stop();
		}

		result.ms = watch.ElapsedMicroseconds / 1000.0 / Frames;
		result.mib = world.GetMemoryStats().TotalBytes / (1024.0 * 1024.0);
		if (scene == 5)
		{
			result.check = double.MaxValue;
			for (int i = 0; i < Characters; i++)
				result.check = Math.Min(result.check, characters[i].position.y);
		}
		else if (scene != 4)
		{
			result.check = double.MaxValue;
			for (int slot = 0; slot < world.GetBodySlotCount(); slot++)
			{
				BodyId id = world.GetBodyIdAtSlot(slot);
				Vector2D position;
				if (!world.IsStatic(id) && world.TryGetPosition(id, out position))
					result.check = Math.Min(result.check, position.y);
			}
		}
		return result;
	}

	// First line of path starting with prefix, with the prefix and separators cut.
	private static void ProcValue(StringView path, StringView prefix, String output)
	{
		StreamReader reader = scope .();
		if (reader.Open(path) case .Err)
			return;
		String line = scope .();
		while (reader.ReadLine(line) case .Ok)
		{
			if (line.StartsWith(prefix))
			{
				StringView value = line.Substring(prefix.Length);
				value.Trim();
				if (value.StartsWith(":"))
					value.RemoveFromStart(1);
				value.Trim();
				output.Append(value);
				return;
			}
			line.Clear();
		}
	}

	// Number in column (0 = name) of the line for name; lines are "| a | b |" or "a b".
	private static bool Lookup(StringView text, StringView name, int column, char8 separator, out double value)
	{
		value = 0;
		for (StringView line in text.Split('\n'))
		{
			int index = 0;
			bool found = false;
			for (StringView cell in line.Split(separator, .RemoveEmptyEntries))
			{
				StringView trimmed = cell;
				trimmed.Trim();
				if (index == 0)
					found = trimmed == name;
				if (found && index == column && (double.Parse(trimmed) case .Ok(out value)))
					return true;
				index++;
			}
		}
		return false;
	}

	public static int Run()
	{
#if DEBUG
		Console.WriteLine("--bench measures Release only: build with -config=Release");
		return 1;
#else
		String previous = scope .();
		File.ReadAllText(DocPath, previous).IgnoreError();
		String rapier = scope .();
		File.ReadAllText(RapierPath, rapier).IgnoreError();

		String cpu = scope .();
		ProcValue("/proc/cpuinfo", "model name", cpu);
		String memory = scope .();
		ProcValue("/proc/meminfo", "MemTotal", memory);
		String kernel = scope .();
		File.ReadAllText("/proc/sys/kernel/osrelease", kernel).IgnoreError();
		if (kernel.IsEmpty)
			ProcValue("/proc/version", "Linux version", kernel);
		kernel.Trim();

		String doc = scope .();
		doc.Append("# Benchmarks\n\nWritten by `Example --bench` (Release); do not edit by hand.\n\n");
		doc.AppendF("- CPU: {} ({} logical)\n- Memory: {}\n- Kernel: {}\n- Stampede2D {}\n\n", cpu, Platform.BfpSystem_GetNumLogicalCPUs(null), memory, kernel, Stampede2D.Version.Text);
		doc.AppendF("Mean ms per frame over {} frames after {} warm-up frames, dt 1/60, sleeping off. w = pool workers besides the caller.\n", Frames, Warmup);
		doc.Append("MiB is `GetMemoryStats()`. Rapier2D is the serial, enhanced-determinism build from Tallow (`tools/bench_rapier.sh`), \"-\" when not measured.\n");
		doc.Append("Each engine uses its default solver: Stampede2D 8 velocity + 3 position iterations, Rapier2D 4 sub-stepped iterations with SIMD.\n");
		doc.Append("check = lowest dynamic body (or character) y at the end, to show the scene did not fall apart; for queries, the hits in the last frame\n(all hits against first hit only, so the work differs slightly). rollback times one save + restore of the ragdoll scene.\n\n");
		doc.Append("| scene | w0 | w1 | w4 | w8 | Rapier2D | w0 / Rapier | MiB | check | Rapier check |\n|---|---|---|---|---|---|---|---|---|---|\n");

		int regressions = 0;
		for (int scene = 0; scene < Names.Count; scene++)
		{
			Result[4] results = default;
			for (int i = 0; i < WorkerCounts.Count; i++)
			{
				results[i] = Run(scene, WorkerCounts[i]);
				Console.WriteLine(scope $"{Names[scene]} workers={WorkerCounts[i]} ms={results[i].ms:0.000} MiB={results[i].mib:0.00} check={results[i].check:0.00}");
			}

			doc.AppendF("| {} |", Names[scene]);
			for (int i = 0; i < WorkerCounts.Count; i++)
				doc.AppendF(" {0:0.000} |", results[i].ms);
			double other;
			double otherCheck;
			if (Lookup(rapier, Names[scene], 1, ' ', out other) && Lookup(rapier, Names[scene], 2, ' ', out otherCheck))
			{
				doc.AppendF(" {0:0.000} | {1:0.00} |", other, results[0].ms / other);
				doc.AppendF(" {0:0.00} | {1:0.00} |", results[0].mib, results[0].check);
				// Its body handles do not survive deserialization.
				if (scene == 6)
					doc.Append(" - |\n");
				else
					doc.AppendF(" {0:0.00} |\n", otherCheck);
				if (results[0].ms > other * RegressionLimit)
					Console.WriteLine(scope $"SLOWER than Rapier2D: {Names[scene]} {results[0].ms:0.000} vs {other:0.000} ms");
			}
			else
				doc.AppendF(" - | - | {0:0.00} | {1:0.00} | - |\n", results[0].mib, results[0].check);

			// shortcut: compares against whatever machine wrote the file; only
			// meaningful when the hardware lines above match.
			double before;
			if (Lookup(previous, Names[scene], 1, '|', out before) && results[0].ms > before * RegressionLimit)
			{
				Console.WriteLine(scope $"REGRESSION: {Names[scene]} {results[0].ms:0.000} ms, recorded {before:0.000} ms");
				regressions++;
			}
		}

		if (regressions > 0)
		{
			// Keep the recorded baseline until the slowdown is fixed.
			Console.WriteLine(scope $"{regressions} regressions; {DocPath} not rewritten");
			return 1;
		}
		if (File.WriteAllText(DocPath, doc) case .Err)
		{
			Console.WriteLine(scope $"cannot write {DocPath} (run from the repository root)");
			return 1;
		}
		Console.WriteLine(scope $"wrote {DocPath}");
		return 0;
#endif
	}
}
