using System;
using System.Collections;
using System.Diagnostics;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Collision;
using Stampede2D.Colliders;
using Stampede2D.Globals;

namespace Example;

// Headless checks for the AABB-tree broadphase. Run with `Example --test-broadphase-tree`.
public static class BroadphaseTreeTests
{
	private const int ParityTicks = 600;
	private const int TileColumns = 500;
	private const int TileRows = 200;
	private const int DynamicCount = 2000;
	private const int LargeWarmupTicks = 240;
	private const int LargeMeasuredTicks = 40;
	// Recorded Debug budget (see the plan Log); generous so CI noise does not trip it.
	private const double LargeBudgetMsPerStep = 100.0;

	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestPairParity();
		TestWorkerParity();
		TestQueries();
		TestStaticEdits();
		TestLargeScene();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// SAP and tree worlds run the P5b stress scene in lockstep: identical pair
	// lists (sleep flags included) and identical state hashes on every sampled tick.
	private static void TestPairParity()
	{
		PhysicsWorld sap = scope .(0);
		sap.broadphaseKind = .SAP;
		PhysicsWorld tree = scope .(0);
		tree.broadphaseKind = .Tree;
		DeterminismTests.BuildStressScene(sap, scope .(), DeterminismTests.StressBodyCount);
		DeterminismTests.BuildStressScene(tree, scope .(), DeterminismTests.StressBodyCount);

		List<uint64> pairsSap = scope .();
		List<uint64> pairsTree = scope .();
		int samples = 0;
		int pairMismatches = 0;
		int hashMismatches = 0;
		int maxPairs = 0;
		for (int tick = 1; tick <= DeterminismTests.StressTicks; tick++)
		{
			sap.Step();
			tree.Step();
			if (sap.ComputeStateHash() != tree.ComputeStateHash())
				hashMismatches++;
			if ((tick % 10) != 0)
				continue;

			samples++;
			sap.ComputeBroadphasePairs(pairsSap);
			tree.ComputeBroadphasePairs(pairsTree);
			maxPairs = Math.Max(maxPairs, pairsSap.Count);
			bool same = pairsSap.Count == pairsTree.Count;
			for (int i = 0; same && i < pairsSap.Count; i++)
				same = pairsSap[i] == pairsTree[i];
			if (!same)
				pairMismatches++;
		}

		Console.WriteLine(scope $"parity: {samples} samples, up to {maxPairs} pairs");
		Check(maxPairs > 100, "the stress scene produces a meaningful pair count");
		Check(pairMismatches == 0, scope $"tree pair list equals SAP on every sample ({pairMismatches} mismatches)");
		Check(hashMismatches == 0, scope $"tree and SAP state hashes match on all {DeterminismTests.StressTicks} ticks ({hashMismatches} mismatches)");
	}

	private static void TestWorkerParity()
	{
		PhysicsWorld single = scope .(0);
		PhysicsWorld parallel = scope .(4);
		single.broadphaseKind = .Tree;
		parallel.broadphaseKind = .Tree;
		DeterminismTests.BuildStressScene(single, scope .(), DeterminismTests.StressBodyCount);
		DeterminismTests.BuildStressScene(parallel, scope .(), DeterminismTests.StressBodyCount);

		int mismatches = 0;
		for (int tick = 0; tick < ParityTicks; tick++)
		{
			single.Step();
			parallel.Step();
			if (single.ComputeStateHash() != parallel.ComputeStateHash())
				mismatches++;
		}
		Check(mismatches == 0, scope $"tree ST/MT hashes match on {ParityTicks} ticks ({mismatches} mismatches)");
	}

	// AABB and ray candidate queries against a brute-force scan.
	private static void TestQueries()
	{
		PhysicsWorld world = scope .(0);
		world.broadphaseKind = .Tree;
		world.useWorldBounds = false;
		for (int i = 0; i < 300; i++)
		{
			Rigidbody body = world.AddBody(.((float)(i % 20) * 1.5f, (float)(i / 20) * 1.5f), mass: 1.0f, isStatic: (i % 3) == 0);
			if ((i % 2) == 0)
				body.AddCircleShape(0.4f);
			else
				body.AddBoxShape(0.8f, 0.6f);
		}
		world.Step();
		List<uint64> unused = scope .();
		world.ComputeBroadphasePairs(unused);

		BroadphaseTree queries = world.BroadphaseQueries;
		List<int> found = scope .();
		AABB region = .(.(3.0f, 2.0f), .(9.0f, 6.0f));
		queries.QueryAABB(region, found);
		int expected = 0;
		bool sorted = true;
		for (int slot = 0; slot < world.GetBodySlotCount(); slot++)
		{
			if (world.GetBodyAABBBySlot(slot).Overlaps(region))
				expected++;
		}
		for (int i = 1; i < found.Count; i++)
			sorted = sorted && found[i - 1] < found[i];
		Check(found.Count == expected && expected > 0, scope $"AABB query returns {found.Count} of {expected} brute-force hits");
		Check(sorted, "AABB query results are ascending");

		queries.QueryRay(.(-1.0f, 3.0f), .(30.0f, 3.0f), found);
		int rayHits = 0;
		for (int slot in found)
		{
			AABB bounds = world.GetBodyAABBBySlot(slot);
			if (bounds.min.y <= 3.0f && bounds.max.y >= 3.0f)
				rayHits++;
		}
		Check(found.Count >= rayHits && rayHits > 0, scope $"ray query covers all {rayHits} bodies crossing the ray ({found.Count} candidates)");
	}

	// 100 000 static tile boxes + 2 000 dynamic circles.
	// Unchanged statics are skipped by the per-step passes, so every kind of edit
	// made after they were cached must still reach the AABBs and the tree.
	private static void TestStaticEdits()
	{
		PhysicsWorld world = scope .(0);
		world.gravity = .Zero;
		BodyId tile = world.CreateBody(.(10, 0), 1, true);
		world.SetBoxShape(tile, 1, 1);
		BodyId probe = world.CreateBody(.(0, 0));
		world.SetCircleShape(probe, 0.5f);
		world.SetMotion(probe, .Kinematic);
		List<uint64> pairs = scope .();

		void Expect(int count, String edit)
		{
			// The first step applies the edit, the later ones run on the cached statics.
			for (int i < 3)
				world.Step();
			RayHit[4] hits = default;
			int found = world.OverlapAABB(.(.(-0.25f, -0.25f), .(0.25f, 0.25f)), hits);
			world.ComputeBroadphasePairs(pairs);
			Check(pairs.Count == count && found == count + 1, scope $"static edit '{edit}': {pairs.Count} pairs, {found} overlaps");
		}

		Expect(0, "none");
		world.SetPosition(tile, .(0.5f, 0));
		Expect(1, "move in");
		world.SetPosition(tile, .(10, 0));
		Expect(0, "move out");
		ShapeId arm = world.AddCircleShape(tile, 0.5f, offset: .(-10, 0));
		Expect(1, "add shape");
		world.SetRotation(tile, Math.PI_f);
		Expect(0, "rotate");
		world.SetRotation(tile, 0);
		Expect(1, "rotate back");
		world.SaveSnapshot();
		world.RemoveShape(arm);
		Expect(0, "remove shape");
		Check(world.RestoreSnapshot(), "static edit snapshot restores");
		Expect(1, "restore");
		// Kinematic rather than dynamic, so the probe cannot push it away.
		world.SetMotion(tile, .Kinematic);
		Expect(1, "static to kinematic");
		world.SetStatic(tile, true);
		Expect(1, "kinematic to static");
		world.DestroyBody(tile);
		Expect(0, "destroy");
		BodyId reused = world.CreateBody(.(0.5f, 0), 1, true);
		world.SetBoxShape(reused, 1, 1);
		Expect(1, "reuse slot");
	}

	private static void TestLargeScene()
	{
		PhysicsWorld world = scope .(0);
		world.broadphaseKind = .Tree;
		world.useWorldBounds = false;

		Stopwatch build = scope .();
		build.Start();
		for (int row = 0; row < TileRows; row++)
		{
			for (int column = 0; column < TileColumns; column++)
			{
				Rigidbody tile = world.AddBody(.((float)column, (float)row), mass: 1.0f, isStatic: true);
				tile.AddBoxShape(1.0f, 1.0f);
			}
		}
		for (int i = 0; i < DynamicCount; i++)
		{
			Rigidbody ball = world.AddBody(.((float)(i % TileColumns) + 0.25f, (float)TileRows + 1.0f + (float)(i / TileColumns) * 1.5f), mass: 1.0f);
			ball.AddCircleShape(0.4f);
		}
		build.Stop();

		for (int tick = 0; tick < LargeWarmupTicks; tick++)
			world.Step();

		int capacity = world.GetReusableBufferCapacity();
		int growthTicks = 0;
		Stopwatch timer = scope .();
		timer.Start();
		for (int tick = 0; tick < LargeMeasuredTicks; tick++)
		{
			world.Step();
			if (world.GetReusableBufferCapacity() != capacity)
				growthTicks++;
		}
		timer.Stop();
		double msPerStep = timer.Elapsed.TotalMilliseconds / (double)LargeMeasuredTicks;

		Console.WriteLine(scope $"large: {TileColumns * TileRows} static + {DynamicCount} dynamic bodies, build {(int)build.Elapsed.TotalMilliseconds} ms, {msPerStep:F2} ms/step over {LargeMeasuredTicks} steps, static tree height {world.BroadphaseQueries.staticTree.Height}");
		Check(world.BroadphaseQueries.staticTree.LeafCount == TileColumns * TileRows, "all tiles are in the static tree");
		Check(msPerStep < LargeBudgetMsPerStep, scope $"{msPerStep:F2} ms/step is within the {LargeBudgetMsPerStep} ms budget");
		Check(growthTicks == 0, scope $"no reusable buffer grew in {LargeMeasuredTicks} steady-state steps ({growthTicks} growth ticks)");
	}

	private static void Check(bool condition, String message)
	{
		checks++;
		if (!condition)
			failures++;
		Console.WriteLine(scope $"[{condition ? "PASS" : "FAIL"}] {message}");
	}
}
