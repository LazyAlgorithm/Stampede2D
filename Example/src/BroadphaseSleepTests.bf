using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Collision;
using Stampede2D.Colliders;
using Stampede2D.Globals;

namespace Example;

// Headless checks for the broadphase and the sleeping system.
// Run with `Example --test-broadphase-sleep`; no window is created.
//
// The suite verifies that the tree broadphase emits exactly the
// brute-force O(N^2) candidate pair set (filters, static and sleeping culling
// included), that both lists are deterministically sorted canonical keys, that
// bodies at rest sleep after PhysicsSettings.TimeToSleep, that moving bodies
// stay awake, and that wake-on-touch and wake-on-command both propagate.
public static class BroadphaseSleepTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestSapMatchesBruteForce();
		TestSleepAfterThreshold();
		TestRestingContactSleeps();
		TestStackSleepsAsIsland();
		TestMovingBodyStaysAwake();
		TestWakeOnImpact();
		TestWakeOnCommand();
		TestCullingRules();
		TestDeterministicPairs();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// Broadphase vs the O(N^2) reference over a scene that mixes static bodies, dynamic
	// clusters, overlapping boxes and a filter-rejected pair. The scene runs long
	// enough for the bodies to fall asleep, so the sleeping culling rules are
	// part of the comparison too.
	private static void TestSapMatchesBruteForce()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		List<BodyId> bodies = scope .();
		BuildScene(world, bodies);

		List<uint64> livePairs = scope .();
		List<uint64> expectedPairs = scope .();
		int largestPairCount = 0;

		for (int tick = 0; tick < 45; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			world.ComputeBroadphasePairs(livePairs);
			ComputeBruteForcePairs(world, bodies, expectedPairs);

			bool equal = livePairs.Count == expectedPairs.Count;
			int firstDifference = -1;
			if (equal)
			{
				for (int i = 0; i < livePairs.Count; i++)
				{
					if (livePairs[i] != expectedPairs[i])
					{
						equal = false;
						firstDifference = i;
						break;
					}
				}
			}

			Check(equal, scope $"broadphase matches brute force at tick {tick} (got {livePairs.Count}, expected {expectedPairs.Count}, first diff {firstDifference})");
			if (livePairs.Count > largestPairCount)
				largestPairCount = livePairs.Count;
		}

		Check(largestPairCount > 0, "the broadphase scene produces candidate pairs");
		Check(world.GetSleepingBodyCount() > 0, "the settled broadphase scene contains sleeping bodies");

		bool ordered = true;
		for (int i = 1; i < livePairs.Count; i++)
		{
			if (livePairs[i] <= livePairs[i - 1])
			{
				ordered = false;
				break;
			}
		}
		Check(ordered, "broadphase pairs are strictly ascending canonical keys");

		bool everyPairCanonical = true;
		for (int i = 0; i < livePairs.Count; i++)
		{
			if (BroadphaseTree.PairLowIndex(livePairs[i]) >= BroadphaseTree.PairHighIndex(livePairs[i]))
			{
				everyPairCanonical = false;
				break;
			}
		}
		Check(everyPairCanonical, "every pair key stores the lower slot index first");
	}

	private static void TestSleepAfterThreshold()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		// Gravity scale zero: the body is genuinely at rest and only the sleep
		// timer can change its state.
		Rigidbody body = world.AddBody(.(2.0f, 2.0f), 1.0f, false, 0.0f);
		body.SetCircleShape(0.5f);

		Check(!world.IsBodySleeping(body.id), "new body starts awake");

		for (int i = 0; i < 25; i++)
			world.Step(PhysicsSettings.DeltaTime);
		Check(!world.IsBodySleeping(body.id), "body is still awake before the 0.5 s threshold");

		Vector2D restingPosition = body.position;
		for (int i = 0; i < 15; i++)
			world.Step(PhysicsSettings.DeltaTime);
		Check(world.IsBodySleeping(body.id), "body sleeps after 0.5 s at rest");
		Check(world.GetSleepingBodyCount() == 1, "sleeping body count is one");

		Vector2D sleepingPosition = body.position;
		CheckVector(sleepingPosition, restingPosition, 0.0001f, "sleep transition keeps the transform");

		Vector2D velocity = body.velocity;
		CheckVector(velocity, .Zero, 0.0001f, "sleeping body has zero velocity");

		for (int i = 0; i < 10; i++)
			world.Step(PhysicsSettings.DeltaTime);
		CheckVector(body.position, sleepingPosition, 0.0001f, "sleeping body stops integrating");
	}

	// The practical case: gravity drives a ball into a static floor, the solver
	// cancels the velocity every tick, and the post-solver rest test lets the
	// pair settle into sleep even though gravity keeps being integrated.
	private static void TestRestingContactSleeps()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.(0.0f, -3.0f), 1.0f, true, 0.0f);
		floor.SetBoxShape(20.0f, 1.0f, 0.0f, 0.6f);

		Rigidbody ball = world.AddBody(.(0.0f, 1.0f), 1.0f, false, 1.0f);
		ball.SetCircleShape(0.5f, 0.0f, 0.6f);

		for (int i = 0; i < 180; i++)
			world.Step(PhysicsSettings.DeltaTime);

		Check(world.IsBodySleeping(ball.id), "a ball resting on the floor sleeps under gravity");
		Check(Math.Abs(ball.position.y - (-2.0f)) < 0.1f, "the sleeping ball rests on the floor surface");

		// An external impulse must wake the ball and resume both integration and
		// contact resolution on the following tick.
		world.ApplyImpulse(ball.id, .(2.0f, 0.0f));
		Check(!world.IsBodySleeping(ball.id), "an impulse wakes the resting ball");
		world.Step(PhysicsSettings.DeltaTime);
		Check(ball.velocity.x > 0.5f, "the woken ball moves horizontally");
	}

	// A settled pile is one sleep island: every body must go to sleep on the same
	// tick and stay asleep, instead of wake-on-touch re-waking neighbours that
	// fell asleep a tick earlier.
	private static void TestStackSleepsAsIsland()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.(0.0f, -3.0f), 1.0f, true, 0.0f);
		floor.SetBoxShape(20.0f, 1.0f, 0.0f, 0.8f);

		List<Rigidbody> stack = scope .();
		for (int i = 0; i < 5; i++)
		{
			Rigidbody boxBody = world.AddBody(.(0.0f, -2.0f + i * 1.0f), 1.0f, false, 1.0f);
			boxBody.SetBoxShape(1.0f, 1.0f, 0.0f, 0.8f);
			stack.Add(boxBody);
		}

		for (int i = 0; i < 300; i++)
			world.Step(PhysicsSettings.DeltaTime);

		int sleeping = 0;
		for (int i = 0; i < stack.Count; i++)
		{
			if (world.IsBodySleeping(stack[i].id))
				sleeping++;
		}
		Check(sleeping == stack.Count, scope $"all five settled boxes sleep together ({sleeping}/{stack.Count})");

		for (int i = 0; i < 180; i++)
			world.Step(PhysicsSettings.DeltaTime);

		sleeping = 0;
		for (int i = 0; i < stack.Count; i++)
		{
			if (world.IsBodySleeping(stack[i].id))
				sleeping++;
		}
		Check(sleeping == stack.Count, scope $"the settled stack stays asleep ({sleeping}/{stack.Count})");
	}

	private static void TestMovingBodyStaysAwake()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, 1.0f, false, 0.0f);
		body.SetCircleShape(0.5f);
		body.velocity = .(1.0f, 0.0f);

		for (int i = 0; i < 120; i++)
			world.Step(PhysicsSettings.DeltaTime);

		Check(!world.IsBodySleeping(body.id), "a body above the sleep tolerance stays awake");
		Check(body.position.x > 1.5f, "the moving body keeps integrating");
	}

	private static void TestWakeOnImpact()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody target = world.AddBody(.Zero, 1.0f, false, 0.0f);
		target.SetCircleShape(0.5f, 0.0f, 0.4f);

		Rigidbody projectile = world.AddBody(.(-4.0f, 0.0f), 1.0f, false, 0.0f);
		projectile.SetCircleShape(0.5f, 0.0f, 0.4f);

		for (int i = 0; i < 45; i++)
			world.Step(PhysicsSettings.DeltaTime);

		Check(world.IsBodySleeping(target.id), "the target falls asleep while undisturbed");
		Check(world.IsBodySleeping(projectile.id), "the projectile falls asleep while at rest");

		world.SetVelocity(projectile.id, .(4.0f, 0.0f));
		Check(!world.IsBodySleeping(projectile.id), "wake-on-command wakes the projectile");

		// Still clear of the target: the sleeping body must not wake on broadphase
		// proximity alone.
		for (int i = 0; i < 20; i++)
			world.Step(PhysicsSettings.DeltaTime);
		Check(world.IsBodySleeping(target.id), "the target stays asleep until the impact");

		bool woke = false;
		for (int i = 0; i < 60; i++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			if (!world.IsBodySleeping(target.id))
			{
				woke = true;
				break;
			}
		}

		Check(woke, "impact wakes the sleeping target");
		Check(target.velocity.LengthSquared > 0.01f, "the woken target receives the impulse");
		Check(target.position.x > 0.01f, "the woken target moves away from the impact");
	}

	private static void TestWakeOnCommand()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody velocityBody = world.AddBody(.(1.0f, 1.0f), 1.0f, false, 0.0f);
		velocityBody.SetCircleShape(0.5f);

		for (int i = 0; i < 40; i++)
			world.Step(PhysicsSettings.DeltaTime);
		Check(world.IsBodySleeping(velocityBody.id), "velocity body is asleep before the command");

		world.SetVelocity(velocityBody.id, .(0.25f, 0.0f));
		Check(!world.IsBodySleeping(velocityBody.id), "SetVelocity wakes a sleeping body");

		Rigidbody positionBody = world.AddBody(.(3.0f, 1.0f), 1.0f, false, 0.0f);
		positionBody.SetCircleShape(0.5f);

		for (int i = 0; i < 40; i++)
			world.Step(PhysicsSettings.DeltaTime);
		Check(world.IsBodySleeping(positionBody.id), "position body is asleep before the command");

		world.SetPosition(positionBody.id, .(4.0f, 1.0f));
		Check(!world.IsBodySleeping(positionBody.id), "SetPosition wakes a sleeping body");

		// WakeBody is also a queued command, so lockstep clients can wake by id.
		world.SetVelocity(velocityBody.id, .Zero);
		for (int i = 0; i < 40; i++)
			world.Step(PhysicsSettings.DeltaTime);
		Check(world.IsBodySleeping(velocityBody.id), "body can fall asleep again");

		world.WakeBody(velocityBody.id);
		Check(!world.IsBodySleeping(velocityBody.id), "explicit WakeBody wakes a sleeping body");
	}

	private static void TestCullingRules()
	{
		List<uint64> pairs = scope .();

		// Static vs static: overlapping boxes never produce a pair.
		{
			PhysicsWorld world = scope .();
			world.useWorldBounds = false;

			Rigidbody bodyA = world.AddBody(.Zero, 1.0f, true, 0.0f);
			bodyA.SetBoxShape(2.0f, 2.0f);
			Rigidbody bodyB = world.AddBody(.(0.5f, 0.0f), 1.0f, true, 0.0f);
			bodyB.SetBoxShape(2.0f, 2.0f);

			world.Step(PhysicsSettings.DeltaTime);
			world.ComputeBroadphasePairs(pairs);
			Check(pairs.Count == 0, "static-vs-static pairs are culled");
		}

		// Static vs awake dynamic: the pair must be present.
		{
			PhysicsWorld world = scope .();
			world.useWorldBounds = false;

			Rigidbody ground = world.AddBody(.Zero, 1.0f, true, 0.0f);
			ground.SetBoxShape(2.0f, 2.0f);
			Rigidbody body = world.AddBody(.(0.5f, 0.0f), 1.0f, false, 0.0f);
			body.SetCircleShape(0.5f);

			world.Step(PhysicsSettings.DeltaTime);
			world.ComputeBroadphasePairs(pairs);
			Check(ContainsPair(pairs, BroadphaseTree.MakePairKey((int)ground.id.index, (int)body.id.index)),
				"static-vs-awake-dynamic pair is emitted");
		}

		// Filters: overlapping categories that reject each other produce nothing.
		{
			PhysicsWorld world = scope .();
			world.useWorldBounds = false;

			Rigidbody bodyA = world.AddBody(.Zero, 1.0f, false, 0.0f);
			bodyA.AddCircleShape(0.5f, 0.0f, 0.4f, .Zero, .(0x00000002, 0x00000002, 0));
			Rigidbody bodyB = world.AddBody(.(0.6f, 0.0f), 1.0f, false, 0.0f);
			bodyB.AddCircleShape(0.5f, 0.0f, 0.4f, .Zero, .(0x00000004, 0x00000004, 0));

			world.Step(PhysicsSettings.DeltaTime);
			world.ComputeBroadphasePairs(pairs);
			Check(pairs.Count == 0, "CollisionFilter rejects disjoint category/mask pairs");
		}

		// Sleeping vs sleeping and sleeping vs static: AABBs overlap (within the
		// margin) but both bodies are asleep, so there is nothing to simulate.
		{
			PhysicsWorld world = scope .();
			world.useWorldBounds = false;

			Rigidbody sleeperA = world.AddBody(.Zero, 1.0f, false, 0.0f);
			sleeperA.SetCircleShape(0.2f);
			Rigidbody sleeperB = world.AddBody(.(0.5f, 0.0f), 1.0f, false, 0.0f);
			sleeperB.SetCircleShape(0.2f);
			Rigidbody solid = world.AddBody(.(0.0f, 5.0f), 1.0f, true, 0.0f);
			solid.SetCircleShape(0.2f);
			Rigidbody sleeperC = world.AddBody(.(0.5f, 5.0f), 1.0f, false, 0.0f);
			sleeperC.SetCircleShape(0.2f);

			for (int i = 0; i < 45; i++)
				world.Step(PhysicsSettings.DeltaTime);

			Check(world.IsBodySleeping(sleeperA.id) && world.IsBodySleeping(sleeperB.id),
				"the touching-margin pair is asleep");
			Check(world.IsBodySleeping(sleeperC.id), "the static-adjacent body is asleep");

			// The pair must have existed while awake (proves the AABBs overlap).
			world.WakeBody(sleeperA.id);
			world.WakeBody(sleeperB.id);
			world.WakeBody(sleeperC.id);
			world.ComputeBroadphasePairs(pairs);
			Check(ContainsPair(pairs, BroadphaseTree.MakePairKey((int)sleeperA.id.index, (int)sleeperB.id.index)),
				"the sleepers' AABBs do overlap once awake");
			Check(ContainsPair(pairs, BroadphaseTree.MakePairKey((int)solid.id.index, (int)sleeperC.id.index)),
				"the static-adjacent AABBs do overlap once awake");

			for (int i = 0; i < 45; i++)
				world.Step(PhysicsSettings.DeltaTime);

			world.ComputeBroadphasePairs(pairs);
			Check(pairs.Count == 0, "sleeping-vs-sleeping and sleeping-vs-static pairs are culled");
		}
	}

	private static void TestDeterministicPairs()
	{
		PhysicsWorld worldA = scope .();
		worldA.useWorldBounds = false;
		List<BodyId> bodiesA = scope .();
		BuildScene(worldA, bodiesA);

		PhysicsWorld worldB = scope .();
		worldB.useWorldBounds = false;
		List<BodyId> bodiesB = scope .();
		BuildScene(worldB, bodiesB);

		for (int i = 0; i < 30; i++)
		{
			worldA.Step(PhysicsSettings.DeltaTime);
			worldB.Step(PhysicsSettings.DeltaTime);
		}

		List<uint64> pairsA = scope .();
		List<uint64> pairsB = scope .();
		worldA.ComputeBroadphasePairs(pairsA);
		worldB.ComputeBroadphasePairs(pairsB);

		bool equal = pairsA.Count == pairsB.Count;
		if (equal)
		{
			for (int i = 0; i < pairsA.Count; i++)
			{
				if (pairsA[i] != pairsB[i])
				{
					equal = false;
					break;
				}
			}
		}

		Check(equal, "identical scenes emit identical broadphase pair lists");
		Check(worldA.ComputeStateHash() == worldB.ComputeStateHash(),
			"sleeping state is bit-identical across identical scenes");
	}

	private static void BuildScene(PhysicsWorld world, List<BodyId> bodies)
	{
		bodies.Clear();

		Rigidbody floor = world.AddBody(.(0.0f, -3.0f), 1.0f, true, 0.0f);
		floor.SetBoxShape(30.0f, 1.0f);
		bodies.Add(floor.id);

		Rigidbody leftWall = world.AddBody(.(-7.0f, 1.0f), 1.0f, true, 0.0f);
		leftWall.SetBoxShape(2.0f, 2.0f);
		bodies.Add(leftWall.id);

		Rigidbody rightWall = world.AddBody(.(7.0f, 1.0f), 1.0f, true, 0.0f);
		rightWall.SetBoxShape(2.0f, 2.0f);
		bodies.Add(rightWall.id);

		for (int i = 0; i < 6; i++)
		{
			Rigidbody circle = world.AddBody(.(-5.0f + (float)i * 2.0f, 0.5f), 1.0f, false, 0.0f);
			circle.SetCircleShape(0.4f, 0.0f, 0.4f);
			bodies.Add(circle.id);
		}

		// Overlapping boxes: their AABBs and shapes intersect, which produces
		// resolved contacts early and a quiet, sleeping cluster later.
		for (int i = 0; i < 4; i++)
		{
			Rigidbody boxBody = world.AddBody(.(-1.0f + (float)i * 0.7f, 3.0f), 1.0f, false, 0.0f);
			boxBody.SetBoxShape(0.8f, 0.8f, 0.0f, 0.4f);
			bodies.Add(boxBody.id);
		}

		// Overlapping AABBs whose filters reject the pair. They are tracked in the
		// brute-force comparison with the same filter rule.
		Rigidbody filterA = world.AddBody(.(0.0f, -6.0f), 1.0f, false, 0.0f);
		filterA.AddCircleShape(0.4f, 0.0f, 0.4f, .Zero, .(0x00000002, 0x00000002, 0));
		bodies.Add(filterA.id);

		Rigidbody filterB = world.AddBody(.(0.3f, -6.0f), 1.0f, false, 0.0f);
		filterB.AddCircleShape(0.4f, 0.0f, 0.4f, .Zero, .(0x00000004, 0x00000004, 0));
		bodies.Add(filterB.id);
	}

	// O(N^2) reference implementation of the broadphase contract: margin-expanded
	// AABB overlap, both filters, static-vs-static and sleeping-vs-sleeping/static
	// culling, and canonical pair keys.
	private static void ComputeBruteForcePairs(PhysicsWorld world, List<BodyId> bodies, List<uint64> pairs)
	{
		pairs.Clear();
		float margin = PhysicsSettings.BroadphaseMargin;

		for (int i = 0; i < bodies.Count; i++)
		{
			BodyId bodyA = bodies[i];
			if (!world.IsBodyValid(bodyA) || world.GetShapeCount(bodyA) == 0)
				continue;

			for (int j = i + 1; j < bodies.Count; j++)
			{
				BodyId bodyB = bodies[j];
				if (!world.IsBodyValid(bodyB) || world.GetShapeCount(bodyB) == 0)
					continue;

				bool staticA = world.IsStatic(bodyA);
				bool staticB = world.IsStatic(bodyB);
				if (staticA && staticB)
					continue;

				bool sleepingA = world.IsBodySleeping(bodyA);
				bool sleepingB = world.IsBodySleeping(bodyB);
				if (sleepingA && (sleepingB || staticB))
					continue;
				if (sleepingB && staticA)
					continue;

				AABB aabbA;
				AABB aabbB;
				if (!world.TryGetBodyAABB(bodyA, out aabbA))
					continue;
				if (!world.TryGetBodyAABB(bodyB, out aabbB))
					continue;
				if (!aabbA.Expanded(margin).Overlaps(aabbB.Expanded(margin)))
					continue;

				CollisionFilter filterA;
				CollisionFilter filterB;
				if (!world.TryGetBodyFilter(bodyA, out filterA))
					continue;
				if (!world.TryGetBodyFilter(bodyB, out filterB))
					continue;
				if (!filterA.ShouldCollide(filterB))
					continue;

				pairs.Add(BroadphaseTree.MakePairKey((int)bodyA.index, (int)bodyB.index));
			}
		}
	}

	private static bool ContainsPair(List<uint64> pairs, uint64 pairKey)
	{
		for (int i = 0; i < pairs.Count; i++)
		{
			if (pairs[i] == pairKey)
				return true;
		}
		return false;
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

	private static void CheckVector(Vector2D actual, Vector2D expected, float tolerance, String message)
	{
		checks++;
		if (Math.Abs(actual.x - expected.x) > tolerance || Math.Abs(actual.y - expected.y) > tolerance)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {message} (actual ({actual.x}, {actual.y}), expected ({expected.x}, {expected.y}))");
		}
	}
}
