using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Globals;

namespace Example;

// Regression checks for settled piles and the capsule contact margin. Run with
// `Example --test-sleep-pile`; no window is created.
//
// Capsules used to never sleep in piles: near-parallel capsule contacts flipped
// every tick between the 2-point side branch and the 1-point closest-feature
// branch, leaving the whole contact island permanently above the sleep
// tolerance. These scenes require every body in each pile to sleep.
public static class SleepPileTests
{
	private static int checks;
	private static int failures;

	const int PileBodyCount = 40;
	const int PileTicks = 1800;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		RunPile("boxes/chain", 1, true);
		RunPile("mixed/chain", 4, true);
		RunPile("mixed/flat", 4, false);
		RunPile("capsule/flat", 2, false);
		RunPile("capsule/chain", 2, true);
		RunCapsuleGrid("capsule grid", PileBodyCount);
		TestWakeSelectivity();
		TestSubToleranceSettles();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// mix: 0 circle, 1 box, 2 capsule, 3 polygon, 4 mixed.
	private static void RunPile(String label, int mix, bool chainTerrain)
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		if (chainTerrain)
		{
			List<Vector2D> vertices = scope .();
			vertices.Add(.(2.0f, 6.0f));
			vertices.Add(.(6.0f, 3.0f));
			vertices.Add(.(10.0f, 1.5f));
			vertices.Add(.(14.0f, 2.5f));
			vertices.Add(.(18.0f, 6.0f));
			Rigidbody terrain = world.AddBody(.Zero, mass: 1.0f, isStatic: true);
			terrain.AddChainShape(vertices, false, 0.15f, 0.85f);
		}
		else
		{
			Rigidbody floor = world.AddBody(.(12.0f, 0.0f), mass: 1.0f, isStatic: true);
			floor.SetBoxShape(200.0f, 1.0f, 0.15f, 0.85f);

			Rigidbody leftWall = world.AddBody(.(0.0f, 8.0f), mass: 1.0f, isStatic: true);
			leftWall.SetBoxShape(1.0f, 16.0f, 0.15f, 0.85f);
			Rigidbody rightWall = world.AddBody(.(24.0f, 8.0f), mass: 1.0f, isStatic: true);
			rightWall.SetBoxShape(1.0f, 16.0f, 0.15f, 0.85f);
		}

		List<Rigidbody> bodies = scope .();
		for (int i = 0; i < PileBodyCount; i++)
		{
			int column = i % 8;
			int row = i / 8;
			Vector2D position = .(9.0f + 0.72f * (float)column, 7.0f + 1.05f * (float)row);
			float mass = 0.8f + 0.1f * (float)(i % 5);

			Rigidbody body;
			int kind = mix >= 4 ? (i % 4) : mix;
			if (kind == 0)
			{
				body = world.AddBody(position, mass: mass);
				body.SetCircleShape(0.32f, 0.2f, 0.55f);
			}
			else if (kind == 1)
			{
				body = world.AddBody(position, mass: mass);
				body.AddBoxShape(0.62f, 0.52f, 0.2f, 0.55f);
			}
			else if (kind == 2)
			{
				body = world.AddBody(position, mass: mass);
				body.AddCapsuleShape(0.28f, 0.17f, 0.2f, 0.55f);
			}
			else
			{
				Vector2D[6] hexagon = .(
					.(0.36f, 0.0f),
					.(0.18f, 0.312f),
					.(-0.18f, 0.312f),
					.(-0.36f, 0.0f),
					.(-0.18f, -0.312f),
					.(0.18f, -0.312f));
				body = world.AddBody(position, mass: mass);
				body.AddPolygonShape(Span<Vector2D>(&hexagon[0], 6), 0.2f, 0.55f);
			}

			body.rotation = 0.01f * (float)((i * 37) % 628);
			bodies.Add(body);
		}

		for (int tick = 0; tick < PileTicks; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		ReportPile(label, world, bodies);
	}

	// A dense capsule-only grid with arbitrary starting angles. This is the scene
	// that reproduced the permanent capsule rocking: every capsule must sleep.
	private static void RunCapsuleGrid(String label, int count)
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.(0.0f, 0.0f), mass: 1.0f, isStatic: true);
		floor.SetBoxShape(200.0f, 1.0f, 0.15f, 0.85f);

		List<Rigidbody> bodies = scope .();
		for (int i = 0; i < count; i++)
		{
			int column = i % 8;
			int row = i / 8;
			Vector2D position = .(-4.0f + 1.2f * (float)column, 2.0f + 1.0f * (float)row);
			Rigidbody body = world.AddBody(position, mass: 1.0f);
			body.AddCapsuleShape(0.28f, 0.17f, 0.2f, 0.55f);
			body.rotation = 0.01f * (float)((i * 37) % 628);
			bodies.Add(body);
		}

		for (int tick = 0; tick < PileTicks; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		ReportPile(label, world, bodies);
	}

	// Waking one body must not walk the whole pile awake. A barely-moving body
	// wakes nothing, and a shove wakes only the body it directly touches this
	// tick; the rest were asleep during broadphase and must stay asleep.
	private static void TestWakeSelectivity()
	{
		List<Rigidbody> stack = scope .();
		PhysicsWorld world = scope .();
		BuildSettledStack(world, stack);
		Check(CountSleeping(world, stack) == stack.Count, "the wake-test stack settles fully asleep");

		world.SetVelocity(stack[0].id, .(0.02f, 0.0f));
		world.Step(PhysicsSettings.DeltaTime);
		int asleepAfterTiny = CountSleeping(world, stack);
		Check(asleepAfterTiny >= stack.Count - 1,
			scope $"a tiny nudge wakes only the nudged body ({asleepAfterTiny}/{stack.Count} still asleep)");

		List<Rigidbody> shoveStack = scope .();
		PhysicsWorld shoveWorld = scope .();
		BuildSettledStack(shoveWorld, shoveStack);
		Check(CountSleeping(shoveWorld, shoveStack) == shoveStack.Count, "the shove-test stack settles fully asleep");

		shoveWorld.SetVelocity(shoveStack[0].id, .(2.5f, 0.0f));
		shoveWorld.Step(PhysicsSettings.DeltaTime);
		int asleepAfterShove = CountSleeping(shoveWorld, shoveStack);
		Check(asleepAfterShove >= shoveStack.Count - 2,
			scope $"a shove wakes only the directly touched body ({asleepAfterShove}/{shoveStack.Count} still asleep)");
	}

	// A body nudged below the sleep tolerance is visually still; the decayed rest
	// timer must let it settle back to sleep instead of resetting forever.
	private static void TestSubToleranceSettles()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;
		Rigidbody floor = world.AddBody(.(0.0f, 0.0f), mass: 1.0f, isStatic: true);
		floor.SetBoxShape(40.0f, 1.0f, 0.15f, 0.85f);

		Rigidbody body = world.AddBody(.(0.0f, 1.2f), 1.0f);
		body.AddBoxShape(0.5f, 0.5f, 0.2f, 0.8f);
		for (int tick = 0; tick < 300; tick++)
			world.Step(PhysicsSettings.DeltaTime);
		Check(body.IsSleeping, "the sub-tolerance box settles asleep");

		world.SetVelocity(body.id, .(0.03f, 0.0f));
		world.SetAngularVelocity(body.id, 0.03f);
		for (int tick = 0; tick < 60; tick++)
			world.Step(PhysicsSettings.DeltaTime);
		Check(body.IsSleeping, "a sub-tolerance nudge settles back to sleep");
		Check(body.velocity.LengthSquared == 0.0f && body.angularVelocity == 0.0f,
			scope $"a slept body is fully at rest (v {body.velocity}, w {body.angularVelocity})");
	}

	private static void BuildSettledStack(PhysicsWorld world, List<Rigidbody> stack)
	{
		world.useWorldBounds = false;
		Rigidbody floor = world.AddBody(.(0.0f, 0.0f), mass: 1.0f, isStatic: true);
		floor.SetBoxShape(40.0f, 1.0f, 0.15f, 0.85f); // top face at y = 0.5

		stack.Clear();
		for (int i = 0; i < 4; i++)
		{
			float y = 0.75f + 0.52f * (float)i;
			Rigidbody body = world.AddBody(.(0.0f, y), mass: 1.0f);
			body.AddBoxShape(0.5f, 0.5f, 0.2f, 0.6f);
			stack.Add(body);
		}

		for (int tick = 0; tick < 900; tick++)
			world.Step(PhysicsSettings.DeltaTime);
	}

	private static int CountSleeping(PhysicsWorld world, List<Rigidbody> bodies)
	{
		int sleeping = 0;
		for (int i = 0; i < bodies.Count; i++)
		{
			if (world.IsBodySleeping(bodies[i].id))
				sleeping++;
		}
		return sleeping;
	}

	private static void ReportPile(String label, PhysicsWorld world, List<Rigidbody> bodies)
	{
		int sleeping = 0;
		float maxSpeed = 0.0f;
		float maxAngular = 0.0f;
		for (int i = 0; i < bodies.Count; i++)
		{
			if (world.IsBodySleeping(bodies[i].id))
			{
				sleeping++;
				continue;
			}
			maxSpeed = Math.Max(maxSpeed, bodies[i].velocity.Length);
			maxAngular = Math.Max(maxAngular, Math.Abs(bodies[i].angularVelocity));
		}

		Console.WriteLine(scope $"{label}: asleep {sleeping}/{bodies.Count}, awake max speed {maxSpeed:F4}, max angular {maxAngular:F4}");
		Check(sleeping == bodies.Count, scope $"{label}: every body eventually sleeps ({sleeping}/{bodies.Count})");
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
