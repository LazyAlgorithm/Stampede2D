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
			List<nVector2> vertices = scope .();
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
			nVector2 position = .(9.0f + 0.72f * (float)column, 7.0f + 1.05f * (float)row);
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
				nVector2[6] hexagon = .(
					.(0.36f, 0.0f),
					.(0.18f, 0.312f),
					.(-0.18f, 0.312f),
					.(-0.36f, 0.0f),
					.(-0.18f, -0.312f),
					.(0.18f, -0.312f));
				body = world.AddBody(position, mass: mass);
				body.AddPolygonShape(Span<nVector2>(&hexagon[0], 6), 0.2f, 0.55f);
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
			nVector2 position = .(-4.0f + 1.2f * (float)column, 2.0f + 1.0f * (float)row);
			Rigidbody body = world.AddBody(position, mass: 1.0f);
			body.AddCapsuleShape(0.28f, 0.17f, 0.2f, 0.55f);
			body.rotation = 0.01f * (float)((i * 37) % 628);
			bodies.Add(body);
		}

		for (int tick = 0; tick < PileTicks; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		ReportPile(label, world, bodies);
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
