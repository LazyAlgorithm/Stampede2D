using System;
using Stampede2D;
using Stampede2D.Bodies;

namespace Example;

// Headless checks for the unbounded world. Run with `Example --test-world-extent`.
public static class WorldExtentTests
{
	private static int checks;
	private static int failures;

	// Float spacing is ~0.004 m at 50 000 m, so relative behaviour is only expected
	// to match the origin scene to ~0.1 m after 4 s (friction contacts amplify rounding); stated tolerance: 0.25 m.
	private const float tolerance = 0.25f;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestRelativeToOrigin();
		TestOutOfWorld();
		TestClampUnchanged();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// A ground, a two-box stack and a circle dropped onto it, offset by (ox, oy).
	private static void BuildScene(PhysicsWorld world, float ox, float oy, Rigidbody[] bodies)
	{
		Rigidbody ground = world.AddBody(.(ox, oy), mass: 1.0f, isStatic: true);
		ground.AddBoxShape(20.0f, 1.0f);
		bodies[0] = world.AddBody(.(ox, oy + 1.0f), mass: 1.0f);
		bodies[0].AddBoxShape(1.0f, 1.0f);
		bodies[1] = world.AddBody(.(ox + 0.1f, oy + 2.2f), mass: 1.0f);
		bodies[1].AddBoxShape(1.0f, 1.0f);
		bodies[2] = world.AddBody(.(ox + 3.0f, oy + 4.0f), mass: 1.0f);
		bodies[2].AddCircleShape(0.5f);
		bodies[2].velocity = .(-2.0f, 0.0f);
	}

	private static void TestRelativeToOrigin()
	{
		float[3] offsets = .(0.0f, 50000.0f, -50000.0f);
		float[3][2] result = .();
		for (int s = 0; s < 3; s++)
		{
			PhysicsWorld world = scope .();
			Rigidbody[] bodies = scope .[3];
			BuildScene(world, offsets[s], offsets[s], bodies);
			for (int i = 0; i < 240; i++)
				world.Step();

			float worst = 0.0f;
			for (int b = 0; b < 3; b++)
			{
				Vector2D p = bodies[b].position;
				if (s == 0)
				{
					result[b][0] = p.x;
					result[b][1] = p.y;
				}
				else
				{
					worst = Math.Max(worst, Math.Abs((p.x - offsets[s]) - result[b][0]));
					worst = Math.Max(worst, Math.Abs((p.y - offsets[s]) - result[b][1]));
				}
				Check(p.x == p.x && p.y == p.y, "no NaN at large coordinates");
			}
			if (s > 0)
				Check(worst <= tolerance, scope $"scene at {offsets[s]} m matches the origin scene within {tolerance} m (worst {worst})");
		}
	}

	private static void TestOutOfWorld()
	{
		PhysicsWorld world = scope .();
		world.maxCoordinate = 100.0f;
		world.gravity = .Zero;

		Rigidbody runner = world.AddBody(.(99.0f, 0.0f), mass: 1.0f);
		runner.AddCircleShape(0.5f);
		runner.velocity = .(60.0f, 0.0f);
		Rigidbody inside = world.AddBody(.Zero, mass: 1.0f);
		inside.AddCircleShape(0.5f);
		Rigidbody nan = world.AddBody(.(0.0f, 5.0f), mass: 1.0f);
		nan.AddCircleShape(0.5f);
		// The public API refuses NaN, so the safety net is fed through storage.
		int nanIndex;
		Check(world.[Friend]storage.TryGetIndex(nan.id, out nanIndex), "NaN body index");
		world.[Friend]storage.velocities[nanIndex] = .(float.NaN, 0.0f);

		for (int i = 0; i < 30; i++)
			world.Step();

		Check(world.IsBodyOutOfWorld(runner.id), "body past maxCoordinate is flagged OutOfWorld");
		Check(world.IsBodyOutOfWorld(nan.id), "non-finite body is flagged OutOfWorld");
		Check(!world.IsBodyOutOfWorld(inside.id), "body inside stays in the world");
		Check(runner.position.x == runner.position.x && Math.Abs(runner.position.x) <= 100.0f, "frozen body has finite position");
		Check(nan.position.x == nan.position.x, "NaN body is reset to a finite position");
		CheckNear(runner.velocity.x, 0.0f, 0.0f, "frozen body has zero velocity");
		Vector2D frozen = runner.position;
		world.Step();
		Check(runner.position.x == frozen.x && runner.position.y == frozen.y, "frozen body no longer moves");
	}

	private static void TestClampUnchanged()
	{
		PhysicsWorld world = scope .();
		Check(world.worldBoundsMode == .Unbounded, "new worlds are Unbounded");
		world.SetWorldBounds(16.0f, 12.0f);
		Check(world.worldBoundsMode == .Clamp, "SetWorldBounds selects Clamp");

		Rigidbody ball = world.AddBody(.(8.0f, 6.0f), mass: 1.0f);
		ball.AddCircleShape(0.5f);
		ball.velocity = .(30.0f, 30.0f);
		for (int i = 0; i < 300; i++)
			world.Step();
		Check(ball.position.x >= 0.0f && ball.position.x <= 16.0f && ball.position.y >= 0.0f && ball.position.y <= 12.0f, "clamp mode keeps the body inside the bounds");
		Check(!world.IsBodyOutOfWorld(ball.id), "clamped body is never OutOfWorld");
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

	private static void CheckNear(float actual, float expected, float tol, StringView message)
	{
		Check(Math.Abs(actual - expected) <= tol, message);
	}
}
