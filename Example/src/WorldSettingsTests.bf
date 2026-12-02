using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Globals;

namespace Example;

// Headless checks for per-world gravity, the fixed timestep and per-body
// gravity multipliers. Run with `Example --test-world-settings`.
public static class WorldSettingsTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestDefaultGravity();
		TestPerWorldGravity();
		TestGravityVector();
		TestFixedTimestep();
		TestGravityMultiplier();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	private static void TestDefaultGravity()
	{
		PhysicsWorld world = scope .();

		CheckNear(world.gravity.x, 0.0f, 0.000001f, "default world gravity has no x component");
		CheckNear(world.gravity.y, PhysicsSettings.GravityConstant, 0.000001f, "default world gravity uses the engine constant");
		CheckNear(world.fixedDeltaTime, PhysicsSettings.DeltaTime, 0.0000001f, "default fixed timestep uses the engine constant");
		CheckNear(world.tickRate, 60.0f, 0.0001f, "default tick rate is 60 Hz");
	}

	private static void TestPerWorldGravity()
	{
		PhysicsWorld light = scope .();
		PhysicsWorld heavy = scope .();
		light.useWorldBounds = false;
		heavy.useWorldBounds = false;

		light.gravity = .(0.0f, -10.0f);
		heavy.gravity = .(0.0f, -20.0f);

		Rigidbody lightBody = light.AddBody(.(0.0f, 10.0f));
		Rigidbody heavyBody = heavy.AddBody(.(0.0f, 10.0f));
		lightBody.AddCircleShape(0.5f);
		heavyBody.AddCircleShape(0.5f);

		const float dt = 1.0f / 60.0f;
		light.Step(dt);
		heavy.Step(dt);

		CheckNear(lightBody.velocity.y, -10.0f * dt, 0.000001f, "world A uses its own gravity");
		CheckNear(heavyBody.velocity.y, -20.0f * dt, 0.000001f, "world B uses its own gravity");
		Check(lightBody.velocity.y != heavyBody.velocity.y, "changing one world does not affect another");

		lightBody.Destroy();
		heavyBody.Destroy();
	}

	private static void TestGravityVector()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;
		world.gravity = .(3.0f, 1.0f);

		Rigidbody body = world.AddBody(.Zero);
		body.AddCircleShape(0.5f);

		const float dt = 1.0f / 60.0f;
		world.Step(dt);

		CheckNear(body.velocity.x, 3.0f * dt, 0.000001f, "gravity can point sideways");
		CheckNear(body.velocity.y, 1.0f * dt, 0.000001f, "gravity can point upward");

		body.Destroy();
	}

	private static void TestFixedTimestep()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;
		world.gravity = .(0.0f, -9.81f);

		Rigidbody body = world.AddBody(.Zero);
		body.AddCircleShape(0.5f);

		world.tickRate = 30.0f;
		CheckNear(world.fixedDeltaTime, 1.0f / 30.0f, 0.000001f, "tickRate writes fixedDeltaTime");

		world.Step();
		CheckNear(body.velocity.y, -9.81f / 30.0f, 0.000001f, "the no-argument Step uses the world timestep");
		Check(world.TickCount == 1, "the no-argument Step advances one tick");

		world.fixedDeltaTime = 1.0f / 120.0f;
		world.Step();
		CheckNear(body.velocity.y, -9.81f * (1.0f / 30.0f + 1.0f / 120.0f), 0.00001f,
			"changing fixedDeltaTime retimes subsequent steps");

		body.Destroy();
	}

	private static void TestGravityMultiplier()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;
		world.gravity = .(0.0f, -10.0f);

		Rigidbody normal = world.AddBody(.(0.0f, 10.0f));
		Rigidbody half = world.AddBody(.(2.0f, 10.0f), gravityScale: 0.5f);
		Rigidbody weightless = world.AddBody(.(4.0f, 10.0f), gravityScale: 0.0f);
		Rigidbody inverted = world.AddBody(.(6.0f, 10.0f), gravityScale: -1.0f);
		normal.AddCircleShape(0.5f);
		half.AddCircleShape(0.5f);
		weightless.AddCircleShape(0.5f);
		inverted.AddCircleShape(0.5f);

		CheckNear(half.gravityMultiplier, 0.5f, 0.000001f, "gravityMultiplier reads the body scale");
		half.gravityMultiplier = 2.0f;
		CheckNear(half.gravityScale, 2.0f, 0.000001f, "gravityMultiplier writes the body scale");

		const float dt = 1.0f / 60.0f;
		world.Step(dt);

		CheckNear(normal.velocity.y, -10.0f * dt, 0.000001f, "a default body follows world gravity");
		CheckNear(half.velocity.y, -20.0f * dt, 0.000001f, "a doubled multiplier follows twice the gravity");
		CheckNear(weightless.velocity.y, 0.0f, 0.000001f, "a zero multiplier makes the body weightless");
		CheckNear(inverted.velocity.y, 10.0f * dt, 0.000001f, "a negative multiplier flips gravity");

		normal.Destroy();
		half.Destroy();
		weightless.Destroy();
		inverted.Destroy();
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

	private static void CheckNear(float actual, float expected, float tolerance, String message)
	{
		checks++;
		if (Math.Abs(actual - expected) > tolerance)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {message} (actual {actual}, expected {expected})");
		}
	}
}
