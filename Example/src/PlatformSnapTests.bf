using System;
using Stampede2D;
using Stampede2D.Bodies;

namespace Example;

// `Example --test-platform-snap`: snapped bodies treat a kinematic platform as still ground.
public static class PlatformSnapTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		// Sideways and vertical start/stop, with and without the option.
		for (Vector2D velocity in Vector2D[2](.(4.0f, 0.0f), .(0.0f, 4.0f)))
		{
			float snapped = Drift(velocity, true);
			float loose = Drift(velocity, false);
			Check(snapped < 0.03f, scope $"snapped stack stays put at ({velocity.x}, {velocity.y}): {snapped}");
			Check(loose > 0.2f, scope $"loose stack keeps its inertia at ({velocity.x}, {velocity.y}): {loose}");
		}
		CheckRollback();
		Check(CharacterDrift(true) < 0.03f, "snapped character moves with the platform");
		Check(CharacterDrift(false) > 1.0f, "loose character is left behind");

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	private static Rigidbody Platform(PhysicsWorld world)
	{
		Rigidbody platform = world.AddBody(.(0.0f, 0.0f), mass: 1.0f);
		platform.AddBoxShape(8.0f, 0.5f, 0.0f, 0.6f);
		world.SetMotion(platform.id, .Kinematic);
		return platform;
	}

	// Largest movement of two stacked crates relative to the platform. The platform
	// waits long enough for them to sleep, then starts and stops abruptly twice.
	private static float Drift(Vector2D velocity, bool snap)
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;
		Rigidbody platform = Platform(world);
		Rigidbody[2] crates;
		for (int i < 2)
		{
			crates[i] = world.AddBody(.(0.0f, 0.65f + 0.8f * i), mass: 1.0f);
			crates[i].AddBoxShape(0.8f, 0.8f, 0.0f, 0.6f);
			crates[i].snapToPlatform = snap;
		}
		for (int step < 180)
			world.Step();

		Vector2D[2] start;
		for (int i < 2)
			start[i] = crates[i].position - platform.position;

		float drift = 0.0f;
		for (int step < 240)
		{
			int phase = step / 60;
			bool moving = phase % 2 == 0;
			platform.velocity = moving ? velocity : .Zero;
			world.Step();
			for (int i < 2)
				drift = Math.Max(drift, (crates[i].position - platform.position - start[i]).Length);
		}
		return drift;
	}

	// The ridden platform is saved state: a replay across a stop must match.
	private static void CheckRollback()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;
		Rigidbody platform = Platform(world);
		Rigidbody crate = world.AddBody(.(0.0f, 0.65f), mass: 1.0f);
		crate.AddBoxShape(0.8f, 0.8f, 0.0f, 0.6f);
		crate.snapToPlatform = true;
		platform.velocity = .(4.0f, 0.0f);
		for (int step < 60)
			world.Step();

		world.SaveSnapshot();
		uint64[2] hashes;
		for (int run < 2)
		{
			if (run == 1)
				Check(world.RestoreSnapshot(), "snapshot restores");
			platform.velocity = .Zero;
			for (int step < 30)
				world.Step();
			hashes[run] = world.ComputeStateHash();
		}
		Check(hashes[0] == hashes[1], "replay matches after restore");
	}

	private static float CharacterDrift(bool snap)
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;
		Rigidbody platform = Platform(world);
		CharacterController2D character = .();
		character.snapToPlatform = snap;
		character.position = .(0.0f, 1.07f);
		float offset = 0.0f;
		for (int step < 150)
		{
			// Settle, run, stop.
			platform.velocity = step >= 30 && step < 90 ? .(3.0f, 0.0f) : .Zero;
			world.Step();
			character.Move(world, .(0.0f, -1.0f), world.fixedDeltaTime);
			if (step == 29)
				offset = character.position.x - platform.position.x;
		}
		return Math.Abs(character.position.x - platform.position.x - offset);
	}

	private static void Check(bool condition, StringView label)
	{
		checks++;
		if (condition)
			return;
		failures++;
		Console.WriteLine(scope $"FAIL: {label}");
	}
}
