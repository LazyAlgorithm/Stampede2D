using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Globals;
using Stampede2D.Joints;
using Stampede2D.Ropes;

namespace Example;

// Headless checks for the rope builder. Run with `Example --test-rope`.
//
// A rope is a chain of capsule links pinned end-to-end by revolute joints, with
// the first link pinned to the world. The checks cover the link/joint counts, a
// full-length stable hang that keeps its link spacing, and a sideways kick that
// swings the rope without it coming apart or going non-finite.
public static class RopeTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestRopeHangsAndStaysLinked();
		TestRopeSwings();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	private static void TestRopeHangsAndStaysLinked()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		List<Rigidbody> links = scope .();
		List<JointId> joints = scope .();
		int built = Rope.Build(world, .(0.0f, 10.0f), .(0.0f, 4.0f), 12, 0.08f, 0.18f, links, joints);

		Check(built == 12 && links.Count == 12, scope $"the rope builds 12 links ({links.Count})");
		Check(joints.Count == 12, scope $"the rope builds a world pin plus 11 inter-link pins ({joints.Count})");

		bool jointsValid = true;
		for (int i = 0; i < joints.Count; i++)
		{
			if (!world.IsJointValid(joints[i]))
				jointsValid = false;
		}
		Check(jointsValid, "every rope pin joint is valid");

		for (int tick = 0; tick < 300; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		bool finite = true;
		float lowestY = 1000.0f;
		for (int i = 0; i < links.Count; i++)
		{
			Vector2D position = links[i].position;
			if (position.x.IsNaN || position.y.IsNaN || links[i].rotation.IsNaN)
				finite = false;
			lowestY = Math.Min(lowestY, position.y);
		}
		Check(finite, "the hanging rope stays finite");
		Check(lowestY > 3.8f && lowestY < 4.8f,
			scope $"the rope hangs to its full length (lowest link y {lowestY})");

		// Consecutive link centers stay one link length apart, so the pinned rope
		// neither stretches nor compresses while hanging.
		float linkLength = 6.0f / 12.0f;
		float maxSpacingError = 0.0f;
		for (int i = 1; i < links.Count; i++)
			maxSpacingError = Math.Max(maxSpacingError, Math.Abs((links[i].position - links[i - 1].position).Length - linkLength));
		Check(maxSpacingError < 0.02f,
			scope $"the pinned rope keeps its link spacing (max error {maxSpacingError} m)");
	}

	private static void TestRopeSwings()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		List<Rigidbody> links = scope .();
		Rope.Build(world, .(0.0f, 10.0f), .(0.0f, 4.0f), 12, 0.08f, 0.18f, links, null);
		world.SetVelocity(links[links.Count - 1].id, .(3.0f, 0.0f));

		float maxX = 0.0f;
		bool finite = true;
		for (int tick = 0; tick < 300; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			Vector2D position = links[links.Count - 1].position;
			if (position.x.IsNaN || position.y.IsNaN)
				finite = false;
			maxX = Math.Max(maxX, Math.Abs(position.x));
		}

		Check(finite, "the swinging rope stays finite");
		Check(maxX > 0.3f, scope $"the kicked rope swings sideways (max |x| {maxX})");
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
