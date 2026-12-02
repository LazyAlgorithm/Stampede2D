using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Joints;

namespace Example;

// Headless checks for motion types. Run with `Example --test-motion`.
public static class MotionTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestTransitions();
		TestTargetArrival();
		TestPlatformCarry();
		TestPush();
		TestStepMotion();
		TestParity();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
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

	private static void StepN(PhysicsWorld world, int count)
	{
		for (int i = 0; i < count; i++)
			world.Step();
	}

	private static void TestTransitions()
	{
		BodyMotion[3] all = .(.Static, .Kinematic, .Dynamic);
		for (int from = 0; from < 3; from++)
		{
			for (int to = 0; to < 3; to++)
			{
				PhysicsWorld world = scope .(0);
				world.gravity = .Zero;
				Rigidbody body = world.AddBody(.(1.0f, 2.0f), mass: 2.0f);
				body.AddBoxShape(1.0f, 1.0f);
				Rigidbody anchor = world.AddBody(.(4.0f, 2.0f), mass: 1.0f, isStatic: true);
				anchor.AddBoxShape(1.0f, 1.0f);
				JointId joint = body.AddDistanceJoint(anchor, .(1.0f, 2.0f), .(4.0f, 2.0f));
				body.motion = all[from];
				world.Step();
				String label = scope $"{all[from]}->{all[to]}";

				BodyMotion now = .Static;
				world.TryGetMotion(body.id, out now);
				Check(now == all[from], scope $"{label}: start motion");

				if (all[from] == .Kinematic)
					body.SetKinematicTarget(.(1.0f, 5.0f), 0.0f);
				body.velocity = .(1.0f, 1.0f);
				body.angularVelocity = 1.0f;
				body.ApplyForce(.(5.0f, 0.0f));
				world.Step();
				Vector2D before = body.position;
				float rotationBefore = body.rotation;
				body.motion = all[to];
				world.Step();

				world.TryGetMotion(body.id, out now);
				Check(now == all[to], scope $"{label}: motion applied");
				Check(body.IsValid && body.shapeCount == 1 && world.IsJointValid(joint), scope $"{label}: identity, shape and joint kept");
				if (from == to)
				{
					Check(all[from] == .Kinematic ? Math.Abs(body.position.y - 5.0f) < 0.001f : body.velocity.LengthSquared > 0.25f, scope $"{label}: same-type is a no-op");
					continue;
				}

				Check(Math.Abs(body.rotation - rotationBefore) < 0.001f, scope $"{label}: rotation kept");
				if (all[to] != .Dynamic)
				{
					Check(body.velocity.LengthSquared < 0.0001f && Math.Abs(body.angularVelocity) < 0.0001f, scope $"{label}: velocity cleared");
					Vector2D moved = body.position - before;
					Check(moved.LengthSquared < 0.01f, scope $"{label}: pose kept, target cleared");
				}
				else
				{
					// Dynamic again: mass back, no leftover force or velocity.
					Check(Math.Abs(body.mass - 2.0f) < 0.0001f, scope $"{label}: mass recomputed");
					Check(Math.Abs(body.velocity.x) < 0.5f, scope $"{label}: force and velocity cleared");
				}
			}
		}
	}

	private static void TestTargetArrival()
	{
		PhysicsWorld world = scope .(0);
		Rigidbody body = world.AddBody(.(0.0f, 5.0f), mass: 1.0f);
		body.AddBoxShape(1.0f, 1.0f);
		body.motion = .Kinematic;
		world.Step();
		body.SetKinematicTarget(.(3.0f, 6.0f), 0.5f);
		world.Step();
		Check(Math.Abs(body.position.x - 3.0f) < 0.0001f && Math.Abs(body.position.y - 6.0f) < 0.0001f && Math.Abs(body.rotation - 0.5f) < 0.0001f, "kinematic target reached in one step");
		StepN(world, 5);
		Check(body.velocity.LengthSquared < 0.0001f && Math.Abs(body.position.x - 3.0f) < 0.0001f, "kinematic holds the target, gravity ignored");

		// Plain velocity integration, gravity-free.
		Rigidbody mover = world.AddBody(.(0.0f, 20.0f), mass: 1.0f);
		mover.AddBoxShape(1.0f, 1.0f);
		mover.motion = .Kinematic;
		mover.velocity = .(2.0f, 0.0f);
		StepN(world, 60);
		Check(mover.position.x > 1.5f, "kinematic integrates its own velocity");
	}

	private static void TestPlatformCarry()
	{
		PhysicsWorld world = scope .(0);
		Rigidbody floor = world.AddBody(.(0.0f, -5.0f), mass: 1.0f, isStatic: true);
		floor.AddBoxShape(100.0f, 1.0f);
		Rigidbody platform = world.AddBody(.(0.0f, 0.0f), mass: 1.0f);
		platform.AddBoxShape(10.0f, 1.0f, friction: 1.0f);
		platform.motion = .Kinematic;
		Rigidbody crate = world.AddBody(.(0.0f, 1.0f), mass: 1.0f);
		crate.AddBoxShape(1.0f, 1.0f, friction: 1.0f);
		Vector2D crateStart = crate.position;
		float floorY = floor.position.y;
		platform.velocity = .(1.0f, 0.0f);
		StepN(world, 180);
		Check(Math.Abs(platform.position.y) < 0.0001f && platform.position.x > 2.5f, "platform ignores the crate's weight and the static floor");
		Check(crate.position.x - crateStart.x > 2.0f, "friction carries the crate with the platform");
		Check(crate.position.y > 0.5f && floorY == floor.position.y, "crate rides on top");
	}

	private static void TestPush()
	{
		PhysicsWorld world = scope .(0);
		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), mass: 1.0f, isStatic: true);
		floor.AddBoxShape(100.0f, 1.0f);
		Rigidbody[3] stack = .();
		for (int i = 0; i < 3; i++)
		{
			stack[i] = world.AddBody(.(5.0f, 0.5f + (float)i), mass: 1.0f);
			stack[i].AddBoxShape(1.0f, 1.0f);
		}
		Rigidbody pusher = world.AddBody(.(0.0f, 0.5f), mass: 1.0f);
		pusher.AddBoxShape(1.0f, 1.0f);
		pusher.motion = .Kinematic;
		pusher.velocity = .(2.0f, 0.0f);
		StepN(world, 240);
		Check(stack[0].position.x > 5.5f, "kinematic pusher moves the stack");
		Check(pusher.velocity.x == 2.0f, "pusher velocity unchanged by contacts");
	}

	private static void TestStepMotion()
	{
		PhysicsWorld world = scope .(0);
		Rigidbody follower = world.AddBody(.(0.0f, 3.0f), mass: 1.0f);
		follower.AddBoxShape(1.0f, 1.0f);
		Rigidbody sensorTarget = world.AddBody(.(2.0f, 3.0f), mass: 1.0f, isStatic: true);
		sensorTarget.AddBoxShape(1.0f, 1.0f);
		follower.SetStepTarget(.(0.5f, 3.0f), 0.0f);
		world.Step();
		Check(Math.Abs(follower.position.x - 0.5f) < 0.0001f && Math.Abs(follower.position.y - 3.0f) < 0.0001f, "step motion reaches its pose despite gravity");
		BodyMotion now = .Static;
		world.TryGetMotion(follower.id, out now);
		Check(now == .Dynamic, "step-motion body stays dynamic");

		// Drive it into the static body: contacts are still reported.
		int contacts = 0;
		for (int i = 0; i < 30; i++)
		{
			follower.SetStepTarget(.(0.5f + 0.1f * (float)(i + 1), 3.0f), 0.0f);
			world.Step();
			if (world.GetContactEventCount() > 0)
				contacts++;
		}
		Check(contacts > 0, "step-motion body reports contacts");
	}

	private static void Build(PhysicsWorld world, Rigidbody[] bodies)
	{
		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), mass: 1.0f, isStatic: true);
		floor.AddBoxShape(60.0f, 1.0f);
		bodies[0] = world.AddBody(.(0.0f, 0.5f), mass: 1.0f);
		bodies[0].AddBoxShape(6.0f, 0.5f, friction: 1.0f);
		bodies[0].motion = .Kinematic;
		bodies[0].velocity = .(1.0f, 0.0f);
		for (int i = 1; i < 6; i++)
		{
			bodies[i] = world.AddBody(.(-1.0f + (float)i * 0.4f, 1.2f + (float)i * 1.1f), mass: 1.0f);
			bodies[i].AddBoxShape(1.0f, 1.0f);
		}
		bodies[6] = world.AddBody(.(10.0f, 3.0f), mass: 1.0f);
		bodies[6].AddCircleShape(0.5f);
		bodies[6].SetStepTarget(.(9.0f, 3.0f), 0.0f);
	}

	private static void TestParity()
	{
		PhysicsWorld single = scope .(0);
		PhysicsWorld quad = scope .(4);
		Rigidbody[] a = scope .[7];
		Rigidbody[] b = scope .[7];
		Build(single, a);
		Build(quad, b);
		int mismatches = 0;
		for (int tick = 0; tick < 600; tick++)
		{
			single.Step();
			quad.Step();
			if (single.ComputeStateHash() != quad.ComputeStateHash())
				mismatches++;
		}
		Check(mismatches == 0, "ST/MT hashes match over 600 ticks");
	}
}
