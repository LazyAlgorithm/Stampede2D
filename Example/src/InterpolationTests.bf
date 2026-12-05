using System;
using Stampede2D;
using Stampede2D.Bodies;

namespace Example;

// Headless checks for render interpolation and force helpers. Run with
// `Example --test-interpolation`.
public static class InterpolationTests
{
	private const float Dt = 1.0f / 60.0f;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		Endpoints();
		OffsetMotion();
		Teleports();
		PointForces();
		KinematicSmoothing();
		Accumulator();
		HashIndependence();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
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

	private static void Near(float actual, float expected, float tolerance, StringView message)
	{
		Check(Math.Abs(actual - expected) <= tolerance, scope $"{message}: got {actual}, expected {expected}");
	}

	private static PhysicsWorld NewWorld()
	{
		PhysicsWorld world = new .(0);
		world.useWorldBounds = false;
		world.gravity = .Zero;
		return world;
	}

	private static Rigidbody Ball(PhysicsWorld world, float x, float y, float mass = 1.0f)
	{
		Rigidbody body = world.AddBody(.(x, y), mass);
		body.AddCircleShape(0.5f);
		body.angularDamping = 0.0f;
		return body;
	}

	private static bool PoseIs(PhysicsWorld world, BodyId id, float alpha, Vector2D position, float rotation)
	{
		BodyTransform pose;
		return world.GetInterpolatedPose(id, alpha, out pose) && pose.position.x == position.x
			&& pose.position.y == position.y && pose.rotation == rotation;
	}

	private static void Endpoints()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		Rigidbody body = Ball(world, 0.1f, 0.2f);
		body.velocity = .(7.3f, -3.1f);
		body.angularVelocity = 2.7f;
		world.Step(Dt);

		for (int i < 20)
		{
			Vector2D before = body.position;
			float turnBefore = body.rotation;
			world.Step(Dt);
			Check(PoseIs(world, body.id, 0.0f, before, turnBefore), "alpha 0 is the previous pose exactly");
			Check(PoseIs(world, body.id, 1.0f, body.position, body.rotation), "alpha 1 is the current pose exactly");
		}

		Vector2D previous = body.position;
		world.Step(Dt);
		BodyTransform half;
		world.GetInterpolatedPose(body.id, 0.5f, out half);
		Near(half.position.x, 0.5f * (previous.x + body.position.x), 0.00001f, "alpha 0.5 is the midpoint");

		BodyTransform missing;
		Check(!world.GetInterpolatedPose(BodyId.Invalid, 0.5f, out missing), "invalid body is refused");
	}

	private static void OffsetMotion()
	{
		for (int mode < 3)
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			Rigidbody body = world.AddBody(.(-2.0f, 0.0f));
			body.AddCircleShape(0.1f, offset: .(2.0f, 0.0f));
			if (mode == 1)
				world.SetMotion(body.id, .Kinematic);
			body.angularDamping = 0.0f;
			world.Step(Dt);
			float turn = 2.5f * Math.PI_f;
			if (mode == 0)
			{
				body.velocity = .(60.0f, 0.0f);
				body.angularVelocity = turn / Dt;
			}
			else if (mode == 1)
				body.SetKinematicTarget(.(-1.0f, 0.0f), turn);
			else
				body.SetStepTarget(.(-1.0f, 0.0f), turn);

			world.Step(Dt);
			BodyTransform pose;
			Check(world.GetInterpolatedPose(body.id, 0.5f, out pose), "offset render pose is available");
			Near(pose.rotation, turn * 0.5f, 0.00001f, "render angle follows a turn above two pi");
			Vector2D measured = mode == 0 ? pose.position + Vector2D(2.0f, 0.0f).Rotate(pose.rotation) : pose.position;
			Near(measured.x, mode == 0 ? 0.5f : -1.5f, 0.00001f, "interpolation follows the motion pivot on x");
			Near(measured.y, 0.0f, 0.00001f, "interpolation follows the motion pivot on y");
			Check(PoseIs(world, body.id, 0.0f, .(-2.0f, 0.0f), 0.0f)
				&& PoseIs(world, body.id, 1.0f, body.position, body.rotation), "offset render endpoints are exact origins");
		}
	}

	private static void CheckStill(PhysicsWorld world, Rigidbody body, StringView message)
	{
		for (float alpha in float[?](0.0f, 0.5f, 1.0f))
			Check(PoseIs(world, body.id, alpha, body.position, body.rotation), message);
	}

	private static void Teleports()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		Rigidbody body = Ball(world, 0.0f, 0.0f);
		body.velocity = .(6.0f, 0.0f);

		CheckStill(world, body, "spawn: no interpolation before the first step");
		world.Step(Dt);
		CheckStill(world, body, "spawn: the first step does not interpolate");
		world.Step(Dt);
		Check(!PoseIs(world, body.id, 0.0f, body.position, body.rotation), "spawn: interpolation resumes");

		world.SetPose(body.id, .(100.0f, 50.0f), 1.0f);
		world.Step(Dt);
		CheckStill(world, body, "teleport: no interpolation for its step");
		Vector2D landed = body.position;
		world.Step(Dt);
		Check(PoseIs(world, body.id, 0.0f, landed, body.rotation), "teleport: interpolation resumes");

		// A rollback between the teleport and its publish keeps the flag.
		world.DestroyBody(body.id);
		world.Step(Dt);
		Rigidbody reused = Ball(world, -4.0f, 2.0f);
		reused.velocity = .(6.0f, 0.0f);
		world.SaveSnapshot();
		world.Step(Dt);
		Check(world.RestoreSnapshot(), "restore");
		world.Step(Dt);
		CheckStill(world, reused, "reused slot after restore does not interpolate");
	}

	private static void PointForces()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		// Solid disc: I = m r^2 / 2 = 2 * 0.25 / 2 = 0.25.
		Rigidbody pushed = Ball(world, 1.0f, 1.0f, 2.0f);
		Rigidbody struck = Ball(world, 10.0f, 1.0f, 2.0f);
		world.Step(Dt);
		float inertia = pushed.GetInertia();
		Near(inertia, 0.25f, 0.0001f, "disc inertia");

		// r = (0.5, 0.25), F = (3, 4): r x F = 2 - 0.75 = 1.25.
		world.ApplyForceAtPoint(pushed.id, .(3.0f, 4.0f), .(1.5f, 1.25f));
		struck.ApplyImpulseAtPoint(.(3.0f, 4.0f), .(10.5f, 1.25f));
		world.Step(Dt);
		Near(pushed.velocity.x, 3.0f / 2.0f * Dt, 0.00001f, "force: linear x");
		Near(pushed.velocity.y, 4.0f / 2.0f * Dt, 0.00001f, "force: linear y");
		Near(pushed.angularVelocity, 1.25f / inertia * Dt, 0.00001f, "force: torque / inertia");
		Near(struck.velocity.x, 1.5f, 0.00001f, "impulse: linear x");
		Near(struck.velocity.y, 2.0f, 0.00001f, "impulse: linear y");
		Near(struck.angularVelocity, 1.25f / inertia, 0.0001f, "impulse: angular");

		float spin = pushed.angularVelocity;
		world.Step(Dt);
		Near(pushed.angularVelocity, spin, 0.00001f, "force lasts one step");

		Rigidbody locked = Ball(world, 20.0f, 0.0f);
		world.SetFreezeRotation(locked.id, true);
		locked.ApplyImpulseAtPoint(.(0.0f, 1.0f), .(21.0f, 0.0f));
		Rigidbody fixedBody = world.AddBody(.(30.0f, 0.0f), 1.0f, true);
		fixedBody.ApplyImpulseAtPoint(.(0.0f, 1.0f), .(31.0f, 0.0f));
		world.Step(Dt);
		Check(locked.angularVelocity == 0.0f && locked.velocity.y > 0.0f, "impulse honours the rotation lock");
		Check(fixedBody.velocity.y == 0.0f && fixedBody.angularVelocity == 0.0f, "static body ignores impulses");

		world.SleepBody(locked.id);
		world.Step(Dt);
		locked.ApplyImpulseAtPoint(.(1.0f, 0.0f), locked.position);
		world.Step(Dt);
		Near(locked.velocity.x, 1.0f, 0.0001f, "impulse wakes a sleeper");
	}

	private static void KinematicSmoothing()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		Rigidbody platform = world.AddBody(.Zero, 1.0f);
		platform.AddBoxShape(1.0f, 0.2f);
		world.SetMotion(platform.id, .Kinematic);
		world.Step(Dt);

		platform.SetKinematicTarget(.(1.0f, 0.5f), 0.25f, 4);
		for (int tick = 1; tick <= 4; tick++)
		{
			if (tick == 3)
				world.SaveSnapshot();
			world.Step(Dt);
			Near(platform.position.x, 0.25f * tick, 0.0001f, "smoothed target: even spacing");
			Near(platform.velocity.x, 0.25f / Dt, 0.01f, "smoothed target: constant velocity");
		}
		Check(platform.position.x == 1.0f && platform.position.y == 0.5f && platform.rotation == 0.25f, "smoothed target: lands exactly");
		uint64 hash = world.ComputeStateHash();

		Check(world.RestoreSnapshot(), "restore mid-motion");
		world.Step(Dt);
		world.Step(Dt);
		Check(world.ComputeStateHash() == hash, "smoothed target: replay after restore matches");

		world.Step(Dt);
		Check(platform.position.x == 1.0f && platform.velocity.x == 0.0f, "target holds afterwards");

		platform.SetKinematicTarget(.(2.0f, 0.5f), 0.25f);
		world.Step(Dt);
		Check(platform.position.x == 2.0f, "default target still lands in one step");

		platform.SetKinematicTarget(.(3.0f, 0.5f), 0.25f, 10);
		world.Step(Dt);
		world.SetPose(platform.id, .(-5.0f, 0.0f), 0.0f);
		world.Step(Dt);
		Check(platform.position.x == -5.0f, "teleport cancels the remaining motion");
	}

	private static void Accumulator()
	{
		FixedStepAccumulator clock = .(0.25f, 3);
		Check(clock.Advance(0.125f) == 0 && clock.Alpha == 0.5f, "half a step");
		Check(clock.Advance(0.1875f) == 1 && clock.Alpha == 0.25f, "step with remainder");
		Check(clock.Advance(-1.0f) == 0 && clock.Advance(float.NaN) == 0 && clock.Alpha == 0.25f, "bad frame times ignored");

		FixedStepAccumulator stalled = .(0.015625f, 3);
		Check(stalled.Advance(float.PositiveInfinity) == 3, "stall is capped");
		Check(stalled.Alpha >= 0.0f && stalled.Alpha < 1.0f, "alpha stays in range after a stall");
		stalled.Reset();
		Check(stalled.Alpha == 0.0f, "reset");
	}

	private static void HashIndependence()
	{
		PhysicsWorld read = NewWorld();
		defer delete read;
		PhysicsWorld unread = NewWorld();
		defer delete unread;
		Rigidbody a = Ball(read, 0.0f, 0.0f);
		Rigidbody b = Ball(unread, 0.0f, 0.0f);
		a.velocity = .(1.0f, 2.0f);
		b.velocity = .(1.0f, 2.0f);

		FixedStepAccumulator clock = .();
		for (int tick < 30)
		{
			read.Step(Dt);
			unread.Step(Dt);
			clock.Advance(0.007f);
			uint64 hash = read.ComputeStateHash();
			BodyTransform pose;
			a.GetInterpolatedPose(clock.Alpha, out pose);
			Check(read.ComputeStateHash() == hash && unread.ComputeStateHash() == hash, "reading poses does not change the hash");
		}

		// The flag and render buffers differ, the hashed state does not.
		uint64 before = read.ComputeStateHash();
		read.[Friend]storage.teleported[0] = true;
		read.[Friend]storage.backBuffer[0] = .(.(99.0f, 99.0f), 9.0f);
		Check(read.ComputeStateHash() == before, "interpolation data is not hashed");
	}
}
