using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Joints;

namespace Example;

// Headless checks for identity tokens, body status bits and boolean destroy.
// Run with `Example --test-body-status`.
public static class BodyStatusTests
{
	private const float Dt = 1.0f / 60.0f;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestStatusBits();
		TestTokensAndDestroy();
		TestForeignTokens();
		TestRestore();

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

	private static PhysicsWorld NewWorld(bool gravity)
	{
		PhysicsWorld world = new .();
		world.useWorldBounds = false;
		world.gravity = gravity ? .(0.0f, -10.0f) : .Zero;
		return world;
	}

	private static void Steps(PhysicsWorld world, int count)
	{
		for (int i = 0; i < count; i++)
			world.Step(Dt);
	}

	private static BodyStatus2D Status(PhysicsWorld world, BodyId id)
	{
		BodyStatus2D status = 0;
		world.TryGetBodyStatus(id, out status);
		return status;
	}

	private static void TestStatusBits()
	{
		PhysicsWorld world = NewWorld(false);
		defer delete world;

		Rigidbody body = world.AddBody(.(0.0f, 0.0f), mass: 1.0f);
		body.AddBoxShape(1.0f, 1.0f);
		Rigidbody floor = world.AddBody(.(10.0f, 0.0f), isStatic: true);
		floor.AddBoxShape(1.0f, 1.0f);

		Check(Status(world, body.id) == .Dynamic, "fresh body is exactly Dynamic");
		Check(Status(world, floor.id) == .Static, "static body is exactly Static");

		world.SetMotion(body.id, .Kinematic);
		Steps(world, 1);
		Check(Status(world, body.id) == .Kinematic, "Kinematic bit after SetMotion");
		world.SetMotion(body.id, .Dynamic);
		Steps(world, 1);
		Check(Status(world, body.id) == .Dynamic, "back to Dynamic");

		Check(world.SetBodyContinuous(body.id, true), "SetBodyContinuous on live body");
		Check(Status(world, body.id) == (.Dynamic | .Continuous), "Continuous bit set");
		world.SetBodyContinuous(body.id, false);
		Check(Status(world, body.id) == .Dynamic, "Continuous bit cleared");

		Steps(world, 200);
		Check(Status(world, body.id) == (.Dynamic | .Sleeping), "Sleeping bit after settling");
		world.WakeBody(body.id);
		Steps(world, 1);
		Check(!Status(world, body.id).HasFlag(.Sleeping), "Sleeping bit cleared on wake");

		world.SleepBody(body.id);
		Steps(world, 1);
		Check(Status(world, body.id).HasFlag(.Sleeping), "Sleeping bit after SleepBody");

		world.WakeBody(body.id);
		body.velocity = .(1.0e6f, 0.0f);
		Steps(world, 2000);
		Check(Status(world, body.id).HasFlag(.OutOfWorld), "OutOfWorld bit past maxCoordinate");
		Check(Status(world, floor.id) == .Static, "static status unchanged");
	}

	private static void TestTokensAndDestroy()
	{
		PhysicsWorld world = NewWorld(false);
		defer delete world;

		Rigidbody a = world.AddBody(.(0.0f, 0.0f));
		ShapeId shapeA = a.AddBoxShape(1.0f, 1.0f);
		Rigidbody b = world.AddBody(.(3.0f, 0.0f));
		b.AddBoxShape(1.0f, 1.0f);
		JointId joint = world.AddDistanceJoint(a.id, b.id, .(0.0f, 0.0f), .(3.0f, 0.0f));
		Steps(world, 1);

		uint32 tokenA = world.GetBodyToken(a.id);
		uint32 jointToken = world.GetJointToken(joint);
		uint32 colliderToken = world.GetColliderToken(shapeA);
		Check(tokenA != 0 && tokenA != world.GetBodyToken(b.id), "body tokens nonzero and distinct");
		Check(jointToken != 0 && colliderToken != 0, "joint and collider tokens nonzero");

		BodyId found;
		Check(world.TryGetBodyId(tokenA, out found) && found == a.id, "token resolves to body id");
		JointId foundJoint;
		Check(world.TryGetJointId(jointToken, out foundJoint) && foundJoint == joint, "token resolves to joint id");
		ShapeId foundShape;
		Check(world.TryGetColliderId(colliderToken, out foundShape) && foundShape == shapeA, "token resolves to collider id");

		Check(world.TryDestroyJoint(joint), "TryDestroyJoint true for live joint");
		Check(world.TryDestroyBody(a.id), "TryDestroyBody true for live body");
		Steps(world, 1);
		Check(!world.TryDestroyJoint(joint), "TryDestroyJoint false for stale joint");
		Check(!world.TryDestroyBody(a.id), "TryDestroyBody false for stale body");
		Check(!world.TryGetBodyId(tokenA, out found), "destroyed body token rejected");
		Check(!world.TryGetJointId(jointToken, out foundJoint), "destroyed joint token rejected");
		Check(!world.TryGetColliderId(colliderToken, out foundShape), "destroyed collider token rejected");
		Check(world.GetBodyToken(a.id) == 0, "stale handle has token 0");

		// Slot reuse must hand out fresh tokens, never an old one.
		uint32[] seen = scope .[64];
		seen[0] = tokenA;
		bool unique = true;
		for (int i = 1; i < 64; i++)
		{
			Rigidbody r = world.AddBody(.(10.0f, 0.0f));
			seen[i] = world.GetBodyToken(r.id);
			for (int j = 0; j < i; j++)
				if (seen[j] == seen[i])
					unique = false;
			if (i % 2 == 0)
			{
				world.TryDestroyBody(r.id);
				Steps(world, 1);
			}
		}
		Check(unique, "tokens unique across destroy/create cycles");
		Check(!world.TryGetBodyId(tokenA, out found), "old token still rejected after slot reuse");
	}

	private static void TestForeignTokens()
	{
		PhysicsWorld one = NewWorld(false);
		defer delete one;
		PhysicsWorld two = NewWorld(false);
		defer delete two;

		Rigidbody a = one.AddBody(.Zero);
		Rigidbody b = two.AddBody(.Zero);
		BodyId found;
		Check(!two.TryGetBodyId(one.GetBodyToken(a.id), out found), "foreign body token rejected");
		Check(!one.TryGetBodyId(0, out found), "token 0 rejected");
		Check(!one.TryGetBodyId(0xDEADBEEF, out found), "garbage token rejected");
		Check(two.GetBodyToken(a.id) == 0 || !two.IsBodyValid(a.id) || a.id.index == b.id.index, "sanity");
		Check(!two.TryDestroyBody(BodyId.Invalid), "invalid handle destroy is false");
		Check(!two.TryDestroyJoint(JointId.Invalid), "invalid joint destroy is false");
		BodyStatus2D status;
		Check(!two.TryGetBodyStatus(BodyId.Invalid, out status), "status of invalid handle fails");
	}

	private static void TestRestore()
	{
		PhysicsWorld world = NewWorld(false);
		defer delete world;

		Rigidbody a = world.AddBody(.Zero);
		a.AddBoxShape(1.0f, 1.0f);
		uint32 tokenA = world.GetBodyToken(a.id);
		world.SaveSnapshot();

		Rigidbody late = world.AddBody(.(5.0f, 0.0f));
		uint32 lateToken = world.GetBodyToken(late.id);
		world.TryDestroyBody(a.id);
		Steps(world, 1);
		Check(world.RestoreSnapshot(), "restore succeeds");

		BodyId found;
		Check(world.TryGetBodyId(tokenA, out found) && found == a.id, "token survives restore");
		Check(!world.TryGetBodyId(lateToken, out found), "post-snapshot token rejected after restore");
		Rigidbody fresh = world.AddBody(.(7.0f, 0.0f));
		uint32 freshToken = world.GetBodyToken(fresh.id);
		Check(freshToken != tokenA && freshToken != lateToken, "post-restore token never reuses an old one");
	}
}
