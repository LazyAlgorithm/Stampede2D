using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;

namespace Example;

// Headless checks for one-way colliders, conveyors and the contact filter. Run
// with `Example --test-contact-modification`.
public static class ContactModificationTests
{
	private const float Dt = 1.0f / 60.0f;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestJumpThrough();
		TestMovingPlatform();
		TestDropThrough();
		TestConveyor();
		TestOverride();
		TestStateAndParity();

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

	private static PhysicsWorld NewWorld(int32 workers = 0, float gravity = -9.81f)
	{
		PhysicsWorld world = new .(workers);
		world.useWorldBounds = false;
		world.gravity = .(0.0f, gravity);
		return world;
	}

	private static Rigidbody AddCrate(PhysicsWorld world, Vector2D position, float friction = 0.5f)
	{
		Rigidbody crate = world.AddBody(position);
		crate.AddBoxShape(1.0f, 1.0f, restitution: 0.0f, friction: friction);
		crate.linearDamping = 0.0f;
		crate.angularDamping = 0.0f;
		crate.SetAllowSleep(false);
		return crate;
	}

	// 6 x 0.2, top face at y = 0.1.
	private static Rigidbody AddPlatform(PhysicsWorld world, out ShapeId shape, bool oneWay = true)
	{
		Rigidbody platform = world.AddBody(.Zero, isStatic: true);
		shape = platform.AddBoxShape(6.0f, 0.2f, restitution: 0.0f, friction: 0.5f);
		if (oneWay)
			world.SetShapeOneWay(shape, .(0.0f, 1.0f));
		return platform;
	}

	private static void Run(PhysicsWorld world, int ticks)
	{
		for (int i = 0; i < ticks; i++)
			world.Step(Dt);
	}

	private static void TestJumpThrough()
	{
		// Control, jump over, apex inside the platform, and a fast (swept) pass.
		float[4] speeds = .(7.0f, 7.0f, 5.1f, 60.0f);
		for (int variant = 0; variant < 4; variant++)
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			ShapeId shape;
			AddPlatform(world, out shape, variant != 0);
			Rigidbody crate = AddCrate(world, .(0.0f, -1.5f));
			world.SetVelocity(crate.id, .(0.0f, speeds[variant]));
			float highest = -10.0f;
			for (int i = 0; i < ((variant == 3) ? 900 : 180); i++)
			{
				world.Step(Dt);
				highest = Math.Max(highest, crate.position.y);
			}

			if (variant == 0)
				Check(highest < -0.5f, scope $"control: a solid platform blocks ({highest})");
			else if (variant == 2)
				Check(highest > -0.4f && highest < 0.4f && crate.position.y < -3.0f, scope $"apex inside falls back out ({highest}, {crate.position.y})");
			else
				Check(highest > 0.8f && Math.Abs(crate.position.y - 0.6f) < 0.03f && Math.Abs(crate.velocity.y) < 0.05f,
					scope $"passes up, then lands on top (speed {speeds[variant]}: {highest}, {crate.position.y})");
		}

		// Fast from above: the sweep still stops it.
		PhysicsWorld world = NewWorld();
		defer delete world;
		ShapeId shape;
		AddPlatform(world, out shape);
		Rigidbody crate = AddCrate(world, .(0.0f, 3.0f));
		world.SetVelocity(crate.id, .(0.0f, -80.0f));
		Run(world, 60);
		Check(Math.Abs(crate.position.y - 0.6f) < 0.03f, scope $"fast landing is stopped ({crate.position.y})");
		Check(!world.SetShapeOneWay(shape, .(0.0f, 1.0f), -1.0f), "negative arc rejected");
	}

	private static void TestMovingPlatform()
	{
		for (int upward = 0; upward < 2; upward++)
		{
			PhysicsWorld world = NewWorld(gravity: 0.0f);
			defer delete world;
			ShapeId shape;
			Rigidbody platform = AddPlatform(world, out shape);
			world.SetMotion(platform.id, .Kinematic);
			world.SetVelocity(platform.id, .(0.0f, upward != 0 ? 2.0f : -2.0f));
			Rigidbody crate = AddCrate(world, .(0.0f, upward != 0 ? 1.5f : -1.5f));
			Run(world, 120);
			if (upward != 0)
				Check(crate.position.y - platform.position.y < 0.65f && crate.position.y - platform.position.y > 0.55f && crate.position.y > 3.0f,
					scope $"rising platform carries ({crate.position.y})");
			else
				Check(Math.Abs(crate.position.y + 1.5f) < 0.001f && platform.position.y < -3.0f,
					scope $"descending platform passes through from the open side ({crate.position.y})");
		}

		// A descending lift keeps the body it is already carrying.
		PhysicsWorld world = NewWorld();
		defer delete world;
		ShapeId shape;
		Rigidbody platform = AddPlatform(world, out shape);
		world.SetMotion(platform.id, .Kinematic);
		Rigidbody crate = AddCrate(world, .(0.0f, 0.6f));
		Run(world, 10);
		world.SetVelocity(platform.id, .(0.0f, -1.0f));
		Run(world, 120);
		Check(Math.Abs(crate.position.y - platform.position.y - 0.6f) < 0.05f, scope $"descending lift ({crate.position.y - platform.position.y})");
	}

	private static void TestDropThrough()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		ShapeId shape;
		Rigidbody platform = AddPlatform(world, out shape);
		Rigidbody crate = AddCrate(world, .(0.0f, 0.6f));
		uint32 platformToken = world.GetBodyToken(platform.id);
		bool dropping = false;
		ContactFilterFunc filter = scope [&] (modification) =>
			{
				if (dropping && (modification.bodyA == platformToken || modification.bodyB == platformToken))
					modification.enabled = false;
			};
		world.SetContactFilter(filter);
		Run(world, 30);
		Check(Math.Abs(crate.position.y - 0.6f) < 0.03f, "rests before dropping");

		dropping = true;
		Run(world, 5);
		Check(crate.position.y < 0.6f && crate.position.y > 0.4f, scope $"starts to drop ({crate.position.y})");
		// Released while still overlapping: one-way keeps letting it through.
		dropping = false;
		Run(world, 90);
		Check(crate.position.y < -3.0f, scope $"drops through ({crate.position.y})");
		world.SetContactFilter(null);
	}

	private static void TestConveyor()
	{
		for (float speed in float[2](2.0f, -2.0f))
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			Rigidbody belt = world.AddBody(.Zero, isStatic: true);
			ShapeId shape = belt.AddBoxShape(40.0f, 0.2f, restitution: 0.0f, friction: 0.5f);
			Check(world.SetShapeSurfaceVelocity(shape, speed), "set surface speed");
			Rigidbody crate = AddCrate(world, .(0.0f, 0.6f));

			// v = mu g t until it matches the belt.
			Run(world, 12);
			float expected = Math.Sign(speed) * 0.5f * 9.81f * 12 * Dt;
			Check(Math.Abs(crate.velocity.x - expected) < 0.1f, scope $"accelerates at mu g ({crate.velocity.x} vs {expected})");
			Run(world, 108);
			Check(Math.Abs(crate.velocity.x - speed) < 0.01f, scope $"reaches belt speed ({crate.velocity.x})");
			// x = v t - v^2 / (2 mu g)
			float distance = Math.Sign(speed) * (2.0f * 120 * Dt - 4.0f / 9.81f);
			Check(Math.Abs(crate.position.x - distance) < 0.08f, scope $"travels the analytic distance ({crate.position.x} vs {distance})");
		}
	}

	private static void TestOverride()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		ShapeId shape;
		Rigidbody floor = AddPlatform(world, out shape, false);
		Rigidbody crate = AddCrate(world, .(-1.5f, 0.6f));
		Rigidbody other = AddCrate(world, .(1.5f, 0.6f));
		uint32 crateToken = world.GetBodyToken(crate.id);
		uint32 floorToken = world.GetBodyToken(floor.id);
		int mode = 0;
		bool ordered = true;
		ContactFilterFunc filter = scope [&] (modification) =>
			{
				ordered &= modification.bodyA < modification.bodyB && modification.normal.y < -0.9f;
				if (modification.bodyB != crateToken)
					return;
				if (mode == 0)
					modification.tangentSpeed = 1.0f;
				else if (mode == 1)
					modification.friction = 0.0f;
				else if (mode == 2)
					modification.restitution = 1.0f;
				else
					modification.enabled = false;
			};
		world.SetContactFilter(filter);

		Run(world, 60);
		Check(ordered, "canonical order and normal");
		// The floor has the lower token, so the normal points from the crate down to it.
		Check(Math.Abs(Math.Abs(crate.velocity.x) - 1.0f) < 0.01f && Math.Abs(other.velocity.x) < 0.001f,
			scope $"tangent speed on one pair only ({crate.velocity.x}, {other.velocity.x})");

		mode = 1;
		float coasting = crate.velocity.x;
		world.SetVelocity(other.id, .(1.0f, 0.0f));
		Run(world, 20);
		Check(Math.Abs(crate.velocity.x - coasting) < 0.001f && other.velocity.x < 0.2f, "friction override on one pair only");

		mode = 2;
		world.SetPose(crate.id, .(-1.5f, 2.0f), 0.0f);
		world.SetVelocity(crate.id, .Zero);
		float rebound = 0.0f;
		for (int i = 0; i < 90; i++)
		{
			world.Step(Dt);
			rebound = Math.Max(rebound, crate.velocity.y);
		}
		Check(rebound > 4.0f, scope $"restitution override bounces ({rebound})");

		mode = 3;
		world.SetPose(crate.id, .(-1.5f, 0.59f), 0.0f);
		world.SetVelocity(crate.id, .Zero);
		world.Step(Dt);
		Contact2D[8] contacts = default;
		int count = Math.Min(world.Contacts(contacts), 8);
		bool listed = false;
		for (int i = 0; i < count; i++)
			listed |= contacts[i].bodyB == crateToken;
		Check(count > 0 && !listed && world.PairTouching(floorToken, crateToken, false), "disabled: no contact data, pair still touching");
		Check(world.RefreshContacts() && world.Contacts(contacts) == count, "refresh does not add disabled contacts");
		world.SetContactFilter(null);
	}

	// A one-way platform and a belt with crates falling and jumping on them.
	private static void BuildScene(PhysicsWorld world, out Rigidbody jumper, out ShapeId platformShape)
	{
		AddPlatform(world, out platformShape);
		Rigidbody belt = world.AddBody(.(0.0f, -3.0f), isStatic: true);
		world.SetShapeSurfaceVelocity(belt.AddBoxShape(60.0f, 0.2f), 1.5f);
		jumper = AddCrate(world, .(0.0f, -2.0f));
		world.SetVelocity(jumper.id, .(0.0f, 8.0f));
		for (int i = 0; i < 20; i++)
			AddCrate(world, .((i % 5) * 1.1f - 2.2f, 1.0f + (i / 5) * 1.2f));
	}

	private static void TestStateAndParity()
	{
		PhysicsWorld plain = NewWorld();
		defer delete plain;
		ShapeId shape;
		AddPlatform(plain, out shape, false);
		uint64 hash = plain.ComputeStateHash();
		plain.SetShapeOneWay(shape, .(0.0f, 1.0f));
		uint64 oneWayHash = plain.ComputeStateHash();
		plain.SetShapeSurfaceVelocity(shape, 1.0f);
		Check(oneWayHash != hash && plain.ComputeStateHash() != oneWayHash, "settings are hashed");
		plain.SetShapeOneWay(shape, .Zero);
		plain.SetShapeSurfaceVelocity(shape, 0.0f);
		Check(plain.ComputeStateHash() == hash, "defaults leave the hash unchanged");

		PhysicsWorld single = NewWorld(0);
		defer delete single;
		PhysicsWorld multi = NewWorld(4);
		defer delete multi;
		Rigidbody jumperA, jumperB;
		ShapeId shapeA, shapeB;
		BuildScene(single, out jumperA, out shapeA);
		BuildScene(multi, out jumperB, out shapeB);
		bool same = true;
		// Snapshot while the jumper is inside the platform.
		for (int i = 0; i < 600 && jumperA.position.y < -0.2f; i++)
		{
			single.Step(Dt);
			multi.Step(Dt);
		}
		single.SaveSnapshot();
		for (int i = 0; i < 180; i++)
		{
			single.Step(Dt);
			multi.Step(Dt);
			same &= single.ComputeStateHash() == multi.ComputeStateHash();
		}
		Check(same, "ST/MT parity");

		uint64 end = single.ComputeStateHash();
		single.SetShapeOneWay(shapeA, .Zero);
		Check(single.RestoreSnapshot(), "restore");
		Run(single, 180);
		Check(single.ComputeStateHash() == end, "restore brings the settings back and replays");
	}
}
