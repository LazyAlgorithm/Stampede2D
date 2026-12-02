using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;

namespace Example;

// Headless checks for contact data and force events. Run with `Example --test-contact-data`.
public static class ContactDataTests
{
	private const float Dt = 1.0f / 60.0f;
	private const float Mass = 2.0f;
	private const float Weight = Mass * 9.81f;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestRestingImpulse();
		TestCompoundColliders();
		TestForceEvents();
		TestSensorsAndTruncation();
		TestState();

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

	private static PhysicsWorld NewWorld()
	{
		PhysicsWorld world = new .(0);
		world.useWorldBounds = false;
		world.gravity = .(0.0f, -9.81f);
		return world;
	}

	// Floor top at y = 0. Restitution is 0 throughout: a bouncing body leaves contact.
	private static Rigidbody AddFloor(PhysicsWorld world)
	{
		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), isStatic: true);
		floor.AddBoxShape(20.0f, 1.0f, restitution: 0.0f);
		return floor;
	}

	private static Rigidbody AddResting(PhysicsWorld world, Vector2D position)
	{
		Rigidbody body = world.AddBody(position, mass: Mass);
		body.linearDamping = 0.0f;
		body.SetAllowSleep(false);
		return body;
	}

	private static void Run(PhysicsWorld world, int ticks)
	{
		for (int i = 0; i < ticks; i++)
			world.Step(Dt);
	}

	private static void TestRestingImpulse()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		Rigidbody floor = AddFloor(world);
		Rigidbody crate = AddResting(world, .(0.0f, 0.5f));
		crate.AddBoxShape(1.0f, 1.0f, restitution: 0.0f);
		Run(world, 120);

		Contact2D[8] contacts = default;
		int count = world.Contacts(contacts);
		Check(count == 2, scope $"a resting box has two contact points ({count})");

		uint32 floorToken = world.GetBodyToken(floor.id);
		uint32 crateToken = world.GetBodyToken(crate.id);
		float impulse = 0.0f;
		float tangent = 0.0f;
		for (int i = 0; i < Math.Min(count, 8); i++)
		{
			Contact2D contact = contacts[i];
			impulse += contact.normalImpulse;
			Check(contact.bodyA == floorToken && contact.bodyB == crateToken, "tokens are in ascending order");
			Check(contact.normal.y < -0.99f, "normal points from bodyB to bodyA");
			tangent += contact.tangentImpulse;
			Check(contact.relativeVelocity.Length < 0.01f, "no relative velocity at rest");
			Check(contact.colliderA == 0 && contact.colliderB == 0 && !contact.isSensor, "single colliders are index 0");
		}
		// Per point, friction may push in opposite directions; only the sum is zero.
		Check(Math.Abs(tangent) < 0.001f, scope $"no net tangent impulse at rest ({tangent})");
		Check(Math.Abs(impulse - Weight * Dt) < Weight * Dt * 0.01f, scope $"resting impulse is m*g*dt ({impulse} vs {Weight * Dt})");
	}

	private static void TestCompoundColliders()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		AddFloor(world);

		// Collider 0 hangs in the air; only 1 and 2 (the feet) touch.
		Rigidbody table = AddResting(world, .(0.0f, 0.5f));
		table.AddBoxShape(3.0f, 0.2f, restitution: 0.0f, offset: .(0.0f, 0.5f));
		table.AddBoxShape(0.4f, 1.0f, restitution: 0.0f, offset: .(-1.0f, 0.0f));
		table.AddBoxShape(0.4f, 1.0f, restitution: 0.0f, offset: .(1.0f, 0.0f));
		Run(world, 180);

		Contact2D[16] contacts = default;
		int count = world.Contacts(contacts);
		Check(count == 4, scope $"two feet give four points ({count})");
		int[3] seen = default;
		float impulse = 0.0f;
		for (int i = 0; i < Math.Min(count, 16); i++)
		{
			if (contacts[i].colliderB >= 0 && contacts[i].colliderB < 3)
				seen[contacts[i].colliderB]++;
			impulse += contacts[i].normalImpulse;
		}
		Check(seen[0] == 0 && seen[1] == 2 && seen[2] == 2, scope $"collider indices name the feet ({seen[0]}, {seen[1]}, {seen[2]})");
		Check(Math.Abs(impulse - Weight * Dt) < Weight * Dt * 0.02f, scope $"feet carry the weight ({impulse})");
		Check(table.position.y > 0.45f && table.position.y < 0.55f, scope $"secondary colliders support the body ({table.position.y})");

		// Compound on a chain floor: secondary collider against chain segments.
		PhysicsWorld chainWorld = NewWorld();
		defer delete chainWorld;
		Rigidbody ground = chainWorld.AddBody(.Zero, isStatic: true);
		Vector2D[3] vertices = .(.(-5.0f, 0.0f), .(0.0f, 0.0f), .(5.0f, 0.0f));
		ground.AddChainShape(Span<Vector2D>(&vertices[0], 3), restitution: 0.0f);
		Rigidbody pair = AddResting(chainWorld, .(0.0f, 0.5f));
		pair.AddCircleShape(0.5f, restitution: 0.0f, offset: .(-1.0f, 0.0f));
		pair.AddCircleShape(0.5f, restitution: 0.0f, offset: .(1.0f, 0.0f));
		Run(chainWorld, 180);

		count = chainWorld.Contacts(contacts);
		bool first = false;
		bool second = false;
		for (int i = 0; i < Math.Min(count, 16); i++)
		{
			first |= contacts[i].colliderB == 0;
			second |= contacts[i].colliderB == 1;
		}
		Check(first && second, scope $"both circles touch the chain ({count} points)");
		Check(pair.position.y > 0.45f && Math.Abs(pair.rotation) < 0.05f, "both circles are supported");
	}

	private static void TestForceEvents()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		Rigidbody floor = AddFloor(world);
		Rigidbody crate = AddResting(world, .(0.0f, 0.5f));
		ShapeId shape = crate.AddBoxShape(1.0f, 1.0f, restitution: 0.0f);
		Run(world, 120);

		ContactForceEvent[4] events = default;
		Check(world.ContactForceEvents(events) == 0, "events are off by default");
		Check(!world.SetShapeContactEvents(shape, true, -1.0f), "negative threshold is rejected");
		Check(!world.SetShapeContactEvents(shape, true, float.NaN), "NaN threshold is rejected");
		Check(!world.SetShapeContactEvents(.Invalid, true), "stale shape is rejected");

		Check(world.SetShapeContactEvents(shape, true, Weight * 0.5f), "flags are set");
		world.Step(Dt);
		int count = world.ContactForceEvents(events);
		Check(count == 1, scope $"one event per collider pair ({count})");
		ContactForceEvent event = events[0];
		Check(event.bodyA == world.GetBodyToken(floor.id) && event.bodyB == world.GetBodyToken(crate.id), "event tokens are ordered");
		Check(Math.Abs(event.totalForceMagnitude - Weight) < Weight * 0.02f, scope $"total force is the weight ({event.totalForceMagnitude})");
		Check(Math.Abs(event.totalForce.y + Weight) < Weight * 0.02f, "force on the floor points down");
		Check(event.maxForceDirection.y < -0.99f, "max force direction points down");
		Check(event.maxForceMagnitude > 0.0f && event.maxForceMagnitude < event.totalForceMagnitude, "max is one point's share");
		Check(world.ContactForceEvents(default) == 1, "an empty span still returns the total");

		world.SetShapeContactEvents(shape, true, Weight * 1.5f);
		world.Step(Dt);
		Check(world.ContactForceEvents(events) == 0, "below threshold reports nothing");

		// The lowest threshold among opted-in colliders wins.
		world.SetShapeContactEvents(world.GetColliderShape(floor.id, 0), true, 0.0f);
		world.Step(Dt);
		Check(world.ContactForceEvents(events) == 1, "the other collider can opt in");
	}

	private static void TestSensorsAndTruncation()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		AddFloor(world);
		Rigidbody crate = AddResting(world, .(0.0f, 0.5f));
		crate.AddBoxShape(1.0f, 1.0f, restitution: 0.0f);
		Rigidbody zone = world.AddBody(.(0.0f, 1.0f), isStatic: true);
		ShapeId zoneShape = zone.AddBoxShape(0.5f, 0.5f, restitution: 0.0f);
		world.SetShapeSensor(zoneShape, true);
		world.SetShapeContactEvents(zoneShape, true);
		Run(world, 60);

		Contact2D[8] contacts = default;
		int solid = world.Contacts(contacts);
		Check(solid == 2, scope $"sensors are excluded by default ({solid})");
		int all = world.Contacts(contacts, true);
		Check(all > solid, scope $"sensors are included on request ({all})");
		int sensors = 0;
		for (int i = 0; i < Math.Min(all, 8); i++)
		{
			if (contacts[i].isSensor)
			{
				sensors++;
				Check(contacts[i].normalImpulse == 0.0f, "sensor contacts carry no impulse");
			}
		}
		Check(sensors == all - solid, "sensor flag is set");
		Check(world.ContactForceEvents(default) == 0, "sensors raise no force events");

		Contact2D[2] small = default;
		Check(world.Contacts(Span<Contact2D>(&small[0], 1)) == 2, "truncated call returns the total");
		Check(small[0].bodyA != 0 && small[1].bodyA == 0, "only the span is written");
		Check(world.Contacts(default) == 2, "an empty span counts");

		int capacity = world.GetReusableBufferCapacity();
		Run(world, 60);
		Check(world.GetReusableBufferCapacity() == capacity, "steady-state steps do not grow buffers");
	}

	private static void TestState()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		AddFloor(world);
		Rigidbody crate = AddResting(world, .(0.0f, 0.5f));
		ShapeId shape = crate.AddBoxShape(1.0f, 1.0f, restitution: 0.0f);
		Run(world, 60);

		uint64 plain = world.ComputeStateHash();
		world.SetShapeContactEvents(shape, true, 5.0f);
		uint64 flagged = world.ComputeStateHash();
		Check(flagged != plain, "event flags are hashed");
		world.SaveSnapshot();
		world.SetShapeContactEvents(shape, false);
		Check(world.ComputeStateHash() == plain, "default flags leave the hash unchanged");
		Check(world.RestoreSnapshot() && world.ComputeStateHash() == flagged, "flags survive a snapshot");
		Check(world.Contacts(default) == 0, "restore clears contacts");
		world.Step(Dt);
		Check(world.ContactForceEvents(default) == 1, "restored flags still report");
	}
}
