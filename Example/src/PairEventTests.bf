using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;

namespace Example;

// Headless checks for pair transition events. Run with `Example --test-pair-events`.
public static class PairEventTests
{
	private const float Dt = 1.0f / 60.0f;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestStartStop();
		TestSensorsAndSweep();
		TestRemovalAndTeleport();
		TestOrderingAndTruncation();
		TestSleepAndState();
		TestParity();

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

	private static PhysicsWorld NewWorld(int32 workers = 0)
	{
		PhysicsWorld world = new .(workers);
		world.useWorldBounds = false;
		world.gravity = .Zero;
		return world;
	}

	private static Rigidbody AddCircle(PhysicsWorld world, Vector2D position, bool isStatic = false, float radius = 0.5f)
	{
		Rigidbody body = world.AddBody(position, isStatic: isStatic);
		body.AddCircleShape(radius, restitution: 0.0f);
		if (!isStatic)
		{
			body.linearDamping = 0.0f;
			body.SetAllowSleep(false);
		}
		return body;
	}

	private static uint32 Token(PhysicsWorld world, Rigidbody body) => world.GetBodyToken(body.id);

	private static int Count(PhysicsWorld world) => world.PairEvents(default);

	private static PairEvent First(PhysicsWorld world)
	{
		PairEvent[1] events = default;
		world.PairEvents(events);
		return events[0];
	}

	private static void TestStartStop()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		Rigidbody wall = AddCircle(world, .Zero, true);
		Rigidbody ball = AddCircle(world, .(3.0f, 0.0f));
		world.Step(Dt);
		Check(Count(world) == 0 && !world.PairTouching(Token(world, wall), Token(world, ball), false), "apart: nothing");

		world.SetPose(ball.id, .(0.9f, 0.0f), 0.0f);
		world.Step(Dt);
		Check(Count(world) == 1, scope $"teleport in gives one start ({Count(world)})");
		PairEvent event = First(world);
		Check(event.started && !event.removed && !event.isSensor, "start flags");
		Check(event.bodyA == Token(world, wall) && event.bodyB == Token(world, ball), "tokens ascend");
		Check(event.colliderA == 0 && event.colliderB == 0, "collider indices");
		Check(Count(world) == 1, "reading does not consume");
		Check(world.PairTouching(Token(world, ball), Token(world, wall), false), "touching, either order");
		Check(!world.PairTouching(Token(world, ball), Token(world, wall), true), "not as a sensor");

		world.SetPose(ball.id, .(0.9f, 0.0f), 0.0f);
		world.Step(Dt);
		Check(Count(world) == 0, "no stay events, and the next step replaces the stream");

		world.SetPose(ball.id, .(3.0f, 0.0f), 0.0f);
		world.SetVelocity(ball.id, .Zero);
		world.Step(Dt);
		Check(Count(world) == 1 && !First(world).started && !First(world).removed, "teleport out gives a plain stop");
		Check(!world.PairTouching(Token(world, ball), Token(world, wall), false), "no longer touching");

		// RefreshContacts appends, once.
		world.SetPose(ball.id, .(0.9f, 0.0f), 0.0f);
		Check(world.RefreshContacts(), "refresh");
		PairEvent[4] events = default;
		Check(world.PairEvents(events) == 2 && !events[0].started && events[1].started, "refresh appends to the stream");
		world.RefreshContacts();
		Check(Count(world) == 2, "a second refresh adds nothing");
	}

	private static void TestSensorsAndSweep()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		Rigidbody zone = world.AddBody(.Zero, isStatic: true);
		ShapeId zoneShape = zone.AddBoxShape(0.1f, 4.0f);
		world.SetShapeSensor(zoneShape, true);
		Rigidbody slow = AddCircle(world, .(-1.0f, 1.0f), radius: 0.1f);
		world.SetVelocity(slow.id, .(3.0f, 0.0f));
		int starts = 0;
		int stops = 0;
		PairEvent[4] events = default;
		for (int i = 0; i < 60; i++)
		{
			world.Step(Dt);
			for (int j = 0; j < Math.Min(world.PairEvents(events), 4); j++)
			{
				Check(events[j].isSensor, "sensor flag");
				if (events[j].started)
					starts++;
				else
					stops++;
			}
		}
		Check(starts == 1 && stops == 1, scope $"a slow pass starts and stops once ({starts}, {stops})");

		// 2 m per tick through a 0.1 m sensor.
		Rigidbody bullet = AddCircle(world, .(-1.0f, -1.0f), radius: 0.1f);
		world.SetVelocity(bullet.id, .(120.0f, 0.0f));
		world.Step(Dt);
		int count = world.PairEvents(events);
		Check(count == 2 && events[0].started && !events[1].started && events[0].isSensor, scope $"swept start and stop in one tick ({count})");
		Check(world.Contacts(default, true) == 0, "no contact endpoint for the swept pair");
		Check(!world.PairTouching(Token(world, zone), Token(world, bullet), true), "swept pair is not carried");
		world.Step(Dt);
		Check(Count(world) == 0, "nothing follows");

		// A wall in front of the sensor stops the bullet first.
		Rigidbody shield = world.AddBody(.(-0.5f, -3.0f), isStatic: true);
		shield.AddBoxShape(0.2f, 1.0f);
		Rigidbody blocked = AddCircle(world, .(-1.5f, -3.0f), radius: 0.1f);
		world.SetVelocity(blocked.id, .(180.0f, 0.0f));
		bool sensed = false;
		for (int i = 0; i < 5; i++)
		{
			world.Step(Dt);
			for (int j = 0; j < Math.Min(world.PairEvents(events), 4); j++)
				sensed |= events[j].isSensor;
		}
		Check(!sensed, "a sensor behind a wall is not triggered");
	}

	private static void TestRemovalAndTeleport()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		Rigidbody wall = AddCircle(world, .Zero, true);
		Rigidbody ball = AddCircle(world, .(0.9f, 0.0f));
		uint32 wallToken = Token(world, wall);
		uint32 ballToken = Token(world, ball);
		world.Step(Dt);
		world.DestroyBody(ball.id);
		world.Step(Dt);
		Check(Count(world) == 1, scope $"destruction gives one event ({Count(world)})");
		PairEvent event = First(world);
		Check(!event.started && event.removed && event.bodyA == wallToken && event.bodyB == ballToken, "removed stop keeps both tokens");
		Check(!world.PairTouching(wallToken, ballToken, false), "removed pair is not touching");

		// A reused slot is a new pair.
		Rigidbody next = AddCircle(world, .(0.9f, 0.0f));
		world.Step(Dt);
		Check(Count(world) == 1 && First(world).started && First(world).bodyB == Token(world, next), "new body in the slot starts");

		// Removing one collider of two.
		ShapeId extra = next.AddCircleShape(0.5f, restitution: 0.0f, offset: .(0.0f, 0.2f));
		world.SetPose(next.id, .(0.9f, 0.0f), 0.0f);
		world.Step(Dt);
		Check(Count(world) == 1 && First(world).started && First(world).colliderB == 1, "second collider starts its own pair");
		world.RemoveShape(extra);
		world.SetPose(next.id, .(0.9f, 0.0f), 0.0f);
		world.Step(Dt);
		Check(Count(world) == 1 && First(world).removed && First(world).colliderB == 1, "removed collider stops");
	}

	private static void TestOrderingAndTruncation()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		// Created before the statics so token order differs from touch order.
		Rigidbody hub = AddCircle(world, .Zero, radius: 1.0f);
		hub.mass = 100.0f;
		AddCircle(world, .(1.4f, 0.0f), true);
		AddCircle(world, .(-1.4f, 0.0f), true);
		AddCircle(world, .(0.0f, 1.4f), true);
		world.Step(Dt);

		PairEvent[3] events = default;
		Check(world.PairEvents(events) == 3, "three pairs");
		Check(events[0].bodyA == Token(world, hub) && events[0].bodyB < events[1].bodyB && events[1].bodyB < events[2].bodyB, "events are in pair order");
		PairEvent[2] small = default;
		Check(world.PairEvents(Span<PairEvent>(&small[0], 1)) == 3 && small[0].bodyB != 0 && small[1].bodyB == 0, "truncation writes only the span");
		Check(Count(world) == 3, "an empty span counts");
	}

	private static void TestSleepAndState()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		world.gravity = .(0.0f, -9.81f);
		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), isStatic: true);
		floor.AddBoxShape(10.0f, 1.0f, restitution: 0.0f);
		Rigidbody crate = world.AddBody(.(0.0f, 0.5f));
		crate.AddBoxShape(1.0f, 1.0f, restitution: 0.0f);
		uint32 floorToken = Token(world, floor);
		uint32 crateToken = Token(world, crate);
		// It starts exactly touching; the contact appears on the second step.
		world.Step(Dt);
		world.Step(Dt);
		world.SaveSnapshot();
		uint64 hash = world.ComputeStateHash();

		bool stopped = false;
		for (int i = 0; i < 300; i++)
		{
			world.Step(Dt);
			stopped |= Count(world) != 0;
		}
		Check(world.BodySleepOperation(crate.id, 2), "crate sleeps");
		Check(!stopped && world.PairTouching(floorToken, crateToken, false), "falling asleep is not a stop");

		world.DestroyBody(floor.id);
		world.Step(Dt);
		Check(Count(world) == 1 && First(world).removed, "destroying under a sleeper stops the pair");

		Check(world.RestoreSnapshot() && world.ComputeStateHash() == hash, "pair state survives a snapshot");
		Check(Count(world) == 0 && world.PairTouching(floorToken, crateToken, false), "restore keeps pairs, drops events");
		world.Step(Dt);
		Check(Count(world) == 0, "no repeated start after restore");
	}

	private static void TestParity()
	{
		PhysicsWorld single = NewWorld(0);
		defer delete single;
		PhysicsWorld multi = NewWorld(4);
		defer delete multi;
		for (PhysicsWorld world in PhysicsWorld[2](single, multi))
		{
			world.gravity = .(0.0f, -9.81f);
			Rigidbody floor = world.AddBody(.(0.0f, -0.5f), isStatic: true);
			floor.AddBoxShape(40.0f, 1.0f);
			for (int i = 0; i < 80; i++)
				world.AddBody(.((i % 10) * 0.9f - 4.0f, 0.6f + (i / 10) * 1.1f)).AddCircleShape(0.5f, restitution: 0.6f);
		}

		PairEvent[512] a = default;
		PairEvent[512] b = default;
		int total = 0;
		bool same = true;
		for (int tick = 0; tick < 240; tick++)
		{
			single.Step(Dt);
			multi.Step(Dt);
			int count = single.PairEvents(a);
			same &= count == multi.PairEvents(b) && single.ComputeStateHash() == multi.ComputeStateHash();
			total += count;
			// Tokens differ between worlds; compare everything else.
			for (int i = 0; same && i < Math.Min(count, 512); i++)
				same &= a[i].colliderA == b[i].colliderA && a[i].started == b[i].started && a[i].removed == b[i].removed;
		}
		Check(same && total > 80, scope $"ST and MT agree ({total} events)");

		int capacity = single.GetReusableBufferCapacity();
		for (int i = 0; i < 600; i++)
			single.Step(Dt);
		int settled = single.GetReusableBufferCapacity();
		for (int i = 0; i < 60; i++)
			single.Step(Dt);
		Check(settled >= capacity && single.GetReusableBufferCapacity() == settled, "steady-state steps do not grow buffers");
	}
}
