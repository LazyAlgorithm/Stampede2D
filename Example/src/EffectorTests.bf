using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;

namespace Example;

// Headless checks for Effector2D regions. Run with `Example --test-effectors`.
public static class EffectorTests
{
	private const float Dt = 1.0f / 60.0f;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		Floating();
		Drag();
		WindAndMasks();
		Radial();
		ZoneGravity();
		SleepingPool();
		Parity();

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

	private static PhysicsWorld NewWorld(int32 workers = 0)
	{
		PhysicsWorld world = new .(workers);
		world.useWorldBounds = false;
		world.gravity = .(0.0f, -9.81f);
		return world;
	}

	// Static square sensor of the given size centred at (x, y).
	private static ShapeId Region(PhysicsWorld world, float x, float y, float width, float height, Effector2D effector)
	{
		Rigidbody body = world.AddBody(.(x, y), 1.0f, true);
		ShapeId shape = body.AddBoxShape(width, height);
		world.SetShapeSensor(shape, true);
		Check(world.SetShapeEffector(shape, effector), "region: attaches");
		return shape;
	}

	private static Rigidbody Crate(PhysicsWorld world, float x, float y, float mass = 1.0f)
	{
		Rigidbody body = world.AddBody(.(x, y), mass);
		body.AddBoxShape(1.0f, 1.0f);
		body.angularDamping = 0.0f;
		// Settling must not be cut short by sleep when reading equilibria.
		world.SetAllowSleep(body.id, false);
		return body;
	}

	private static void Run(PhysicsWorld world, int ticks)
	{
		for (int i < ticks)
			world.Step(Dt);
	}

	private static void Floating()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		// Surface at y = 0; density 2 kg/m^2.
		Region(world, 0.0f, -5.0f, 20.0f, 10.0f, .Fluid(2.0f, 4.0f, 1.0f));
		Rigidbody light = Crate(world, -4.0f, 0.2f, 0.5f);
		Rigidbody heavy = Crate(world, 4.0f, 0.2f, 1.5f);
		Run(world, 900);
		// Unit area: submerged fraction = mass / density, bottom = centre - 0.5.
		Near(0.5f - light.position.y, 0.25f, 0.01f, "float: quarter submerged");
		Near(0.5f - heavy.position.y, 0.75f, 0.01f, "float: three quarters submerged");

		// The same level set by surfaceLevel inside a taller region.
		PhysicsWorld level = NewWorld();
		defer delete level;
		Region(level, 0.0f, 0.0f, 20.0f, 20.0f, .Fluid(2.0f, 4.0f, 1.0f, .Zero, 1.0f));
		Rigidbody body = Crate(level, 0.0f, 1.2f);
		Run(level, 900);
		Near(body.position.y, 1.0f, 0.01f, "float: surface level");

		// A tilted crate is righted by the buoyant torque.
		PhysicsWorld tilt = NewWorld();
		defer delete tilt;
		Region(tilt, 0.0f, -5.0f, 40.0f, 10.0f, .Fluid(2.0f, 4.0f, 1.0f));
		Rigidbody plank = tilt.AddBody(.(0.0f, 0.0f), 1.0f);
		tilt.SetAllowSleep(plank.id, false);
		plank.AddBoxShape(2.0f, 0.5f);
		tilt.SetRotation(plank.id, 0.4f);
		Run(tilt, 1200);
		Near(plank.rotation, 0.0f, 0.02f, "float: plank rights itself");

		// A circle: half the density floats at its centre.
		PhysicsWorld round = NewWorld();
		defer delete round;
		Region(round, 0.0f, -5.0f, 20.0f, 10.0f, .Fluid(2.0f, 4.0f));
		Rigidbody ball = round.AddBody(.(0.0f, 0.3f), 3.14159265f * 0.25f);
		ball.AddCircleShape(0.5f);
		round.SetAllowSleep(ball.id, false);
		Run(round, 900);
		Near(ball.position.y, 0.0f, 0.01f, "float: circle half submerged");
	}

	private static void Drag()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		// Fully submerged: v = (m g - density A g) / (drag A) = (2 - 1) * 9.81 / 4.
		Region(world, 0.0f, 0.0f, 100.0f, 200.0f, .Fluid(1.0f, 4.0f, 2.0f, .(1.5f, 0.0f)));
		Rigidbody body = Crate(world, 0.0f, 80.0f, 2.0f);
		body.angularVelocity = 3.0f;
		Run(world, 600);
		Near(body.velocity.y, -9.81f / 4.0f, 0.02f, "drag: terminal velocity");
		Near(body.velocity.x, 1.5f, 0.02f, "drag: carried at the flow velocity");
		Near(body.angularVelocity, 0.0f, 0.01f, "drag: spin damped");

		// Huge drag must not blow up.
		PhysicsWorld thick = NewWorld();
		defer delete thick;
		Region(thick, 0.0f, 0.0f, 20.0f, 20.0f, .Fluid(1.0f, 1.0e6f, 1.0e6f));
		Rigidbody stuck = Crate(thick, 0.0f, 0.0f);
		stuck.velocity = .(10.0f, 0.0f);
		stuck.angularVelocity = 20.0f;
		Run(thick, 60);
		Check(Math.Abs(stuck.velocity.x) < 0.01f && Math.Abs(stuck.angularVelocity) < 0.01f, "drag: huge drag stays stable");
	}

	private static void WindAndMasks()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		world.gravity = .Zero;
		Effector2D wind = .Wind(.(6.0f, 0.0f));
		wind.layers = 2;
		ShapeId region = Region(world, 0.0f, 0.0f, 100.0f, 100.0f, wind);
		Rigidbody body = Crate(world, 0.0f, 0.0f, 2.0f);
		Rigidbody optedOut = Crate(world, 0.0f, 5.0f, 2.0f);
		Rigidbody outside = Crate(world, 0.0f, 80.0f, 2.0f);
		Check(world.SetBodyEffectorMask(optedOut.id, ~(uint32)2), "mask: sets");
		Run(world, 60);
		Near(body.velocity.x, 3.0f, 0.001f, "wind: a = F / m");
		Check(optedOut.velocity.x == 0.0f, "mask: opted out body untouched");
		Check(outside.velocity.x == 0.0f, "wind: body outside untouched");
		world.SetBodyEffectorMask(optedOut.id, 2);
		Run(world, 60);
		Near(optedOut.velocity.x, 3.0f, 0.001f, "mask: opted back in");

		Check(world.SetShapeEffector(region, .()), "wind: removed");
		Effector2D read;
		Check(!world.TryGetShapeEffector(region, out read), "wind: none left");
		float speed = body.velocity.x;
		Run(world, 10);
		Near(body.velocity.x, speed, 0.0001f, "wind: no force after removal");
		Check(!world.SetShapeEffector(region, .Fluid(-1.0f)), "validate: negative density");
		Check(!world.SetShapeEffector(region, .Radial(1.0f, .Inverse, 0.0f)), "validate: zero reference distance");
	}

	// Speed gained in one tick by a 2 kg body at distance d.
	private static float Pull(EffectorFalloff falloff, float d, bool massIndependent = false)
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		world.gravity = .Zero;
		Rigidbody centre = world.AddBody(.Zero, 1.0f, true);
		ShapeId shape = centre.AddCircleShape(20.0f);
		world.SetShapeSensor(shape, true);
		world.SetShapeEffector(shape, .Radial(12.0f, falloff, 4.0f, massIndependent));
		Rigidbody body = Crate(world, d, 0.0f, 2.0f);
		world.Step(Dt);
		return -body.velocity.x / Dt;
	}

	private static void Radial()
	{
		Near(Pull(.Constant, 8.0f), 6.0f, 0.001f, "radial: constant");
		Near(Pull(.Linear, 1.0f), 4.5f, 0.001f, "radial: linear");
		Near(Pull(.Linear, 8.0f), 0.0f, 0.001f, "radial: linear beyond range");
		Near(Pull(.Inverse, 8.0f), 3.0f, 0.001f, "radial: inverse");
		Near(Pull(.InverseSquare, 8.0f), 1.5f, 0.001f, "radial: inverse square");
		Near(Pull(.InverseSquare, 2.0f), 6.0f, 0.001f, "radial: capped inside the reference distance");
		Near(Pull(.Constant, 8.0f, true), 12.0f, 0.001f, "radial: mass independent");
		Near(Pull(.Constant, 25.0f), 0.0f, 0.001f, "radial: outside the region");
	}

	private static void ZoneGravity()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		Region(world, 0.0f, 0.0f, 20.0f, 20.0f, .Gravity(.(0.0f, 3.0f)));
		// A later region wins where they overlap.
		Region(world, 5.0f, 0.0f, 4.0f, 4.0f, .Gravity(.(2.0f, 0.0f)));
		Rigidbody body = Crate(world, -3.0f, 0.0f);
		Rigidbody scaled = Crate(world, 0.0f, 0.0f);
		scaled.gravityScale = 0.5f;
		Rigidbody overlap = Crate(world, 5.0f, 0.0f);
		Rigidbody outside = Crate(world, 30.0f, 0.0f);
		Run(world, 30);
		Near(body.velocity.y, 1.5f, 0.001f, "zone: gravity replaced");
		Near(scaled.velocity.y, 0.75f, 0.001f, "zone: gravity scale applies");
		Near(overlap.velocity.x, 1.0f, 0.001f, "zone: last region wins");
		Near(overlap.velocity.y, 0.0f, 0.001f, "zone: earlier region replaced");
		Near(outside.velocity.y, -4.905f, 0.001f, "zone: world gravity outside");
	}

	// Resting bodies in water still fall asleep, and a new effector wakes them.
	private static void SleepingPool()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		ShapeId water = Region(world, 0.0f, -5.0f, 20.0f, 10.0f, .Fluid(2.0f, 6.0f, 2.0f));
		world.AddBody(.(0.0f, -6.0f), 1.0f, true).AddBoxShape(10.0f, 1.0f);
		Rigidbody lower = Crate(world, 0.0f, -4.999f, 4.0f);
		Rigidbody upper = Crate(world, 0.0f, -3.998f, 4.0f);
		world.SetAllowSleep(lower.id, true);
		world.SetAllowSleep(upper.id, true);
		Run(world, 600);
		Check(world.IsBodySleeping(lower.id) && world.IsBodySleeping(upper.id), "sleep: submerged stack sleeps");
		world.SetShapeEffector(water, .Fluid(8.0f, 6.0f, 2.0f));
		Check(!world.IsBodySleeping(lower.id), "sleep: changing the effector wakes");
	}

	private static BodyId Scene(PhysicsWorld world)
	{
		world.AddBody(.(0.0f, -10.5f), 1.0f, true).AddBoxShape(40.0f, 1.0f);
		Region(world, 0.0f, -5.0f, 30.0f, 10.0f, .Fluid(2.0f, 3.0f, 1.0f, .(0.5f, 0.0f)));
		Region(world, -5.0f, 3.0f, 8.0f, 8.0f, .Wind(.(3.0f, 1.0f)));
		Region(world, 5.0f, 3.0f, 8.0f, 8.0f, .Radial(4.0f, .Linear, 6.0f));
		BodyId first = default;
		for (int i < 24)
		{
			Rigidbody body = world.AddBody(.((i % 8) * 1.6f - 6.0f, 1.0f + (i / 8) * 1.4f), 0.5f + (i % 3));
			if (i % 3 == 0)
				body.AddCircleShape(0.5f);
			else if (i % 3 == 1)
				body.AddBoxShape(1.0f, 0.6f);
			else
				body.AddCapsuleShape(0.4f, 0.3f);
			if (i == 0)
				first = body.id;
		}
		return first;
	}

	private static void Parity()
	{
		PhysicsWorld single = NewWorld();
		defer delete single;
		PhysicsWorld multi = NewWorld(4);
		defer delete multi;
		BodyId first = Scene(single);
		Scene(multi);
		bool same = true;
		for (int i < 240)
		{
			single.Step(Dt);
			multi.Step(Dt);
			same &= single.ComputeStateHash() == multi.ComputeStateHash();
		}
		Check(same, "parity: ST and MT match");

		uint64 before = single.ComputeStateHash();
		single.SetBodyEffectorMask(first, 0);
		Check(single.ComputeStateHash() != before, "parity: mask is hashed");
		single.SaveSnapshot();
		Run(single, 90);
		uint64 end = single.ComputeStateHash();
		Check(single.RestoreSnapshot(), "parity: restores");
		Run(single, 90);
		Check(single.ComputeStateHash() == end, "parity: snapshot replays");
		uint32 mask;
		Check(single.TryGetBodyEffectorMask(first, out mask) && mask == 0, "parity: mask restored");
	}
}
