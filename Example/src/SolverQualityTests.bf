using System;
using System.Collections;
using System.Diagnostics;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Example;

public static class SolverQualityTests
{
	const float Dt = 1.0f / 60.0f;
	static int checks;
	static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;
		Validation();
		Stacks();
		TileSlides();
		Stiffness();
		Speculative();
		Variants();
		Allocations();
		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	static void Check(bool condition, StringView name)
	{
		checks++;
		if (!condition)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {name}");
		}
	}

	static Vector2D Position(PhysicsWorld world, BodyId id)
	{
		Vector2D value;
		world.TryGetPosition(id, out value);
		return value;
	}

	static float Rotation(PhysicsWorld world, BodyId id)
	{
		float value;
		world.TryGetRotation(id, out value);
		return value;
	}

	static Vector2D Velocity(PhysicsWorld world, BodyId id)
	{
		Vector2D value;
		world.TryGetVelocity(id, out value);
		return value;
	}

	static PhysicsWorld NewWorld(int32 workers = 0, float gravity = -9.81f)
	{
		PhysicsWorld world = new .(workers);
		world.useWorldBounds = false;
		world.gravity = .(0, gravity);
		return world;
	}

	static Rigidbody AddCrate(PhysicsWorld world, Vector2D position, float friction = 0.6f)
	{
		Rigidbody crate = world.AddBody(position);
		crate.AddBoxShape(1.0f, 1.0f, restitution: 0.0f, friction: friction);
		return crate;
	}

	static void AddFloor(PhysicsWorld world)
	{
		world.AddBody(.(0, -0.5f), isStatic: true).AddBoxShape(100.0f, 1.0f, restitution: 0.0f, friction: 0.6f);
	}

	static void Validation()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		SolverSettings settings = world.solverSettings;
		Check(settings.velocityIterations == 8 && settings.positionIterations == 3 && settings.subSteps == 1, "default iterations");
		settings.subSteps = 0;
		Check(!world.SetSolverSettings(settings), "zero substeps rejected");
		settings = .();
		settings.maxCorrection = float.NaN;
		Check(!world.SetSolverSettings(settings), "NaN rejected");
		settings = .();
		settings.speculativeDistance = 1.0f;
		Check(!world.SetSolverSettings(settings), "margin above broadphase margin rejected");
		Check(world.solverSettings.subSteps == 1 && world.solverSettings.speculativeDistance == 0.0f, "rejected values change nothing");
	}

	// Stands, keeps its shape and falls asleep. Also the stacking benchmark.
	static void Stack(StringView name, bool pyramid, SolverSettings settings, bool required = true, int ticks = 900)
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		Check(world.SetSolverSettings(settings), "settings accepted");
		AddFloor(world);

		List<Rigidbody> crates = scope .();
		List<Vector2D> starts = scope .();
		if (pyramid)
		{
			// 40 crates: a pyramid with base 9 less its top 5.
			for (int row = 0; row < 9 && starts.Count < 40; row++)
				for (int i = 0; i < 9 - row && starts.Count < 40; i++)
					starts.Add(.((i + row * 0.5f) * 1.05f - 4.5f, 0.5f + row));
		}
		else
		{
			for (int i = 0; i < 20; i++)
				starts.Add(.(0, 0.5f + i));
		}
		for (Vector2D start in starts)
			crates.Add(AddCrate(world, start));

		Stopwatch watch = scope .(true);
		for (int tick = 0; tick < ticks; tick++)
			world.Step(Dt);
		watch.Stop();

		float drift = 0.0f;
		float sag = 0.0f;
		int asleep = 0;
		for (int i = 0; i < crates.Count; i++)
		{
			Vector2D position = Position(world, crates[i].id);
			drift = Math.Max(drift, Math.Abs(position.x - starts[i].x));
			sag = Math.Max(sag, starts[i].y - position.y);
			if (world.BodySleepOperation(crates[i].id, 2))
				asleep++;
		}
		Console.WriteLine(scope $"  {name}: {watch.Elapsed.TotalMilliseconds / ticks:0.000} ms/step, drift {drift:0.0000}, sag {sag:0.0000}, asleep {asleep}/{crates.Count}");
		if (!required)
			return;
		Check(drift < 0.1f && sag < 0.3f, scope $"{name} stable");
		Check(asleep == crates.Count, scope $"{name} sleeps");
	}

	static void Stacks()
	{
		Stack("pyramid40", true, .());
		// A recorded limit: 8 iterations at one substep cannot hold 20 crates.
		Stack("column20 (default, not checked)", false, .(), false);
		SolverSettings settings = .();
		settings.subSteps = 4;
		Stack("pyramid40 subSteps=4", true, settings);
		Stack("column20 subSteps=4", false, settings);
	}

	// Slides over 200 unit tiles and returns the largest per-tick departure from
	// the friction-only motion, vertical included.
	static float Slide(bool circle, bool compound, bool removeEdges, float friction, out float travelled)
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		SolverSettings settings = .();
		settings.internalEdgeRemoval = removeEdges;
		world.SetSolverSettings(settings);

		if (compound)
		{
			Rigidbody ground = world.AddBody(.Zero, isStatic: true);
			for (int i = 0; i < 200; i++)
				{
				ColliderSettings material = .();
				material.restitution = 0.0f;
				material.friction = friction;
				world.AddCollider(ground.id, ColliderDesc.Box(1.0f, 1.0f), Vector2D(i, -0.5f), material);
			}
		}
		else
		{
			for (int i = 0; i < 200; i++)
				world.AddBody(.(i, -0.5f), isStatic: true).AddBoxShape(1.0f, 1.0f, restitution: 0.0f, friction: friction);
		}

		Rigidbody slider = world.AddBody(.(0.0f, 0.5f));
		if (circle)
			slider.AddCircleShape(0.5f, restitution: 0.0f, friction: friction);
		else
			slider.AddBoxShape(1.0f, 1.0f, restitution: 0.0f, friction: friction);
		slider.linearDamping = 0;
		slider.angularDamping = 0;
		slider.SetAllowSleep(false);
		for (int i = 0; i < 30; i++)
			world.Step(Dt);

		float speed = 40.0f;
		world.SetVelocity(slider.id, .(speed, 0));
		// A circle without friction slides without starting to roll.
		float loss = friction * 9.81f * Dt;
		float worst = 0.0f;
		float startX = Position(world, slider.id).x;
		for (int tick = 0; tick < 600 && Position(world, slider.id).x < 198.0f && speed > 1.0f; tick++)
		{
			world.Step(Dt);
			speed -= loss;
			Vector2D velocity = Velocity(world, slider.id);
			worst = Math.Max(worst, Math.Max(speed - velocity.x, Math.Abs(velocity.y)));
		}
		travelled = Position(world, slider.id).x - startX;
		return worst;
	}

	static void TileSlides()
	{
		float travelled;
		for (int compound = 0; compound < 2; compound++)
		{
			StringView layout = compound == 0 ? "bodies" : "compound";
			float crate = Slide(false, compound == 1, true, 0.0f, out travelled);
			Console.WriteLine(scope $"  box slide ({layout}): worst deviation {crate:0.0000}, travelled {travelled:0.0}");
			Check(crate < 0.05f && travelled > 190.0f, "box slides over tiles");
			float ball = Slide(true, compound == 1, true, 0.0f, out travelled);
			Console.WriteLine(scope $"  circle slide ({layout}): worst deviation {ball:0.0000}, travelled {travelled:0.0}");
			Check(ball < 0.05f && travelled > 190.0f, "circle slides over tiles");
		}

		// With friction, speed must follow v - mu g t.
		float deviation = Slide(false, false, true, 0.1f, out travelled);
		Console.WriteLine(scope $"  box slide mu=0.1: worst deviation {deviation:0.0000}, travelled {travelled:0.0}");
		Check(travelled > 190.0f && deviation < 0.2f, "frictional slide loses only friction");

		float raw = Slide(false, false, false, 0.0f, out travelled);
		Console.WriteLine(scope $"  box slide without removal: worst deviation {raw:0.0000}, travelled {travelled:0.0}");
	}

	// Largest anchor separation of a 20-link chain holding a heavy weight.
	static float ChainStretch(int subSteps)
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		SolverSettings settings = .();
		settings.subSteps = subSteps;
		world.SetSolverSettings(settings);

		Rigidbody anchor = world.AddBody(.Zero, isStatic: true);
		List<Rigidbody> links = scope .();
		BodyId previous = anchor.id;
		for (int i = 0; i < 20; i++)
		{
			Rigidbody link = world.AddBody(.(0.5f + i, 0));
			link.AddBoxShape(0.8f, 0.2f, i == 19 ? 100.0f : 1.0f);
			world.AddRevoluteJoint(previous, link.id, .(i, 0));
			links.Add(link);
			previous = link.id;
		}

		float worst = 0.0f;
		for (int tick = 0; tick < 240; tick++)
		{
			world.Step(Dt);
			for (int i = 1; i < links.Count; i++)
			{
				Vector2D a = Position(world, links[i - 1].id) + Vector2D(0.5f, 0).Rotate(Rotation(world, links[i - 1].id));
				Vector2D b = Position(world, links[i].id) + Vector2D(-0.5f, 0).Rotate(Rotation(world, links[i].id));
				worst = Math.Max(worst, (a - b).Length);
			}
		}
		return worst;
	}

	static void Stiffness()
	{
		float one = ChainStretch(1);
		float four = ChainStretch(4);
		Console.WriteLine(scope $"  stiffness metric (max chain joint gap): subSteps=1 {one:0.00000}, subSteps=4 {four:0.00000}");
		Check(four < one * 0.5f, "substeps stiffen the chain");
	}

	static void Speculative()
	{
		PhysicsWorld world = NewWorld(0, 0);
		defer delete world;
		SolverSettings settings = .();
		settings.speculativeDistance = 0.05f;
		world.SetSolverSettings(settings);
		world.AddBody(.(0, -0.5f), isStatic: true).AddBoxShape(10.0f, 1.0f, restitution: 0.0f);

		Rigidbody crate = AddCrate(world, .(0, 0.54f));
		world.SetVelocity(crate.id, .(0, -3.0f));
		float lowest = float.MaxValue;
		for (int tick = 0; tick < 30; tick++)
		{
			world.Step(Dt);
			lowest = Math.Min(lowest, Position(world, crate.id).y);
		}
		Check(lowest > 0.5f - PhysicsSettings.LinearSlop, "speculative contact stops the crate at the surface");
		Check(Math.Abs(Rotation(world, crate.id)) < 0.001f, "flat approach does not spin");

		Rigidbody ball = world.AddBody(.(3, 0.54f));
		ball.AddCircleShape(0.5f, restitution: 0.0f);
		world.SetVelocity(ball.id, .(0, -3.0f));
		for (int tick = 0; tick < 30; tick++)
			world.Step(Dt);
		Check(Position(world, ball.id).y > 0.5f - PhysicsSettings.LinearSlop, "speculative contact stops the ball at the surface");

		// Average combine with the floor: restitution 0.5 of a 3 m/s approach.
		Rigidbody bouncer = world.AddBody(.(-3, 0.54f));
		bouncer.AddCircleShape(0.5f, restitution: 1.0f);
		bouncer.linearDamping = 0;
		world.SetVelocity(bouncer.id, .(0, -3.0f));
		for (int tick = 0; tick < 5; tick++)
			world.Step(Dt);
		Check(Math.Abs(Velocity(world, bouncer.id).y - 1.5f) < 0.2f, "speculative contact keeps restitution");
	}

	// The remaining tunables, and ST / MT parity with everything on.
	static void Variants()
	{
		SolverSettings settings = .();
		settings.contactHertz = 30.0f;
		settings.subSteps = 4;
		Stack("column20 soft subSteps=4", false, settings);

		settings = .();
		settings.speculativeDistance = 0.02f;
		settings.internalEdgeRemoval = true;
		settings.subSteps = 4;
		Stack("column20 speculative subSteps=4", false, settings);

		settings.subSteps = 3;
		settings.contactHertz = 30.0f;
		settings.jointRecovery = 0.1f;
		uint64 single = Hash(0, settings);
		Check(single == Hash(0, settings), "repeatable with every option on");
		Check(single == Hash(3, settings), "ST and MT agree with every option on");
		Check(single != Hash(0, .()), "options change the result");
	}

	static void Allocations()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		SolverSettings settings = .();
		settings.subSteps = 4;
		settings.contactHertz = 30.0f;
		settings.speculativeDistance = 0.02f;
		settings.internalEdgeRemoval = true;
		world.SetSolverSettings(settings);
		AddFloor(world);
		List<Rigidbody> crates = scope .();
		for (int i = 0; i < 10; i++)
			crates.Add(AddCrate(world, .(0, 0.5f + i)));
		for (Rigidbody crate in crates)
			crate.SetAllowSleep(false);

		for (int tick = 0; tick < 240; tick++)
			world.Step(Dt);
		int capacity = world.GetReusableBufferCapacity();
		bool grew = false;
		for (int tick = 0; tick < 300; tick++)
		{
			world.Step(Dt);
			grew |= world.GetReusableBufferCapacity() != capacity;
		}
		Check(!grew, "no reusable buffer grows with every option on");
	}

	static uint64 Hash(int32 workers, SolverSettings settings)
	{
		PhysicsWorld world = NewWorld(workers);
		defer delete world;
		world.SetSolverSettings(settings);
		for (int i = -10; i < 10; i++)
			world.AddBody(.(i, -0.5f), isStatic: true).AddBoxShape(1.0f, 1.0f);
		Rigidbody previous = AddCrate(world, .(-6, 6));
		for (int i = 0; i < 60; i++)
		{
			Rigidbody crate = AddCrate(world, .((i % 7) * 1.1f - 3.0f, 1.0f + (i / 7) * 1.1f));
			if (i % 15 == 0)
				world.AddRevoluteJoint(previous.id, crate.id, Position(world, crate.id));
			previous = crate;
		}
		for (int tick = 0; tick < 180; tick++)
			world.Step(Dt);
		return world.ComputeStateHash();
	}
}
