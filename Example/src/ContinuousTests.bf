using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;

namespace Example;

// Headless checks for continuous collision. Run with `Example --test-ccd`.
public static class ContinuousTests
{
	private const float Dt = 1.0f / 60.0f;
	private const float Speed = 100.0f;
	private static int checks;
	private static int failures;

	private static String[4] shapeNames = .("circle", "box", "capsule", "thin polygon");

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestStaticWalls();
		TestSliding();
		TestSegmentsAndKinematic();
		TestDynamicPairs();
		TestFlag();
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

	private static Rigidbody AddShot(PhysicsWorld world, int kind, Vector2D position, Vector2D velocity)
	{
		Rigidbody body = world.AddBody(position, mass: 1.0f);
		switch (kind)
		{
		case 0: body.AddCircleShape(0.1f);
		case 1: body.AddBoxShape(0.2f, 0.2f);
		case 2: body.AddCapsuleShape(0.15f, 0.05f);
		default:
			Vector2D[4] sliver = .(.(-0.3f, -0.01f), .(0.3f, -0.01f), .(0.3f, 0.01f), .(-0.3f, 0.01f));
			body.AddPolygonShape(Span<Vector2D>(&sliver[0], 4));
		}
		body.velocity = velocity;
		return body;
	}

	private static float Energy(Rigidbody body)
	{
		float spin = body.angularVelocity;
		return body.mass * body.velocity.LengthSquared + body.inertia * spin * spin;
	}

	// A 0.1 m wall at x = 5: one box, or a column of 0.1 m tiles.
	private static void AddWall(PhysicsWorld world, bool tiles)
	{
		if (!tiles)
		{
			world.AddBody(.(5.0f, 0.0f), isStatic: true).AddBoxShape(0.1f, 20.0f);
			return;
		}
		for (int i = -100; i <= 100; i++)
			world.AddBody(.(5.0f, i * 0.1f), isStatic: true).AddBoxShape(0.1f, 0.1f);
	}

	private static void TestStaticWalls()
	{
		for (int kind = 0; kind < 4; kind++)
		{
			for (bool tiles in bool[2](false, true))
			{
				for (bool flag in bool[2](false, true))
				{
					for (BroadphaseKind broadphaseKind in BroadphaseKind[2](.SAP, .Tree))
					{
						// Head on, onto a tile seam, oblique, and spinning at several phases.
						for (int shot = 0; shot < 8; shot++)
						{
							PhysicsWorld world = NewWorld();
							defer delete world;
							world.broadphaseKind = broadphaseKind;
							AddWall(world, tiles);

							Vector2D start = .(shot * 0.17f, shot == 1 ? 0.05f : 0.0f);
							Vector2D velocity = shot == 2 ? .(Speed * 0.8f, Speed * 0.6f) : .(Speed, 0.0f);
							Rigidbody body = AddShot(world, kind, start, velocity);
							world.SetContinuous(body.id, flag);
							if (shot >= 3)
							{
								body.rotation = shot * 0.4f;
								body.angularVelocity = (shot - 5) * 8.0f;
							}

							float energy = Energy(body);
							float farthest = start.x;
							bool gained = false;
							for (int tick = 0; tick < 60; tick++)
							{
								world.Step(Dt);
								farthest = Math.Max(farthest, body.position.x);
								gained |= Energy(body) > energy * 1.001f;
							}
							String name = scope $"{shapeNames[kind]} tiles={tiles} flag={flag} {broadphaseKind} shot {shot}";
							Check(farthest < 5.0f && body.position.x < 5.0f, scope $"no tunnelling {name} (farthest {farthest})");
							Check(!gained, scope $"no energy gain {name}");
							Check(farthest > 4.5f, scope $"reached the wall {name} (farthest {farthest})");
						}
					}
				}
			}
		}
	}

	// Fast motion along a tile floor under gravity must not snag on tile seams.
	private static void TestSliding()
	{
		for (int kind = 0; kind < 3; kind++)
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			world.gravity = .(0.0f, -10.0f);
			for (int i = 0; i < 400; i++)
			{
				Rigidbody tile = world.AddBody(.(i * 0.5f, -0.25f), isStatic: true);
				tile.AddBoxShape(0.5f, 0.5f, friction: 0.0f);
			}
			Rigidbody body = AddShot(world, kind, .(1.0f, kind == 2 ? 0.05f : 0.1f), .(30.0f, 0.0f));
			body.SetFreezeRotation(true);
			float lowest = 1.0f;
			for (int tick = 0; tick < 120; tick++)
			{
				world.Step(Dt);
				lowest = Math.Min(lowest, body.position.y);
			}
			// Friction of the shape itself still slows it; it must keep going.
			Check(body.position.x > 20.0f && lowest > 0.0f, scope $"slides over seams {shapeNames[kind]} (x {body.position.x}, y {lowest})");
		}
	}

	private static void TestSegmentsAndKinematic()
	{
		for (int kind = 0; kind < 4; kind++)
		{
			// Zero-thickness geometry: a two-sided segment and a two-sided chain.
			for (bool chain in bool[2](false, true))
			{
				PhysicsWorld world = NewWorld();
				defer delete world;
				Rigidbody wall = world.AddBody(.(5.0f, 0.0f), isStatic: true);
				if (chain)
				{
					Vector2D[3] links = .(.(0.0f, -3.0f), .(0.0f, 1.0f), .(0.0f, 3.0f));
					wall.AddChainShape(.(&links[0], 3), isTwoSided: true);
				}
				else
					wall.AddSegmentShape(.(0.0f, -3.0f), .(0.0f, 3.0f), isTwoSided: true);
				Rigidbody body = AddShot(world, kind, .Zero, .(Speed, 0.0f));
				for (int tick = 0; tick < 30; tick++)
					world.Step(Dt);
				Check(body.position.x < 5.0f, scope $"{shapeNames[kind]} stopped by chain={chain} (x {body.position.x})");
			}

			// Into a resting kinematic wall, and a fast kinematic wall into a resting body.
			for (bool wallMoves in bool[2](false, true))
			{
				PhysicsWorld world = NewWorld();
				defer delete world;
				Rigidbody wall = world.AddBody(.(5.0f, 0.0f));
				wall.AddBoxShape(0.1f, 6.0f);
				world.SetMotion(wall.id, .Kinematic);
				Rigidbody body = AddShot(world, kind, .Zero, wallMoves ? .Zero : .(Speed, 0.0f));
				bool passed = false;
				for (int tick = 0; tick < 30; tick++)
				{
					if (wallMoves)
						wall.velocity = .(-Speed, 0.0f);
					world.Step(Dt);
					passed |= body.position.x > wall.position.x;
				}
				Check(!passed, scope $"{shapeNames[kind]} kinematic wall, wall moves={wallMoves}");
			}
		}

		// A one-sided segment lets fast bodies through from behind.
		PhysicsWorld world = NewWorld();
		defer delete world;
		// Front faces -x.
		world.AddBody(.(5.0f, 0.0f), isStatic: true).AddSegmentShape(.(0.0f, -3.0f), .(0.0f, 3.0f));
		Rigidbody behind = AddShot(world, 0, .(10.0f, 0.0f), .(-Speed, 0.0f));
		for (int tick = 0; tick < 30; tick++)
			world.Step(Dt);
		Check(behind.position.x < 0.0f, "one-sided segment passable from behind");
	}

	private static void TestDynamicPairs()
	{
		for (int kind = 0; kind < 4; kind++)
		{
			// 0 = flag on the bullet, 1 = flag on the target, 2 = both, head-on.
			for (int mode = 0; mode < 3; mode++)
			{
				PhysicsWorld world = NewWorld();
				defer delete world;
				Rigidbody bullet = AddShot(world, kind, .Zero, .(Speed, 0.0f));
				Rigidbody plate = world.AddBody(.(5.0f, 0.0f), mass: 1.0f);
				plate.AddBoxShape(0.1f, 2.0f);
				if (mode == 2)
					plate.velocity = .(-Speed, 0.0f);
				if (mode != 1)
					world.SetContinuous(bullet.id, true);
				if (mode != 0)
					world.SetContinuous(plate.id, true);

				float energy = Energy(bullet) + Energy(plate);
				float momentum = bullet.mass * bullet.velocity.x + plate.mass * plate.velocity.x;
				bool passed = false;
				bool gained = false;
				for (int tick = 0; tick < 30; tick++)
				{
					world.Step(Dt);
					passed |= bullet.position.x > plate.position.x;
					gained |= Energy(bullet) + Energy(plate) > energy * 1.001f;
				}
				String name = scope $"{shapeNames[kind]} mode {mode}";
				Check(!passed, scope $"dynamic-dynamic no tunnelling {name}");
				Check(!gained, scope $"dynamic-dynamic no energy gain {name}");
				Check(Math.Abs(bullet.mass * bullet.velocity.x + plate.mass * plate.velocity.x - momentum) < 0.5f, scope $"momentum {name}");
			}
		}

		// Opt-in: without the flag two dynamic bodies may pass each other.
		PhysicsWorld world = NewWorld();
		defer delete world;
		Rigidbody bullet = AddShot(world, 0, .Zero, .(Speed, 0.0f));
		Rigidbody plate = world.AddBody(.(5.0f, 0.0f), mass: 1.0f);
		plate.AddBoxShape(0.1f, 2.0f);
		for (int tick = 0; tick < 30; tick++)
			world.Step(Dt);
		Check(bullet.position.x > plate.position.x, "dynamic-dynamic CCD is opt-in");
	}

	private static void TestFlag()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		Rigidbody body = AddShot(world, 0, .Zero, .Zero);
		Check(!world.IsContinuous(body.id), "off by default");
		Check(world.SetContinuous(body.id, true) && world.IsContinuous(body.id), "set");
		BodyStatus2D status;
		Check(world.TryGetBodyStatus(body.id, out status) && status.HasFlag(.Continuous), "status bit");
		body.SetFreezeRotation(true);
		world.SetMotion(body.id, .Kinematic);
		world.SetMotion(body.id, .Dynamic);
		world.Step(Dt);
		Check(world.IsContinuous(body.id), "survives motion and freeze-rotation changes");
		Check(world.SetContinuous(body.id, false) && !world.IsContinuous(body.id), "clear");
		world.DestroyBody(body.id);
		world.Step(Dt);
		Check(!world.SetContinuous(body.id, true) && !world.IsContinuous(body.id), "stale handle");
	}

	// Fast mixed bodies in a closed arena of thin walls.
	private static uint64 ArenaHash(int32 workers, BroadphaseKind broadphaseKind, ref int escaped)
	{
		PhysicsWorld world = NewWorld(workers);
		defer delete world;
		world.broadphaseKind = broadphaseKind;
		world.gravity = .(0.0f, -10.0f);
		world.AddBody(.(0.0f, -8.0f), isStatic: true).AddBoxShape(16.1f, 0.1f);
		world.AddBody(.(0.0f, 8.0f), isStatic: true).AddBoxShape(16.1f, 0.1f);
		world.AddBody(.(-8.0f, 0.0f), isStatic: true).AddBoxShape(0.1f, 16.1f);
		world.AddBody(.(8.0f, 0.0f), isStatic: true).AddBoxShape(0.1f, 16.1f);

		Rigidbody[80] bodies = default;
		for (int i = 0; i < bodies.Count; i++)
		{
			Vector2D position = .((i % 10) * 1.2f - 5.4f, (i / 10) * 1.2f - 4.2f);
			Vector2D velocity = .(((i * 37) % 11 - 5) * 20.0f, ((i * 53) % 13 - 6) * 16.0f);
			bodies[i] = AddShot(world, i % 4, position, velocity);
			world.SetContinuous(bodies[i].id, i % 3 == 0);
		}

		uint64 hash = 14695981039346656037UL;
		for (int tick = 0; tick < 600; tick++)
		{
			world.Step(Dt);
			hash = (hash ^ world.ComputeStateHash()) * 1099511628211UL;
		}

		escaped = 0;
		for (Rigidbody body in bodies)
		{
			if (!(Math.Abs(body.position.x) < 8.0f && Math.Abs(body.position.y) < 8.0f))
				escaped++;
		}
		return hash;
	}

	private static void TestParity()
	{
		int escapedSingle = 0;
		int escapedMulti = 0;
		int escapedTree = 0;
		uint64 single = ArenaHash(0, .SAP, ref escapedSingle);
		Check(single == ArenaHash(4, .SAP, ref escapedMulti), "ST/MT hashes equal over 600 ticks");
		Check(single == ArenaHash(4, .Tree, ref escapedTree), "SAP/Tree hashes equal over 600 ticks");
		Check(escapedSingle + escapedMulti + escapedTree == 0, scope $"nothing leaves the arena ({escapedSingle} escaped)");
	}
}
