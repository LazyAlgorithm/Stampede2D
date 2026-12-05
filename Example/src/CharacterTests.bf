using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;

namespace Example;

// Headless checks for CharacterController2D. Run with `Example --test-character`.
public static class CharacterTests
{
	private const float Dt = 1.0f / 60.0f;
	private const float Pi = 3.14159265f;
	// Capsule centre height above the floor it stands on: halfLength + radius + skin.
	private const float Stand = 0.81f;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		Flat();
		Slopes();
		Steps();
		Gaps();
		Platforms();
		OneWay();
		Crates();
		Corners();
		Parity();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	public static int RunSolverFixtures(int subSteps)
	{
		checks = 0;
		failures = 0;
		Seams(subSteps);
		Slopes(subSteps);
		Corners(subSteps);
		OneWay(subSteps);
		Platforms(subSteps);
		Console.WriteLine(scope $"{checks - failures}/{checks} gameplay checks passed ({failures} failures)");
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

	private static PhysicsWorld NewWorld(int32 workers = 0, int subSteps = 1)
	{
		PhysicsWorld world = new .(workers);
		world.useWorldBounds = false;
		world.gravity = .(0.0f, -9.81f);
		if (subSteps != 1)
		{
			SolverSettings settings = .();
			settings.subSteps = subSteps;
			Check(world.SetSolverSettings(settings), "character fixture profile accepted");
		}
		return world;
	}

	// Static box given by its edges.
	private static BodyId Block(PhysicsWorld world, float left, float right, float bottom, float top)
	{
		Rigidbody body = world.AddBody(.((left + right) * 0.5f, (bottom + top) * 0.5f), 1.0f, true);
		body.AddBoxShape(right - left, top - bottom);
		return body.id;
	}

	// Ramp rising from (x, 0) at angle degrees, length along the ground.
	private static void Ramp(PhysicsWorld world, float x, float degrees, float run)
	{
		float height = run * Math.Tan(degrees * Pi / 180.0f);
		Rigidbody body = world.AddBody(.(x, 0.0f), 1.0f, true);
		Vector2D[3] corners = .(.(0.0f, 0.0f), .(run, 0.0f), .(run, height));
		body.AddPolygonShape(Span<Vector2D>(&corners[0], 3));
	}

	private static CharacterController2D At(float x, float y)
	{
		CharacterController2D character = .();
		character.position = .(x, y);
		return character;
	}

	// The usual game loop: step, then move with gravity and an optional run speed.
	private static void Tick(PhysicsWorld world, ref CharacterController2D character, ref float fall, float run)
	{
		world.Step(Dt);
		fall = (character.grounded && fall <= 0.0f) || (character.onCeiling && fall > 0.0f) ? 0.0f : fall;
		fall -= 9.81f * Dt;
		character.Move(world, .(run, fall), Dt);
	}

	private static void Run(PhysicsWorld world, ref CharacterController2D character, float run, int ticks)
	{
		float fall = 0.0f;
		for (int i < ticks)
			Tick(world, ref character, ref fall, run);
	}

	// Largest per-tick movement over ticks, to catch jitter at rest.
	private static float Jitter(PhysicsWorld world, ref CharacterController2D character, float run, int ticks)
	{
		float fall = 0.0f;
		float worst = 0.0f;
		for (int i < ticks)
		{
			Vector2D before = character.position;
			Tick(world, ref character, ref fall, run);
			worst = Math.Max(worst, (character.position - before).Length);
		}
		return worst;
	}

	private static void Flat()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId floor = Block(world, -20, 20, -1, 0);
		CharacterController2D character = At(0, 2);
		Run(world, ref character, 0, 60);
		Check(character.grounded && Math.Abs(character.position.y - Stand) < 0.002f, scope $"flat: lands at skin height ({character.position.y})");
		Check(character.groundBody == world.GetBodyToken(floor) && character.groundNormal.y > 0.999f, "flat: ground outputs");
		Check(Jitter(world, ref character, 0, 60) < 0.0001f, "flat: still at rest");

		float x = character.position.x;
		bool steady = true;
		float fall = 0.0f;
		for (int i < 60)
		{
			Tick(world, ref character, ref fall, 3);
			steady &= character.grounded && Math.Abs(character.position.y - Stand) < 0.002f && !character.onWall;
		}
		Check(steady && Math.Abs(character.position.x - x - 3.0f) < 0.01f, scope $"flat: walks 3 m level ({character.position.x - x})");

		// Jump into a ceiling.
		Block(world, 0, 10, 2, 3);
		fall = 6.0f;
		bool ceiling = false;
		float top = 0.0f;
		for (int i < 60)
		{
			Tick(world, ref character, ref fall, 0);
			ceiling |= character.onCeiling;
			top = Math.Max(top, character.position.y);
		}
		Check(ceiling && top < 2.0f - 0.8f + 0.001f && character.grounded, scope $"flat: ceiling stops a jump ({top})");

		CharacterController2D bad = character;
		Check(!bad.Move(world, .(float.NaN, 0), Dt) && !bad.Move(world, .Zero, 0) && bad.position == character.position, "flat: invalid input refused");
	}

	private static void Slopes(int subSteps = 1)
	{
		{
			PhysicsWorld world = NewWorld(subSteps: subSteps);
			defer delete world;
			Block(world, -20, 20, -1, 0);
			Ramp(world, 2, 30, 6);
			CharacterController2D character = At(0, Stand);
			Run(world, ref character, 0, 10);
			float fall = 0.0f;
			bool grounded = true;
			for (int i < 100)
			{
				Tick(world, ref character, ref fall, 3);
				grounded &= character.grounded;
			}
			Console.WriteLine(scope $"  walkable slope ascent x={character.position.x:0.000000} m y={character.position.y:0.000000} m grounded={grounded}");
			Check(grounded && character.position.y > Stand + 1.0f && Math.Abs(character.position.x - 5.0f) < 0.1f,
				scope $"30 deg: climbs at full horizontal speed ({character.position.x}, {character.position.y})");
			Check(Math.Abs(character.groundNormal.x + 0.5f) < 0.01f, "30 deg: ground normal");
			Vector2D rest = character.position;
			Check(Jitter(world, ref character, 0, 120) < 0.0001f && (character.position - rest).Length < 0.001f, "30 deg: no creep at rest");

			grounded = true;
			for (int i < 40)
			{
				Tick(world, ref character, ref fall, -3);
				grounded &= character.grounded;
			}
			Check(grounded && character.position.y < rest.y - 0.8f, "30 deg: snaps to the ground going down");
		}
		{
			PhysicsWorld world = NewWorld(subSteps: subSteps);
			defer delete world;
			Block(world, -20, 20, -1, 0);
			Ramp(world, 2, 60, 4);
			CharacterController2D character = At(0, Stand);
			Run(world, ref character, 3, 120);
			Check(character.grounded && character.position.y < Stand + 0.2f && character.position.x < 2.2f,
				scope $"60 deg: not climbed ({character.position.x}, {character.position.y})");
			Check(Jitter(world, ref character, 3, 60) < 0.001f, "60 deg: steady while pushing");

			// Dropped onto the face, it slides to the floor.
			CharacterController2D dropped = At(4, 6);
			bool floated = false;
			float fall = 0.0f;
			for (int i < 20)
				Tick(world, ref dropped, ref fall, 0);
			floated = !dropped.grounded;
			for (int i < 160)
				Tick(world, ref dropped, ref fall, 0);
			Check(floated && dropped.grounded && dropped.position.x < 2.2f && Math.Abs(dropped.position.y - Stand) < 0.01f,
				scope $"60 deg: slides down ({dropped.position.x}, {dropped.position.y})");

			CharacterController2D steeper = At(0, Stand);
			steeper.slopeLimit = 65.0f * Pi / 180.0f;
			Run(world, ref steeper, 0, 5);
			Run(world, ref steeper, 3, 80);
			Check(steeper.position.y > Stand + 1.5f, "60 deg: climbed with a 65 degree limit");
		}
	}

	private static void Steps()
	{
		for (float height in float[?](0.1f, 0.2f, 0.25f, 0.28f, 0.4f, 1.0f))
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			Block(world, -20, 20, -1, 0);
			Block(world, 2, 10, 0, height);
			CharacterController2D character = At(0, Stand);
			Run(world, ref character, 0, 5);
			Run(world, ref character, 3, 90);
			if (height <= 0.25f)
				Check(character.grounded && character.position.x > 3.5f && Math.Abs(character.position.y - Stand - height) < 0.01f,
					scope $"step {height}: climbed ({character.position.x}, {character.position.y})");
			else
				Check(character.grounded && (character.onWall || height < 0.4f) && character.position.x < 2.0f && Math.Abs(character.position.y - Stand) < 0.01f,
					scope $"step {height}: blocked ({character.position.x}, {character.position.y}, wall {character.onWall})");
		}

		PhysicsWorld world = NewWorld();
		defer delete world;
		Block(world, -20, 20, -1, 0);
		for (int i < 5)
			Block(world, 2 + i * 0.5f, 8, 0, 0.2f * (i + 1));
		CharacterController2D character = At(0, Stand);
		Run(world, ref character, 0, 5);
		Run(world, ref character, 3, 100);
		Check(character.grounded && Math.Abs(character.position.y - Stand - 1.0f) < 0.01f, scope $"stairs: up ({character.position.y})");
		Run(world, ref character, -3, 120);
		Check(character.grounded && Math.Abs(character.position.y - Stand) < 0.01f, scope $"stairs: down ({character.position.y})");
	}

	private static void Gaps()
	{
		for (float gap in float[?](0.2f, 2.0f))
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			Block(world, -10, 2, -1, 0);
			Block(world, 2 + gap, 12, -1, 0);
			CharacterController2D character = At(0, Stand);
			Run(world, ref character, 0, 5);
			Run(world, ref character, 3, 90);
			if (gap < 0.5f)
				Check(character.grounded && character.position.x > 4.0f && Math.Abs(character.position.y - Stand) < 0.01f,
					scope $"narrow gap: crossed ({character.position.x}, {character.position.y})");
			else
				Check(!character.grounded && character.position.y < -1.0f, scope $"wide gap: falls ({character.position.y})");
		}
	}

	private static void Platforms(int subSteps = 1)
	{
		for (Vector2D velocity in Vector2D[?](.(2, 0), .(0, 1.5f), .(0, -1.5f), .(1, 1)))
		{
			PhysicsWorld world = NewWorld(subSteps: subSteps);
			defer delete world;
			Rigidbody platform = world.AddBody(.(0, -0.25f), 1.0f, true);
			platform.AddBoxShape(3.0f, 0.5f);
			world.SetMotion(platform.id, .Kinematic);
			world.Step(Dt);
			CharacterController2D character = At(0.5f, Stand);
			Run(world, ref character, 0, 5);

			Vector2D at = .(0, -0.25f);
			float fall = 0.0f;
			bool riding = true;
			float drift = 0.0f;
			for (int i < 120)
			{
				at += velocity * Dt;
				world.SetKinematicTarget(platform.id, at, 0.0f);
				Tick(world, ref character, ref fall, 0);
				riding &= character.grounded && character.groundBody == world.GetBodyToken(platform.id);
				drift = Math.Max(drift, (character.position - at - .(0.5f, Stand + 0.25f)).Length);
			}
			Console.WriteLine(scope $"  moving platform velocity=({velocity.x}, {velocity.y}) m/s peak rider drift={drift:0.000000} m grounded={riding}");
			Check(riding && drift < 0.01f, scope $"platform ({velocity.x}, {velocity.y}): carried (drift {drift})");
		}
	}

	private static void OneWay(int subSteps = 1)
	{
		PhysicsWorld world = NewWorld(subSteps: subSteps);
		defer delete world;
		Block(world, -10, 10, -1, 0);
		BodyId ledge = Block(world, -2, 2, 1.8f, 2.0f);
		world.SetShapeOneWay(world.GetColliderShape(ledge, 0), .(0, 1));
		CharacterController2D character = At(0, Stand);
		Run(world, ref character, 0, 5);

		float fall = 8.0f;
		bool blocked = false;
		for (int i < 120)
		{
			Tick(world, ref character, ref fall, 0);
			blocked |= character.onCeiling;
		}
		Console.WriteLine(scope $"  one-way landing height={character.position.y:0.000000} m ceiling contact={blocked}");
		Check(!blocked && character.grounded && character.groundBody == world.GetBodyToken(ledge) && Math.Abs(character.position.y - 2.0f - Stand) < 0.01f,
			scope $"one-way: jumps up through and lands ({character.position.y})");
		Check(Jitter(world, ref character, 0, 60) < 0.0001f, "one-way: still at rest");
		Run(world, ref character, 3, 90);
		Check(character.grounded && Math.Abs(character.position.y - Stand) < 0.01f, "one-way: walks off the end");
		Run(world, ref character, -3, 90);
		Check(character.position.x < 0.5f && Math.Abs(character.position.y - Stand) < 0.01f, scope $"one-way: walks under it ({character.position.x}, {character.position.y})");
	}

	private static void Crates()
	{
		float[2] travel = default;
		for (int pass < 2)
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			Block(world, -20, 40, -1, 0);
			Rigidbody crate = world.AddBody(.(2, 0.4f), pass == 0 ? 10.0f : 100.0f);
			crate.AddBoxShape(0.8f, 0.8f);
			// Long enough to fall asleep, so the push also has to wake it.
			for (int i < 120)
				world.Step(Dt);
			CharacterController2D character = At(0, Stand);
			Run(world, ref character, 0, 5);
			Run(world, ref character, 2, 180);
			Vector2D at;
			world.TryGetPosition(crate.id, out at);
			travel[pass] = at.x - 2.0f;
			Check(Math.Abs(at.y - 0.4f) < 0.05f, scope $"crate {pass}: stays on the floor ({at.y})");
			Check(character.position.x + 0.3f < at.x - 0.4f + 0.02f && Math.Abs(character.position.y - Stand) < 0.01f,
				scope $"crate {pass}: character stays behind it ({character.position.x} / {at.x})");
		}
		Check(travel[0] > 2.0f && travel[1] > 0.1f && travel[1] < travel[0], scope $"crate: heavier moves less ({travel[0]}, {travel[1]})");
	}

	private static void Seams(int subSteps)
	{
		PhysicsWorld world = NewWorld(subSteps: subSteps);
		defer delete world;
		for (int i = -1; i < 9; i++)
			Block(world, i, i + 1, -1, 0);
		CharacterController2D character = At(0.5f, Stand);
		float fall = 0;
		float peakHeightError = 0;
		float peakRunError = 0;
		bool supported = true;
		for (int tick = 0; tick < 150; tick++)
		{
			float before = character.position.x;
			Tick(world, ref character, ref fall, 3);
			float heightError = Math.Abs(character.position.y - Stand);
			float runError = Math.Abs(character.position.x - before - 3 * Dt);
			supported &= character.grounded && !character.onWall && heightError < 0.005f && runError < 0.001f;
			peakHeightError = Math.Max(peakHeightError, heightError);
			peakRunError = Math.Max(peakRunError, runError);
		}
		float travel = character.position.x - 0.5f;
		Console.WriteLine(scope $"  tile seams travel={travel:0.000000} m peak height error={peakHeightError:0.000000} m peak tick travel error={peakRunError:0.000000} m");
		Check(supported && Math.Abs(travel - 7.5f) < 0.01f, "character crosses seven floor seams at full speed with continuous support");
	}

	private static void Corners(int subSteps = 1)
	{
		{
			// Floor meets wall under a low overhang.
			PhysicsWorld world = NewWorld(subSteps: subSteps);
			defer delete world;
			Block(world, -10, 10, -1, 0);
			Block(world, 2, 3, 0, 4);
			Block(world, 0, 2, 1.63f, 3);
			CharacterController2D character = At(0.5f, Stand);
			Run(world, ref character, 3, 60);
			Check(character.grounded && character.onWall && Math.Abs(character.position.x - 1.69f) < 0.005f, scope $"corner: against the wall ({character.position.x})");
			float jitter = Jitter(world, ref character, 3, 120);
			Console.WriteLine(scope $"  corner x={character.position.x:0.000000} m peak jitter={jitter:0.000000} m");
			Check(jitter < 0.0001f, "corner: no jitter pushing into it");
		}
		{
			// A V of two steep faces.
			PhysicsWorld world = NewWorld(subSteps: subSteps);
			defer delete world;
			Rigidbody body = world.AddBody(.Zero, 1.0f, true);
			body.AddSegmentShape(.(0, 0), .(2, 4));
			body.AddSegmentShape(.(-2, 4), .(0, 0));
			CharacterController2D character = At(0.2f, 4);
			Run(world, ref character, 0, 120);
			Vector2D rest = character.position;
			float jitter = Jitter(world, ref character, 0, 120);
			Check(jitter < 0.001f && (character.position - rest).Length < 0.002f && character.position.y > 0.8f,
				scope $"wedge: settles ({character.position.x}, {character.position.y}, {jitter})");
		}
		{
			// Chain terrain: the floor link must not hide the wall link of the same collider.
			PhysicsWorld world = NewWorld(subSteps: subSteps);
			defer delete world;
			Rigidbody body = world.AddBody(.Zero, 1.0f, true);
			Vector2D[3] points = .(.(-5, 0), .(3, 0), .(3, 3));
			body.AddChainShape(.(&points[0], 3));
			CharacterController2D character = At(0, Stand);
			Run(world, ref character, 3, 120);
			Check(character.grounded && character.position.x < 2.7f && character.position.x > 2.6f, scope $"chain corner: stops ({character.position.x}, {character.position.y})");
			Check(Jitter(world, ref character, 3, 60) < 0.0001f, "chain corner: no jitter");
		}
	}

	private static void Course(PhysicsWorld world, out BodyId platform)
	{
		Block(world, -10, 6, -1, 0);
		Block(world, 2, 3, 0, 0.2f);
		Rigidbody moving = world.AddBody(.(7, -0.25f), 1.0f, true);
		moving.AddBoxShape(2.0f, 0.5f);
		world.SetMotion(moving.id, .Kinematic);
		platform = moving.id;
		Rigidbody crate = world.AddBody(.(4, 0.4f), 10.0f);
		crate.AddBoxShape(0.8f, 0.8f);
	}

	private static void Drive(PhysicsWorld world, BodyId platform, ref CharacterController2D character, ref float fall, int from, int ticks)
	{
		for (int i = from; i < from + ticks; i++)
		{
			world.SetKinematicTarget(platform, .(7 + Math.Sin(i * 0.02f), -0.25f), 0.0f);
			Tick(world, ref character, ref fall, i < 150 ? 2.5f : -1.0f);
		}
	}

	private static bool Same(CharacterController2D a, CharacterController2D b)
	{
		return a.position == b.position && a.grounded == b.grounded && a.onWall == b.onWall && a.onCeiling == b.onCeiling
			&& a.groundBody != 0 == (b.groundBody != 0) && a.groundNormal == b.groundNormal;
	}

	private static void Parity()
	{
		PhysicsWorld single = NewWorld();
		defer delete single;
		PhysicsWorld multi = NewWorld(4);
		defer delete multi;
		BodyId singlePlatform, multiPlatform;
		Course(single, out singlePlatform);
		Course(multi, out multiPlatform);

		CharacterController2D a = At(0, Stand);
		CharacterController2D b = a;
		float fallA = 0.0f;
		float fallB = 0.0f;
		bool same = true;
		for (int i < 240)
		{
			Drive(single, singlePlatform, ref a, ref fallA, i, 1);
			Drive(multi, multiPlatform, ref b, ref fallB, i, 1);
			same &= Same(a, b) && single.ComputeStateHash() == multi.ComputeStateHash();
		}
		Check(same, "parity: ST and MT match");

		single.SaveSnapshot();
		CharacterController2D saved = a;
		float savedFall = fallA;
		Drive(single, singlePlatform, ref a, ref fallA, 240, 90);
		CharacterController2D end = a;
		uint64 hash = single.ComputeStateHash();
		Check(single.RestoreSnapshot(), "parity: restores");
		a = saved;
		fallA = savedFall;
		Drive(single, singlePlatform, ref a, ref fallA, 240, 90);
		Check(Same(a, end) && a.groundBody == end.groundBody && single.ComputeStateHash() == hash, "parity: struct copy + snapshot replays");
	}
}
