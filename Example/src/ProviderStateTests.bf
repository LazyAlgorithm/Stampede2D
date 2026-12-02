using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Example;

// Headless checks for the byte-span provider state. Run with
// `Example --test-provider-state`.
public static class ProviderStateTests
{
	private const int Ticks = 120;
	private static int checks;
	private static int failures;

	private struct Scene
	{
		public BodyId ball;
		public BodyId sensor;
		public ShapeId ledge;
		public ShapeId crate;
		public JointId hinge;
	}

	public static int Run()
	{
		checks = 0;
		failures = 0;

		RoundTrip();
		Rejection();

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

	private static Scene Build(PhysicsWorld world)
	{
		Scene scene = .();
		world.gravity = .(0.5f, -6.0f);
		world.fixedDeltaTime = 1.0f / 90.0f;
		SolverSettings settings = world.solverSettings;
		settings.subSteps = 2;
		settings.velocityIterations = 6;
		world.SetSolverSettings(settings);

		Rigidbody ground = world.AddBody(.(0.0f, -1.0f), isStatic: true);
		scene.ledge = ground.AddBoxShape(20.0f, 1.0f, restitution: 0.1f, friction: 0.7f);
		world.SetShapeOneWay(scene.ledge, .(0.0f, 1.0f));
		world.SetShapeSurfaceVelocity(scene.ledge, 0.75f);

		for (int i < 4)
		{
			Rigidbody crate = world.AddBody(.(-2.0f, 0.1f + i * 1.01f), computeMassFromDensity: true);
			scene.crate = crate.AddBoxShape(1.0f, 1.0f, density: 2.5f);
			world.SetShapeFrictionCombine(scene.crate, .Maximum);
		}

		Rigidbody ball = world.AddBody(.(2.0f, 3.0f));
		ball.AddCircleShape(0.4f);
		scene.ball = ball.id;

		Rigidbody sensor = world.AddBody(.(2.0f, 3.0f), isStatic: true);
		world.SetShapeSensor(sensor.AddCircleShape(1.0f), true);
		scene.sensor = sensor.id;

		Rigidbody arm = world.AddBody(.(6.0f, 4.0f));
		arm.AddBoxShape(1.0f, 0.2f);
		Rigidbody anchor = world.AddBody(.(5.0f, 4.0f), isStatic: true);
		anchor.AddCircleShape(0.1f);
		scene.hinge = world.CreateHingeJoint(anchor.id, arm.id, .Zero, .(-1.0f, 0.0f));

		for (int i < 20)
			world.Step();
		return scene;
	}

	private static void Run(PhysicsWorld world, List<uint64> hashes)
	{
		hashes.Clear();
		for (int i < Ticks)
		{
			world.Step();
			hashes.Add(world.ComputeStateHash());
		}
	}

	private static bool Same(List<uint64> a, List<uint64> b)
	{
		for (int i < a.Count)
			if (a[i] != b[i])
				return false;
		return a.Count == b.Count;
	}

	private static void RoundTrip()
	{
		PhysicsWorld world = scope .(0);
		Scene scene = Build(world);
		Check(world.Capabilities.HasFlag(.DeterministicStep) && world.Capabilities.HasFlag(.ExactState)
			&& world.Capabilities.HasFlag(.FixedIds), "capabilities");

		int size = world.StateSize;
		Check(size > 0 && size < 64 * 1024, scope $"size within bounds: {size}");
		uint8[] state = scope uint8[size + 8];
		state[size - 1] = 0xAB;
		Check(world.SaveState(.(state, 0, size - 1)) == -1 && state[0] == 0 && state[size - 1] == 0xAB, "short output refused and untouched");
		Check(world.SaveState(state) == size, "writes exactly StateSize");
		Span<uint8> saved = .(state, 0, size);

		uint64 hash = world.ComputeStateHash();
		uint64 tick = world.TickCount;
		uint32 bodyToken = world.GetBodyToken(scene.ball);
		uint32 colliderToken = world.GetColliderToken(scene.crate);
		uint32 jointToken = world.GetJointToken(scene.hinge);
		uint32 sensorToken = world.GetBodyToken(scene.sensor);
		Check(world.PairTouching(bodyToken, sensorToken, true), "sensor pair carried before save");

		List<uint64> expected = scope .();
		Run(world, expected);

		// A fresh world with default settings receives everything.
		PhysicsWorld other = scope .(0);
		Check(other.RestoreState(saved), "restore into a fresh world");
		Check(other.ComputeStateHash() == hash && other.TickCount == tick, "hash and tick");
		Check(other.gravity.x == 0.5f && other.gravity.y == -6.0f && other.fixedDeltaTime == 1.0f / 90.0f, "gravity and timestep");
		Check(other.solverSettings.subSteps == 2 && other.solverSettings.velocityIterations == 6, "solver settings");
		float density;
		Check(other.TryGetShapeDensity(scene.crate, out density) && density == 2.5f, "density");
		Vector2D direction;
		float arcCos;
		Check(other.TryGetShapeOneWay(scene.ledge, out direction, out arcCos) && direction.y == 1.0f, "one-way");
		Check(other.GetBodyToken(scene.ball) == bodyToken && other.GetColliderToken(scene.crate) == colliderToken
			&& other.GetJointToken(scene.hinge) == jointToken, "tokens");
		Check(other.PairTouching(bodyToken, sensorToken, true), "pair state");
		uint8[] again = scope uint8[size];
		Check(other.SaveState(again) == size && Internal.MemCmp(&again[0], &state[0], size) == 0, "re-save is byte identical");

		List<uint64> actual = scope .();
		Run(other, actual);
		Check(Same(actual, expected), "fresh world resimulates with identical hashes");

		// Warm-up above reserved everything; further rollbacks must not grow buffers.
		Check(world.RestoreState(saved) && world.ComputeStateHash() == hash, "restore into the source world");
		Run(world, actual);
		Check(Same(actual, expected), "source world resimulates with identical hashes");
		world.ReserveState(size * 2);
		int capacity = world.GetReusableBufferCapacity();
		for (int i < 3)
		{
			world.RestoreState(saved);
			Run(world, actual);
			world.SaveState(again);
		}
		Check(world.GetReusableBufferCapacity() == capacity, "no buffer growth after reserve");

		// Tokens are never reused, even for objects spawned after a restore.
		Rigidbody late = world.AddBody(.(0.0f, 10.0f));
		Check(world.GetBodyToken(late.id) > jointToken, "new token is fresh");

		// A state from a process that is further ahead moves the counter forward only.
		uint32 ahead = TokenSource.Last + 1000;
		TokenSource.AdvanceTo(ahead);
		TokenSource.AdvanceTo(1);
		Check(TokenSource.Next() == ahead + 1, "token counter advances and never rewinds");
	}

	private static void Rejection()
	{
		PhysicsWorld world = scope .(0);
		Build(world);
		int size = world.StateSize;
		uint8[] state = scope uint8[size + 1];
		world.SaveState(state);
		for (int i < 10)
			world.Step();
		uint64 hash = world.ComputeStateHash();

		bool Rejected(Span<uint8> data) => !world.RestoreState(data) && world.ComputeStateHash() == hash
			&& world.gravity.y == -6.0f;

		Check(Rejected(.()), "empty");
		for (int length in int[](3, 19, 20, 103, size / 2, size - 1))
			Check(Rejected(.(state, 0, length)), scope $"truncated to {length}");
		Check(Rejected(.(state, 0, size + 1)), "trailing bytes");

		// magic, version, length, checksum, snapshot version, a body count, last byte
		for (int offset in int[](0, 4, 8, 12, 24, 39, size - 1))
		{
			state[offset] ^= 0x5A;
			Check(Rejected(.(state, 0, size)), scope $"corrupt byte {offset}");
			state[offset] ^= 0x5A;
		}
		Check(world.RestoreState(.(state, 0, size)) && world.ComputeStateHash() != hash, "intact state still loads");
	}
}
