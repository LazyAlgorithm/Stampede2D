using System;
using Stampede2D;
using Stampede2D.Bodies;

namespace Example;

// Headless checks for the sleep policy. Run with `Example --test-sleep-policy`.
public static class SleepPolicyTests
{
	private const float Dt = 1.0f / 60.0f;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestSettledPile();
		TestExplicitSleepWake();
		TestIslandPropagation();
		TestKinematicTouch();
		TestThresholds();
		TestSnapshot();
		TestSleepAfterLoad();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// A loaded world has not stepped, yet SleepBody must take the same island.
	private static void TestSleepAfterLoad()
	{
		PhysicsWorld host = NewWorld(true);
		defer delete host;
		BodyId floor = host.CreateBody(.(0, 0), 1.0f, true);
		host.AddBoxShape(floor, 20, 1);
		BodyId low = host.CreateBody(.(0, 1));
		host.AddBoxShape(low, 1, 1);
		BodyId high = host.CreateBody(.(0, 2));
		host.AddBoxShape(high, 1, 1);
		Steps(host, 5);

		uint8[] state = new uint8[host.StateSize];
		defer delete state;
		host.SaveState(state);
		PhysicsWorld joiner = NewWorld(true);
		defer delete joiner;
		Check(joiner.RestoreState(state), "state loads");

		host.SleepBody(low);
		joiner.SleepBody(low);
		Check(joiner.BodySleepOperation(high, 2), "sleep after load takes the touching body");
		Check(host.ComputeStateHash() == joiner.ComputeStateHash(), "sleep after load matches the host");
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

	private static Rigidbody AddBox(PhysicsWorld world, float x, float y)
	{
		Rigidbody body = world.AddBody(.(x, y), mass: 1.0f);
		body.AddBoxShape(1.0f, 1.0f);
		return body;
	}

	private static void TestSettledPile()
	{
		PhysicsWorld world = NewWorld(true);
		defer delete world;

		Rigidbody floor = world.AddBody(.(0.0f, 0.0f), isStatic: true);
		floor.AddBoxShape(20.0f, 1.0f);
		Rigidbody a = AddBox(world, 0.0f, 1.0f);
		Rigidbody b = AddBox(world, 0.0f, 2.0f);
		Rigidbody c = AddBox(world, 0.0f, 3.0f);
		b.SetAllowSleep(false);

		Steps(world, 240);
		Check(!b.IsSleeping, "allowSleep=false body never sleeps in a settled pile");
		Check(a.IsSleeping && c.IsSleeping, "no-sleep body does not keep touching neighbours awake");
		Check(!world.IsBodyAllowedToSleep(b.id) && world.IsBodyAllowedToSleep(a.id), "allowSleep readback");

		b.SetAllowSleep(true);
		Steps(world, 120);
		Check(a.IsSleeping && b.IsSleeping && c.IsSleeping, "pile sleeps once allowSleep is restored");

		// Disallowing sleep wakes a sleeping body immediately.
		a.SetAllowSleep(false);
		world.Step(Dt);
		Check(!a.IsSleeping, "disabling allowSleep wakes the body");
		Steps(world, 120);
		Check(!a.IsSleeping, "and it stays awake");
	}

	private static void TestExplicitSleepWake()
	{
		PhysicsWorld world = NewWorld(false);
		defer delete world;

		Rigidbody p = AddBox(world, 0.0f, 0.0f);
		Rigidbody q = AddBox(world, 20.0f, 0.0f);
		Rigidbody ground = world.AddBody(.(40.0f, 0.0f), isStatic: true);
		ground.AddBoxShape(1.0f, 1.0f);
		Rigidbody mover = AddBox(world, 0.0f, 20.0f);
		mover.motion = .Kinematic;

		Check(world.BodySleepOperation(p.id, 2) == false, "query: awake");
		Check(world.BodySleepOperation(p.id, 0), "operation 0 accepts a valid handle");
		world.Step(Dt);
		Check(p.IsSleeping && !q.IsSleeping, "explicit sleep affects only the target island");
		Check(world.BodySleepOperation(p.id, 2), "query: asleep");
		Vector2D before = p.position;
		world.Step(Dt);
		Check(p.IsSleeping, "sleeping body stays asleep");

		// SetAllowSleep with the same value is a no-op and does not wake.
		p.SetAllowSleep(true);
		world.Step(Dt);
		Check(p.IsSleeping, "same-value SetAllowSleep does not wake");
		p.SetSleepThresholds(0.0f, 0.0f, 0.0f);
		world.Step(Dt);
		Check(p.IsSleeping, "threshold change does not wake");

		Check(world.BodySleepOperation(p.id, 1), "operation 1 accepts a valid handle");
		world.Step(Dt);
		Check(!p.IsSleeping, "explicit wake");
		Check(p.position.x == before.x && p.position.y == before.y, "wake does not move the body");

		// Sleeping an already sleeping body, waking an awake one: no state change.
		world.SleepBody(q.id);
		world.Step(Dt);
		world.SleepBody(q.id);
		world.Step(Dt);
		Check(q.IsSleeping, "double sleep is idempotent");
		world.WakeBody(p.id);
		world.Step(Dt);
		Check(!p.IsSleeping, "waking an awake body is a no-op");

		// Static/kinematic handles: wake succeeds, they never report sleeping.
		Check(world.WakeBody(ground.id), "wake is true for a static handle");
		Check(world.WakeBody(mover.id), "wake is true for a kinematic handle");
		world.SleepBody(ground.id);
		world.SleepBody(mover.id);
		world.Step(Dt);
		Check(!ground.IsSleeping && !mover.IsSleeping, "static/kinematic never sleep");
		Check(world.BodySleepOperation(ground.id, 2) == false, "query on static is false");

		// Invalid handle / operation.
		BodyId stale = p.id;
		world.DestroyBody(stale);
		world.Step(Dt);
		Check(!world.WakeBody(stale) && !world.SleepBody(stale), "stale handle rejected");
		Check(!world.BodySleepOperation(q.id, 7), "unknown operation rejected");

		// allowSleep=false refuses explicit sleep.
		q.SetAllowSleep(false);
		world.Step(Dt);
		Check(!q.IsSleeping, "q woken by allowSleep=false");
		world.SleepBody(q.id);
		world.Step(Dt);
		Check(!q.IsSleeping, "explicit sleep refused on a no-sleep body");
	}

	private static void TestIslandPropagation()
	{
		PhysicsWorld world = NewWorld(false);
		defer delete world;

		Rigidbody a = AddBox(world, 0.0f, 0.0f);
		Rigidbody b = AddBox(world, 0.98f, 0.0f);
		Rigidbody c = AddBox(world, 1.96f, 0.0f);
		Rigidbody far = AddBox(world, 30.0f, 0.0f);
		Rigidbody d = AddBox(world, -0.98f, 0.0f);
		d.SetAllowSleep(false);

		Steps(world, 3);
		a.Sleep();
		world.Step(Dt);
		Check(a.IsSleeping && b.IsSleeping && c.IsSleeping, "explicit sleep takes the whole contact island");
		Check(!far.IsSleeping, "unconnected body stays awake");
		Check(!d.IsSleeping, "no-sleep neighbour is not pulled into the island");
	}

	private static void TestKinematicTouch()
	{
		PhysicsWorld world = NewWorld(false);
		defer delete world;

		Rigidbody s = AddBox(world, 0.0f, 0.0f);
		Rigidbody k = AddBox(world, 0.98f, 0.0f);
		k.motion = .Kinematic;
		Steps(world, 2);
		s.Sleep();
		Steps(world, 10);
		Check(s.IsSleeping, "stationary kinematic touch does not wake");

		k.velocity = .(-1.0f, 0.0f);
		Steps(world, 5);
		Check(!s.IsSleeping, "moving kinematic wakes a sleeping body it touches");
		Check(!k.IsSleeping, "kinematic never sleeps");
	}

	private static void TestThresholds()
	{
		PhysicsWorld world = NewWorld(false);
		defer delete world;

		Rigidbody slow = AddBox(world, 0.0f, 0.0f);
		slow.velocity = .(0.2f, 0.0f);
		Rigidbody control = AddBox(world, 0.0f, 10.0f);
		control.velocity = .(0.2f, 0.0f);
		slow.SetSleepThresholds(0.5f, 0.0f, 0.0f);
		Steps(world, 60);
		Check(slow.IsSleeping, "raised linear threshold lets a slow body sleep");
		Check(!control.IsSleeping, "default threshold keeps it awake");

		Rigidbody quick = AddBox(world, 0.0f, 20.0f);
		Rigidbody normal = AddBox(world, 0.0f, 30.0f);
		quick.SetSleepThresholds(0.0f, 0.0f, 0.1f);
		Steps(world, 15);
		Check(quick.IsSleeping, "short sleep time sleeps early");
		Check(!normal.IsSleeping, "default sleep time not yet reached");
		Steps(world, 30);
		Check(normal.IsSleeping, "default body sleeps later");
	}

	private static void TestSnapshot()
	{
		PhysicsWorld world = NewWorld(false);
		defer delete world;

		Rigidbody a = AddBox(world, 0.0f, 0.0f);
		Rigidbody b = AddBox(world, 10.0f, 0.0f);
		Rigidbody c = AddBox(world, 20.0f, 0.0f);
		world.Step(Dt);
		uint64 plain = world.ComputeStateHash();
		a.SetAllowSleep(false);
		b.SetSleepThresholds(0.3f, 0.4f, 0.2f);
		c.Sleep();
		world.Step(Dt);
		Check(world.ComputeStateHash() != plain, "policy participates in the state hash");
		world.SaveSnapshot();
		uint64 saved = world.ComputeStateHash();

		a.SetAllowSleep(true);
		b.SetSleepThresholds(0.0f, 0.0f, 0.0f);
		c.Wake();
		Steps(world, 3);

		Check(world.RestoreSnapshot(), "restore succeeds");
		Check(world.ComputeStateHash() == saved, "hash restored");
		BodyExtras extra;
		Check(world.TryGetBodyExtras(a.id, out extra) && extra.disallowSleep, "allowSleep restored");
		Check(world.TryGetBodyExtras(b.id, out extra) && extra.sleepLinearSpeed == 0.3f && extra.sleepAngularSpeed == 0.4f && extra.sleepTime == 0.2f, "thresholds restored");
		Check(c.IsSleeping && !a.IsSleeping, "sleep state restored");
	}
}
