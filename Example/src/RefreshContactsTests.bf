using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;
using Stampede2D.Joints;

namespace Example;

// Headless checks for query preparation, contact refresh, peers and teleports.
// Run with `Example --test-refresh-contacts`.
public static class RefreshContactsTests
{
	private const float Dt = 1.0f / 60.0f;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestFollower(0, .SAP);
		TestFollower(4, .Tree);
		TestPeers();
		TestTeleport();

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

	private static Rigidbody AddCircle(PhysicsWorld world, Vector2D position, bool isStatic = false)
	{
		Rigidbody body = world.AddBody(position, isStatic: isStatic);
		body.AddCircleShape(0.5f);
		return body;
	}

	private static int PeerCount(PhysicsWorld world, Rigidbody body) => world.ProbeBodyContacts(world.GetBodyToken(body.id), .());

	private static void TestFollower(int32 workers, BroadphaseKind broadphaseKind)
	{
		PhysicsWorld world = NewWorld(workers);
		defer delete world;
		world.broadphaseKind = broadphaseKind;

		Rigidbody follower = AddCircle(world, .(0.0f, 0.0f));
		world.SetMotion(follower.id, .Kinematic);
		Rigidbody crate = AddCircle(world, .(3.0f, 0.0f));
		Rigidbody trigger = AddCircle(world, .(-3.0f, 0.0f));
		world.SetBodySensor(trigger.id, true);

		Check(!world.RefreshContacts(), "false before the first step");
		world.Step(Dt);
		Check(world.RefreshContacts(), "true after a step");
		Check(world.GetContactEventCount() == 0 && PeerCount(world, follower) == 0, "apart: no contacts");

		world.SetPosition(follower.id, .(2.2f, 0.0f));
		Vector2D followerPosition = follower.position;
		Vector2D cratePosition = crate.position;
		uint64 hash = world.ComputeBodyStateHash();
		Check(world.RefreshContacts(), "refresh after move");
		Check(world.GetContactEventCount() == 1 && PeerCount(world, follower) == 1 && PeerCount(world, crate) == 1, "new contact");
		Check(follower.position == followerPosition && crate.position == cratePosition
			&& follower.velocity == .Zero && crate.velocity == .Zero && world.ComputeBodyStateHash() == hash,
			"refresh changes no body state");
		world.RefreshContacts();
		Check(world.GetContactEventCount() == 1 && world.GetSensorEventCount() == 0, "idempotent");

		world.SetPosition(follower.id, .(-2.2f, 0.0f));
		world.RefreshContacts();
		Check(PeerCount(world, follower) == 0 && PeerCount(world, crate) == 0, "ended contact leaves peers");
		Check(world.GetSensorEventCount() == 1 && world.GetContactEventCount() == 1, "sensor event appended, stream kept");

		AddCircle(world, .(10.0f, 0.0f));
		Check(!world.RefreshContacts(), "false while a new body is pending");
		world.PrepareQueries();
		Check(world.GetSensorEventCount() == 1, "PrepareQueries keeps events");
		world.Step(Dt);
		Check(world.RefreshContacts(), "true again after the step");

		// A query must see a pose set since the last one.
		RayHit hit = default;
		world.Raycast(.(20.0f, 5.0f), .(0.0f, -1.0f), 20.0f, ref hit);
		world.SetPosition(crate.id, .(20.0f, 0.0f));
		Check(world.Raycast(.(20.0f, 5.0f), .(0.0f, -1.0f), 20.0f, ref hit) == 1, "ray sees a moved body");
	}

	private static void TestPeers()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		Rigidbody hub = world.AddBody(.(0.0f, 0.0f));
		hub.AddBoxShape(4.0f, 1.0f);
		Rigidbody doomed = AddCircle(world, .(50.0f, 0.0f));
		Rigidbody first = AddCircle(world, .(1.5f, 0.6f));
		world.DestroyBody(doomed.id);
		// Reuses the lower slot, so token order differs from slot order.
		Rigidbody second = AddCircle(world, .(-1.5f, 0.6f));
		Rigidbody sensor = AddCircle(world, .(0.0f, 0.6f));
		world.SetBodySensor(sensor.id, true);
		// Two chain segments under the hub: two manifolds, one peer.
		Vector2D[3] ground = .(.(-3.0f, -0.4f), .(0.0f, -0.4f), .(3.0f, -0.4f));
		Rigidbody chain = world.AddBody(.(0.0f, 0.0f), isStatic: true);
		chain.AddChainShape(.(&ground[0], 3));

		var manifolds = scope System.Collections.List<ContactManifold>();
		Check(world.TryGetContacts(hub.id, chain.id, manifolds) > 1, "chain yields several manifolds");

		uint32 token = world.GetBodyToken(hub.id);
		uint32[8] peers = default;
		int count = world.ProbeBodyContacts(token, .(&peers[0], 8));
		Check(count == 3, scope $"three solid peers ({count})");
		Check(peers[0] == world.GetBodyToken(first.id) && peers[1] == world.GetBodyToken(second.id)
			&& peers[2] == world.GetBodyToken(chain.id), "ascending token order");

		uint32[2] small = .(0, 7);
		Check(world.ProbeBodyContacts(token, .(&small[0], 1)) == 3 && small[0] == peers[0] && small[1] == 7, "truncation");

		PhysicsWorld other = NewWorld();
		defer delete other;
		uint32 foreign = other.GetBodyToken(AddCircle(other, .Zero).id);
		Check(world.ProbeBodyContacts(foreign, .()) == -1 && world.ProbeBodyContacts(0, .()) == -1, "foreign token");
		world.DestroyBody(hub.id);
		Check(world.ProbeBodyContacts(token, .()) == -1, "stale token");
	}

	private static void TestTeleport()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		world.gravity = .(0.0f, -10.0f);

		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), isStatic: true);
		floor.AddBoxShape(10.0f, 1.0f, 0.0f);
		Rigidbody crate = world.AddBody(.(0.0f, 0.5f));
		crate.AddBoxShape(1.0f, 1.0f, 0.0f);
		for (int tick = 0; tick < 600; tick++)
			world.Step(Dt);
		Check(world.IsBodySleeping(crate.id), "crate asleep");
		Check(PeerCount(world, crate) == 1, "sleeping body still has its peer");

		world.SetPose(floor.id, .(100.0f, -0.5f), 0.0f);
		Check(!world.IsBodySleeping(crate.id), "teleporting the support wakes the crate");
		Check(world.GetManifoldCacheCount() == 0, "cached impulses dropped");
		Check(floor.position == Vector2D(100.0f, -0.5f) && PeerCount(world, crate) == 0, "pose applied");

		Rigidbody a = AddCircle(world, .(0.0f, 20.0f));
		Rigidbody b = AddCircle(world, .(2.0f, 20.0f));
		JointId joint = world.AddRevoluteJoint(a.id, b.id, .(1.0f, 20.0f));
		world.SetPose(a.id, .(30.0f, 20.0f), 1.5707963f);
		Vector2D anchorA;
		Vector2D anchorB;
		Check(world.TryGetJointWorldAnchors(joint, out anchorA, out anchorB)
			&& (anchorA - Vector2D(30.0f, 21.0f)).LengthSquared < 0.0001f
			&& (anchorB - Vector2D(1.0f, 20.0f)).LengthSquared < 0.0001f, "joint anchors stay body-local");

		world.SetMotion(a.id, .Kinematic);
		world.SetKinematicTarget(a.id, .(31.0f, 20.0f), 0.0f);
		world.SetPose(a.id, .(40.0f, 20.0f), 0.0f);
		world.Step(Dt);
		Check(a.position == Vector2D(40.0f, 20.0f), "old target does not drag a teleported body back");
	}
}
