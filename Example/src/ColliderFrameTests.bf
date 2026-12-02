using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Collision;
using Stampede2D.Colliders;

namespace Example;

// Headless checks for collider indices and collider-local frames.
// Run with `Example --test-collider-frame`.
public static class ColliderFrameTests
{
	private static int checks;
	private static int failures;
	private const float Angle = 0.6f;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestAABBAndMass();
		TestContactNormals();
		TestVacantIndices();
		TestSnapshotRoundTrip();
		TestZeroAngleHash();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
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

	private static void CheckNear(float actual, float expected, float tolerance, String message)
	{
		Check(Math.Abs(actual - expected) <= tolerance, scope $"{message} (got {actual}, expected {expected})");
	}

	private static PhysicsWorld NewWorld()
	{
		PhysicsWorld world = new .();
		world.useWorldBounds = false;
		world.gravity = .Zero;
		return world;
	}

	private static void TestAABBAndMass()
	{
		float c = Math.Cos(Angle);
		float s = Math.Sin(Angle);
		Vector2D centre = .(1.0f, 0.5f);

		// Box 2x1.
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			Rigidbody body = world.AddBody(.Zero, mass: 3.0f);
			world.AddCollider(body.id, .Box(2.0f, 1.0f), centre, .(), Angle);
			world.Step();
			AABB aabb = world.GetBodyAABB(body.id);
			float hx = 1.0f * c + 0.5f * s;
			float hy = 1.0f * s + 0.5f * c;
			CheckNear(aabb.min.x, centre.x - hx, 0.002f, "box aabb min x");
			CheckNear(aabb.max.y, centre.y + hy, 0.002f, "box aabb max y");
			CheckNear(body.inertia, 3.0f * (4.0f + 1.0f) / 12.0f + 3.0f * centre.LengthSquared, 0.001f, "rotated box inertia");
			CheckNear(body.centerOfMass.x, centre.x, 0.0001f, "rotated box centroid x");
		}

		// Capsule half-length 1, radius 0.25.
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			Rigidbody body = world.AddBody(.Zero, mass: 3.0f);
			world.AddCollider(body.id, .Capsule(1.0f, 0.25f), centre, .(), Angle);
			world.Step();
			AABB aabb = world.GetBodyAABB(body.id);
			CheckNear(aabb.max.x, centre.x + c + 0.25f, 0.002f, "capsule aabb max x");
			CheckNear(aabb.min.y, centre.y - s - 0.25f, 0.002f, "capsule aabb min y");
			CapsuleShape reference = CapsuleShape.FromCenterHalfLength(.Zero, 1.0f, 0.25f);
			CheckNear(body.inertia, reference.ComputeInertia(3.0f) + 3.0f * centre.LengthSquared, 0.001f, "rotated capsule inertia");
		}

		// Triangle (0,0),(2,0),(0,1) rotated about its authored origin.
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			Rigidbody body = world.AddBody(.Zero, mass: 2.0f);
			Vector2D[3] tri = .(.(0.0f, 0.0f), .(2.0f, 0.0f), .(0.0f, 1.0f));
			world.AddCollider(body.id, .Polygon(tri), centre, .(), Angle);
			world.Step();
			AABB aabb = world.GetBodyAABB(body.id);
			Vector2D p1 = centre + .(2.0f * c, 2.0f * s);
			Vector2D p2 = centre + .(-s, c);
			CheckNear(aabb.max.x, Math.Max(centre.x, Math.Max(p1.x, p2.x)), 0.002f, "polygon aabb max x");
			CheckNear(aabb.min.x, Math.Min(centre.x, Math.Min(p1.x, p2.x)), 0.002f, "polygon aabb min x");
			Vector2D local = .(2.0f / 3.0f, 1.0f / 3.0f);
			Vector2D worldCentroid = centre + .(local.x * c - local.y * s, local.x * s + local.y * c);
			CheckNear(body.centerOfMass.x, worldCentroid.x, 0.0001f, "rotated polygon centroid x");
			CheckNear(body.centerOfMass.y, worldCentroid.y, 0.0001f, "rotated polygon centroid y");
			// Triangle inertia about its centroid: m (a^2 + b^2) / 18 for legs a, b.
			float expected = 2.0f * (4.0f + 1.0f) / 18.0f + 2.0f * worldCentroid.LengthSquared;
			CheckNear(body.inertia, expected, 0.001f, "rotated polygon inertia");
		}
	}

	// A circle dropped onto a rotated collider along its local +Y/perpendicular
	// must see the rotated normal.
	private static void CheckNormal(ColliderDesc desc, float reach, String name)
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId ground = world.CreateEmptyBody(.Zero, isStatic: true);
		world.AddCollider(ground, desc, .Zero, .(), Angle);
		float c = Math.Cos(Angle);
		float s = Math.Sin(Angle);
		Vector2D n = .(-s, c);
		Rigidbody ball = world.AddBody(n * (reach + 0.5f - 0.02f), mass: 1.0f);
		ball.SetCircleShape(0.5f);
		world.Step();
		ContactManifold manifold;
		if (!world.TryGetContact(ball.id, ground, out manifold))
		{
			Check(false, scope $"{name} contact exists");
			return;
		}
		float d = Math.Abs(manifold.normal.x * n.x + manifold.normal.y * n.y);
		Check(d > 0.999f, scope $"{name} contact normal follows local rotation (dot {d})");
	}

	private static void TestContactNormals()
	{
		CheckNormal(.Box(4.0f, 1.0f), 0.5f, "box");
		CheckNormal(.Capsule(2.0f, 0.25f), 0.25f, "capsule");
		Vector2D[4] square = .(.(-2.0f, -0.5f), .(2.0f, -0.5f), .(2.0f, 0.5f), .(-2.0f, 0.5f));
		CheckNormal(.Polygon(square), 0.5f, "polygon");
	}

	private static void TestVacantIndices()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId body = world.CreateEmptyBody(.Zero);
		Check(!world.GetColliderShape(body, 0).IsValid, "empty body has no collider 0");
		ShapeId a = world.AddCollider(body, .Circle(0.5f), .Zero, .(), 0.0f);
		ShapeId b = world.AddCollider(body, .Box(1.0f, 1.0f), .(2.0f, 0.0f), .(), 0.3f);
		ShapeId cc = world.AddCollider(body, .Capsule(0.5f, 0.2f), .(-2.0f, 0.0f), .(), 0.0f);
		Check(world.GetColliderShape(body, 0) == a && world.GetColliderShape(body, 1) == b && world.GetColliderShape(body, 2) == cc, "indices 0,1,2 in creation order");
		world.RemoveShape(b);
		world.Step();
		Check(!world.GetColliderShape(body, 1).IsValid, "removed index 1 is vacant");
		Check(world.GetColliderShape(body, 2) == cc, "index 2 not renumbered");
		ShapeId d = world.AddCollider(body, .Circle(0.2f), .(0.0f, 3.0f), .(), 0.0f);
		Check(!world.GetColliderShape(body, 1).IsValid && world.GetColliderShape(body, 3) == d, "new collider takes index 3, vacancy stays");
		Check(!world.GetColliderShape(body, 9).IsValid && !world.GetColliderShape(body, -1).IsValid, "out-of-range index invalid");
	}

	private static void TestSnapshotRoundTrip()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId body = world.CreateEmptyBody(.Zero);
		ShapeId a = world.AddCollider(body, .Circle(0.5f), .Zero, .(), 0.0f);
		ShapeId b = world.AddCollider(body, .Box(1.0f, 1.0f), .(2.0f, 0.0f), .(), 0.3f);
		world.RemoveShape(a);
		world.Step();
		uint64 hash = world.ComputeStateHash();
		world.SaveSnapshot();
		world.AddCollider(body, .Circle(0.1f), .(5.0f, 0.0f), .(), 0.0f);
		Check(world.RestoreSnapshot(), "snapshot restores");
		Check(world.ComputeStateHash() == hash, "state hash matches after restore");
		Check(!world.GetColliderShape(body, 0).IsValid && world.GetColliderShape(body, 1) == b && !world.GetColliderShape(body, 2).IsValid, "indices survive restore");
		ShapeId e = world.AddCollider(body, .Circle(0.1f), .(5.0f, 0.0f), .(), 0.0f);
		Check(world.GetColliderShape(body, 2) == e, "next index continues after restore");
	}

	private static void TestZeroAngleHash()
	{
		PhysicsWorld legacy = NewWorld();
		PhysicsWorld framed = NewWorld();
		defer delete legacy;
		defer delete framed;
		Rigidbody lb = legacy.AddBody(.(0.0f, 1.0f), mass: 2.0f);
		lb.AddBoxShape(2.0f, 1.0f, offset: .(0.5f, 0.0f));
		lb.AddCircleShape(0.4f, offset: .(-1.0f, 0.0f));
		BodyId fb = framed.CreateEmptyBody(.(0.0f, 1.0f), mass: 2.0f);
		framed.AddCollider(fb, .Box(2.0f, 1.0f), .(0.5f, 0.0f), .(), 0.0f);
		ColliderSettings circleSettings = .();
		circleSettings.restitution = 0.6f; // matches AddCircleShape's default
		framed.AddCollider(fb, .Circle(0.4f), .(-1.0f, 0.0f), circleSettings, 0.0f);
		for (int i = 0; i < 30; i++)
		{
			legacy.Step();
			framed.Step();
		}
		Check(legacy.ComputeStateHash() == framed.ComputeStateHash(), "zero angle gives hashes identical to legacy shapes");
	}
}
