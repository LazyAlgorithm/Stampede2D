using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;

namespace Example;

// Headless checks for Raycast/RaycastAll. Run with `Example --test-raycast`.
public static class RaycastTests
{
	private const float Dt = 1.0f / 60.0f;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestShapes();
		TestSegmentsAndChains();
		TestThinWallsAndRotation();
		TestFilters();
		TestSortingAndTies();
		TestInvalid();
		TestFreshness();
		TestParity();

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

	private static PhysicsWorld NewWorld(int32 workers = 0)
	{
		PhysicsWorld world = new .(workers);
		world.useWorldBounds = false;
		world.gravity = .Zero;
		return world;
	}

	private static Rigidbody Static(PhysicsWorld world, Vector2D position)
	{
		return world.AddBody(position, isStatic: true);
	}

	private static bool Near(float a, float b)
	{
		return Math.Abs(a - b) < 0.001f;
	}

	// Casts and compares the closest hit's distance and normal.
	private static void Expect(PhysicsWorld world, Vector2D origin, Vector2D direction, float distance, Vector2D normal, String name)
	{
		RayHit hit = .();
		int result = world.Raycast(origin, direction, 100.0f, ref hit);
		Check(result == 1 && Near(hit.distance, distance)
			&& Near(hit.normal.x, normal.x) && Near(hit.normal.y, normal.y)
			&& Near(hit.point.x, origin.x + direction.Normalized.x * distance)
			&& Near(hit.point.y, origin.y + direction.Normalized.y * distance),
			scope $"{name}: result {result} distance {hit.distance} normal ({hit.normal.x}, {hit.normal.y})");
	}

	private static void ExpectMiss(PhysicsWorld world, Vector2D origin, Vector2D direction, float distance, String name)
	{
		RayHit hit = .();
		hit.bodyToken = 77;
		int result = world.Raycast(origin, direction, distance, ref hit);
		Check(result == 0 && hit.bodyToken == 77, scope $"{name}: result {result}");
	}

	private static void TestShapes()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		Static(world, .(10.0f, 0.0f)).AddCircleShape(1.0f);
		Static(world, .(10.0f, 10.0f)).AddBoxShape(2.0f, 2.0f);
		Static(world, .(10.0f, 20.0f)).AddCapsuleShape(1.0f, 0.5f);
		Vector2D[4] square = .(.(-1.0f, -1.0f), .(1.0f, -1.0f), .(1.0f, 1.0f), .(-1.0f, 1.0f));
		world.AddPolygonShape(Static(world, .(10.0f, 30.0f)).id, Span<Vector2D>(&square[0], 4));
		PolygonShape rounded;
		PolygonShape.TryCreate(.(&square[0], 4), out rounded, 0.5f, 0.4f, 0.5f);
		world.AddPolygonShape(Static(world, .(10.0f, 40.0f)).id, rounded);

		Vector2D right = .(1.0f, 0.0f);
		Vector2D left = .(-1.0f, 0.0f);
		Expect(world, .(0.0f, 0.0f), right, 9.0f, left, "circle");
		Expect(world, .(0.0f, 10.0f), right, 9.0f, left, "box");
		Expect(world, .(0.0f, 20.0f), right, 8.5f, left, "capsule cap");
		Expect(world, .(10.0f, 25.0f), .(0.0f, -1.0f), 4.5f, .(0.0f, 1.0f), "capsule side");
		Expect(world, .(0.0f, 30.0f), right, 9.0f, left, "polygon");
		Expect(world, .(0.0f, 40.0f), right, 8.5f, left, "rounded polygon face");

		// Corner circle at (9, 41), radius 0.5: entry at x = 9 - sqrt(0.25 - 0.09).
		float cornerX = 9.0f - 0.4f;
		Expect(world, .(0.0f, 41.3f), right, cornerX, .(-0.8f, 0.6f), "rounded polygon corner");
		ExpectMiss(world, .(0.0f, 41.6f), right, 100.0f, "above rounded polygon");
		// Crosses the corner of the inflated bounds but misses the round corner.
		ExpectMiss(world, .(8.0f, 40.8f), .(1.0f, 1.0f), 5.0f, "rounded corner cut");

		Expect(world, .(10.2f, 0.0f), right, 0.0f, left, "inside circle");
		Expect(world, .(10.2f, 10.0f), right, 0.0f, left, "inside box");
		Expect(world, .(10.2f, 20.0f), right, 0.0f, left, "inside capsule");
		Expect(world, .(11.3f, 20.0f), right, 0.0f, left, "inside capsule cap");
		Expect(world, .(10.2f, 30.0f), right, 0.0f, left, "inside polygon");
		Expect(world, .(11.3f, 40.0f), right, 0.0f, left, "inside rounded skin");
		Expect(world, .(10.0f, 40.0f), right, 0.0f, left, "inside rounded core");

		RayHit hit = .();
		Check(world.Raycast(.(0.0f, 0.0f), right, 9.0f, ref hit) == 1, "hit exactly at max distance");
		ExpectMiss(world, .(0.0f, 0.0f), right, 8.9f, "short of the circle");
		ExpectMiss(world, .(0.0f, 0.0f), left, 100.0f, "circle behind the origin");
		Check(world.Raycast(.(10.0f, 0.0f), right, 0.0f, ref hit) == 1 && hit.distance == 0.0f, "zero distance inside");
		// Direction length does not scale distance.
		Check(world.Raycast(.(0.0f, 0.0f), .(1e30f, 0.0f), 100.0f, ref hit) == 1 && Near(hit.distance, 9.0f), "huge direction");
	}

	private static void TestSegmentsAndChains()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		// Left-to-right floors face up.
		Static(world, .(0.0f, 0.0f)).AddSegmentShape(.(-1.0f, 0.0f), .(1.0f, 0.0f));
		world.AddSegmentShape(Static(world, .(10.0f, 0.0f)).id, .(-1.0f, 0.0f), .(1.0f, 0.0f), isTwoSided: true);
		Vector2D[3] points = .(.(-2.0f, 0.0f), .(0.0f, 0.0f), .(2.0f, 0.0f));
		world.AddChainShape(Static(world, .(20.0f, 0.0f)).id, .(&points[0], 3));
		world.AddChainShape(Static(world, .(30.0f, 0.0f)).id, .(&points[0], 3), isTwoSided: true);

		Vector2D up = .(0.0f, 1.0f);
		Vector2D down = .(0.0f, -1.0f);
		Expect(world, .(0.0f, 5.0f), down, 5.0f, up, "segment front");
		ExpectMiss(world, .(0.0f, -5.0f), up, 100.0f, "segment back");
		Expect(world, .(10.0f, 5.0f), down, 5.0f, up, "two-sided segment front");
		Expect(world, .(10.0f, -5.0f), up, 5.0f, down, "two-sided segment back");
		Expect(world, .(21.0f, 5.0f), down, 5.0f, up, "chain front");
		ExpectMiss(world, .(21.0f, -5.0f), up, 100.0f, "chain back");
		Expect(world, .(31.0f, 5.0f), down, 5.0f, up, "two-sided chain front");
		Expect(world, .(31.0f, -5.0f), up, 5.0f, down, "two-sided chain back");
		Expect(world, .(30.0f, 5.0f), down, 5.0f, up, "chain seam");
		ExpectMiss(world, .(-5.0f, 0.0f), .(1.0f, 0.0f), 3.0f, "collinear segment");

		RayHit[4] hits = default;
		Check(world.RaycastAll(.(30.0f, 5.0f), down, 100.0f, .(&hits[0], 4)) == 1, "one hit per chain collider");
	}

	private static void TestThinWallsAndRotation()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		Static(world, .(50.0f, 0.0f)).AddBoxShape(0.001f, 10.0f);
		Expect(world, .(0.0f, 0.0f), .(1.0f, 0.0f), 49.9995f, .(-1.0f, 0.0f), "thin wall");
		Expect(world, .(100.0f, 0.0f), .(-1.0f, 0.0f), 49.9995f, .(1.0f, 0.0f), "thin wall reverse");

		Rigidbody turned = Static(world, .(0.0f, 20.0f));
		turned.AddBoxShape(4.0f, 1.0f, offset: .(1.0f, 0.0f));
		world.SetRotation(turned.id, Math.PI_f * 0.5f);
		world.Step(Dt);
		// Rotated 90 degrees: spans x in [-0.5, 0.5], y in [19, 23].
		Expect(world, .(-5.0f, 22.5f), .(1.0f, 0.0f), 4.5f, .(-1.0f, 0.0f), "rotated offset box");
	}

	private static void TestFilters()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		// Collides with nothing physically, yet the query mask still selects it.
		Rigidbody near = Static(world, .(5.0f, 0.0f));
		near.AddCircleShape(1.0f, filter: .(0x2, 0x0));
		Rigidbody zone = Static(world, .(10.0f, 0.0f));
		ShapeId zoneShape = zone.AddCircleShape(1.0f, filter: .(0x4, 0xFFFFFFFF));
		world.SetShapeSensor(zoneShape, true);
		Rigidbody far = Static(world, .(15.0f, 0.0f));
		far.AddCircleShape(1.0f);
		uint32 nearToken = world.GetBodyToken(near.id);
		uint32 zoneToken = world.GetBodyToken(zone.id);
		uint32 farToken = world.GetBodyToken(far.id);

		Vector2D right = .(1.0f, 0.0f);
		RayHit hit = .();
		Check(world.Raycast(.Zero, right, 100.0f, ref hit) == 1 && hit.bodyToken == nearToken && hit.colliderIndex == 0 && !hit.isSensor, "default hit");
		Check(world.Raycast(.Zero, right, 100.0f, ref hit, mask: 0x1) == 1 && hit.bodyToken == farToken, "mask by category");
		Check(world.Raycast(.Zero, right, 100.0f, ref hit, mask: 0x2) == 1 && hit.bodyToken == nearToken, "mask ignores pair mask");
		Check(world.Raycast(.Zero, right, 100.0f, ref hit, mask: 0) == 0, "empty mask");
		Check(world.Raycast(.Zero, right, 100.0f, ref hit, mask: 0x4) == 0, "sensors off by default");
		Check(world.Raycast(.Zero, right, 100.0f, ref hit, mask: 0x4, sensors: true) == 1 && hit.bodyToken == zoneToken && hit.isSensor, "sensor opt-in");
		Check(world.Raycast(.Zero, right, 100.0f, ref hit, exclude: nearToken) == 1 && hit.bodyToken == farToken, "exclude");
		Check(world.RaycastAll(.Zero, right, 100.0f, default, sensors: true, exclude: nearToken) == 2, "count with exclude and sensors");
	}

	private static void TestSortingAndTies()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		// Created far to near, plus two coincident bodies and a two-collider body.
		Rigidbody c = Static(world, .(15.0f, 0.0f));
		c.AddCircleShape(1.0f);
		Rigidbody a = Static(world, .(5.0f, 0.0f));
		a.AddCircleShape(1.0f);
		Rigidbody b = Static(world, .(5.0f, 0.0f));
		b.AddCircleShape(1.0f);
		b.AddCircleShape(1.0f);
		uint32 aToken = world.GetBodyToken(a.id);
		uint32 bToken = world.GetBodyToken(b.id);
		uint32 cToken = world.GetBodyToken(c.id);

		RayHit[8] hits = default;
		int total = world.RaycastAll(.Zero, .(1.0f, 0.0f), 100.0f, .(&hits[0], 8));
		Check(total == 4, scope $"all count {total}");
		Check(hits[0].bodyToken == aToken && hits[1].bodyToken == bToken && hits[2].bodyToken == bToken && hits[3].bodyToken == cToken, "sorted by distance then token");
		Check(hits[1].colliderIndex == 0 && hits[2].colliderIndex == 1, "then collider index");

		RayHit[3] small = default;
		small[2].bodyToken = 99;
		total = world.RaycastAll(.Zero, .(1.0f, 0.0f), 100.0f, .(&small[0], 2));
		Check(total == 4 && small[0].bodyToken == aToken && small[1].bodyToken == bToken && small[1].colliderIndex == 0, "truncated keeps nearest, returns total");
		Check(small[2].bodyToken == 99, "nothing written past the span");
		Check(world.RaycastAll(.Zero, .(1.0f, 0.0f), 100.0f, default) == 4, "empty span counts");

		// Same casts again allocate nothing in the tree or the candidate list.
		int capacity = world.BroadphaseQueries.GetBufferCapacity();
		for (int i = 0; i < 100; i++)
			world.RaycastAll(.Zero, .(1.0f, 0.0f), 100.0f, .(&hits[0], 8));
		Check(world.BroadphaseQueries.GetBufferCapacity() == capacity, "no buffer growth");
	}

	private static void TestInvalid()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		Static(world, .(5.0f, 0.0f)).AddCircleShape(1.0f);

		Vector2D right = .(1.0f, 0.0f);
		float nan = float.NaN;
		float inf = float.PositiveInfinity;
		(Vector2D, Vector2D, float)[6] bad = .(
			(.(nan, 0.0f), right, 10.0f),
			(.(0.0f, inf), right, 10.0f),
			(.Zero, .Zero, 10.0f),
			(.Zero, .(nan, 1.0f), 10.0f),
			(.Zero, right, -1.0f),
			(.Zero, right, nan));
		for (let input in bad)
		{
			RayHit[1] hits = default;
			hits[0].bodyToken = 42;
			RayHit hit = .();
			hit.bodyToken = 42;
			Check(world.RaycastAll(input.0, input.1, input.2, .(&hits[0], 1)) == -1 && hits[0].bodyToken == 42, "invalid RaycastAll");
			Check(world.Raycast(input.0, input.1, input.2, ref hit) == -1 && hit.bodyToken == 42, "invalid Raycast");
		}
	}

	// The tree must follow shapes added, removed, moved and restored between casts.
	private static void TestFreshness()
	{
		for (BroadphaseKind kind in BroadphaseKind[2](.SAP, .Tree))
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			world.broadphaseKind = kind;
			Vector2D right = .(1.0f, 0.0f);

			ExpectMiss(world, .Zero, right, 100.0f, "empty world");
			Rigidbody body = world.AddBody(.(5.0f, 0.0f), mass: 1.0f);
			ShapeId shape = body.AddCircleShape(1.0f);
			Expect(world, .Zero, right, 4.0f, -right, "added without a step");
			world.SaveSnapshot();

			world.SetVelocity(body.id, .(60.0f, 0.0f));
			for (int i = 0; i < 20; i++)
				world.Step(Dt);
			RayHit hit = .();
			Check(world.Raycast(.Zero, right, 100.0f, ref hit) == 1 && hit.distance > 20.0f, "follows a moving body");

			world.RestoreSnapshot();
			Expect(world, .Zero, right, 4.0f, -right, "after restore");

			world.RemoveShape(shape);
			world.Step(Dt);
			ExpectMiss(world, .Zero, right, 100.0f, "after removal");
		}
	}

	private static uint64 CastHash(int32 workers)
	{
		PhysicsWorld world = NewWorld(workers);
		defer delete world;
		world.gravity = .(0.0f, -10.0f);
		world.broadphaseKind = .Tree;

		Static(world, .(0.0f, -1.0f)).AddBoxShape(60.0f, 1.0f);
		for (int i = 0; i < 200; i++)
		{
			Rigidbody body = world.AddBody(.((i % 20) * 1.1f - 11.0f, (i / 20) * 1.1f + 0.5f), mass: 1.0f);
			if (i % 2 == 0)
				body.AddCircleShape(0.5f);
			else
				body.AddBoxShape(0.9f, 0.9f);
		}

		uint64 hash = 14695981039346656037UL;
		RayHit[16] hits = default;
		uint32 firstToken = 0;
		for (int tick = 0; tick < 120; tick++)
		{
			world.Step(Dt);
			for (int ray = 0; ray < 8; ray++)
			{
				int total = world.RaycastAll(.(-20.0f, ray * 1.3f), .(1.0f, 0.05f), 50.0f, .(&hits[0], 16));
				hash = (hash ^ (uint64)total) * 1099511628211UL;
				for (int i = 0; i < Math.Min(total, 16); i++)
				{
					// Tokens are process-global, so hash them relative to this world.
					if (firstToken == 0)
						firstToken = world.GetBodyToken(world.GetBodyIdAtSlot(0));
					var distance = hits[i].distance;
					hash = (hash ^ (uint64)(hits[i].bodyToken - firstToken)) * 1099511628211UL;
					hash = (hash ^ (uint64)*(uint32*)&distance) * 1099511628211UL;
				}
			}
		}
		return hash;
	}

	private static void TestParity()
	{
		uint64 single = CastHash(0);
		Check(single == CastHash(4), "ST/MT ray results identical");
	}
}
