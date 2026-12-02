using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;

namespace Example;

// Headless checks for shape casts, overlaps and distances. Run with `Example --test-shape-query`.
public static class ShapeQueryTests
{
	private const float Dt = 1.0f / 60.0f;
	private const float Pi = 3.14159265f;
	private static int checks;
	private static int failures;

	private static String[4] queryNames = .("circle", "box", "capsule", "polygon");
	private static String[6] targetNames = .("circle", "box", "capsule", "polygon", "segment", "chain");

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestPairings();
		TestRotatedConsistency();
		TestGrazing();
		TestRotatedAndRounded();
		TestDeepOverlaps();
		TestPointAndAABB();
		TestFilters();
		TestInvalid();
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

	private static bool Near(float a, float b, float tolerance = 0.002f) => Math.Abs(a - b) < tolerance;
	private static bool Near(Vector2D a, Vector2D b) => Near(a.x, b.x, 0.01f) && Near(a.y, b.y, 0.01f);

	private static PhysicsWorld NewWorld(int32 workers = 0)
	{
		PhysicsWorld world = new .(workers);
		world.useWorldBounds = false;
		world.gravity = .Zero;
		return world;
	}

	// All four reach 0.5 along +-x.
	private static ColliderDesc Query(int kind)
	{
		switch (kind)
		{
		case 0: return .Circle(0.5f);
		case 1: return .Box(1.0f, 1.0f);
		case 2: return .Capsule(0.3f, 0.2f);
		default:
			Vector2D[4] square = .(.(-0.5f, -0.5f), .(0.5f, -0.5f), .(0.5f, 0.5f), .(-0.5f, 0.5f));
			return .Polygon(.(&square[0], 4));
		}
	}

	private static ShapeId AddShape(Rigidbody body, int kind)
	{
		switch (kind)
		{
		case 0: return body.AddCircleShape(0.5f);
		case 1: return body.AddBoxShape(1.0f, 1.0f);
		case 2: return body.AddCapsuleShape(0.3f, 0.2f);
		case 3:
			Vector2D[4] square = .(.(-0.5f, -0.5f), .(0.5f, -0.5f), .(0.5f, 0.5f), .(-0.5f, 0.5f));
			return body.AddPolygonShape(Span<Vector2D>(&square[0], 4));
		// Front faces -x.
		case 4: return body.AddSegmentShape(.(0.0f, -2.0f), .(0.0f, 2.0f));
		default:
			// The seam sits off the cast line: cores touching exactly on a seam have no unique normal.
			Vector2D[3] links = .(.(0.0f, -2.0f), .(0.0f, 1.0f), .(0.0f, 2.0f));
			return body.AddChainShape(.(&links[0], 3));
		}
	}

	private static int Cast(PhysicsWorld world, ColliderDesc desc, Vector2D from, Vector2D direction, float distance, ref RayHit hit, float angle = 0.0f)
	{
		RayHit[1] hits = default;
		int total = world.QueryShape(desc, from, angle, direction, distance, .(&hits[0], 1));
		hit = hits[0];
		return total;
	}

	private static void TestPairings()
	{
		Vector2D right = .(1.0f, 0.0f);
		for (int target = 0; target < 6; target++)
		{
			for (int query = 0; query < 4; query++)
			{
				// Same scene at the origin and far away.
				for (float far in float[2](0.0f, 4096.0f))
				{
					PhysicsWorld world = NewWorld();
					defer delete world;
					String name = scope $"{queryNames[query]} vs {targetNames[target]} at {far}";
					Vector2D start = .(far, far);
					ShapeId shape = AddShape(world.AddBody(start + .(5.0f, 0.0f), isStatic: true), target);

					float face = target < 4 ? 4.5f : 5.0f;
					float toi = face - 0.5f;
					RayHit hit = .();
					Check(Cast(world, Query(query), start, right, 20.0f, ref hit) == 1 && Near(hit.distance, toi), scope $"cast toi {name}");
					Check(Near(hit.normal, -right) && Near(hit.point.x - far, face), scope $"cast normal/point {name}");
					Check(Cast(world, Query(query), start, right * 7.0f, toi - 0.01f, ref hit) == 0, scope $"short cast {name}");
					Check(Cast(world, Query(query), start, right, toi, ref hit) == 1, scope $"cast ending at contact {name}");
					Check(Cast(world, Query(query), start, -right, 20.0f, ref hit) == 0, scope $"cast away {name}");

					Check(Cast(world, Query(query), start + .(toi - 0.01f, 0.0f), .Zero, 0.0f, ref hit) == 0, scope $"overlap apart {name}");
					Check(Cast(world, Query(query), start + .(toi, 0.0f), .Zero, 0.0f, ref hit) == 1, scope $"overlap touching {name}");
					Check(Cast(world, Query(query), start + .(toi + 0.2f, 0.0f), .Zero, 0.0f, ref hit) == 1
						&& hit.distance == 0.0f && Near(hit.normal, -right), scope $"overlap penetrating {name}");

					Rigidbody probeBody = world.AddBody(start, isStatic: true);
					ShapeId probe = AddShape(probeBody, query);
					ShapeDistance result;
Check(world.Distance(probe, shape, out result) && Near(result.distance, toi)
						&& Near(result.normal, -right), scope $"distance {name}");
					Check(world.Distance(shape, probe, out result) && Near(result.distance, toi)
						&& Near(result.normal, right), scope $"distance swapped {name}");
					ShapeId deep = AddShape(world.AddBody(start + .(toi + 0.2f, 0.0f), isStatic: true), query);
					Check(world.Distance(deep, shape, out result) && Near(result.distance, -0.2f), scope $"penetration depth {name}");

					Vector2D closest;
					Check(world.ClosestPoint(shape, start, out closest) && Near(closest.x - far, face), scope $"closest point {name}");
				}
			}
		}
	}

	// Every pairing, rotated both ways and approached obliquely: just before the
	// reported time of impact must be clear and just after must overlap.
	private static void TestRotatedConsistency()
	{
		int hitCount = 0;
		for (int target = 0; target < 6; target++)
		{
			for (int query = 0; query < 4; query++)
			{
				PhysicsWorld world = NewWorld();
				defer delete world;
				Rigidbody body = world.AddBody(.(0.0f, 0.0f), isStatic: true);
				ShapeId shape = AddShape(body, target);

				for (int i = 0; i < 24; i++)
				{
					world.SetRotation(body.id, i * 0.37f);
					world.Step(Dt);
					float heading = i * 0.81f;
					Vector2D direction = .(Math.Cos(heading), Math.Sin(heading));
					Vector2D from = direction * -6.0f + direction.Perp * ((i % 5) * 0.2f - 0.4f);
					float angle = i * 1.13f;

					RayHit hit = .();
					if (Cast(world, Query(query), from, direction, 12.0f, ref hit, angle) != 1)
						continue;
					hitCount++;
					String name = scope $"{queryNames[query]} vs {targetNames[target]} #{i}";
					RayHit other = .();
					// A grazing contact stays shallow, so only clear impacts must deepen.
					bool direct = Vector2D.Dot(direction, hit.normal) < -0.2f;
					Check(Cast(world, Query(query), from + direction * (hit.distance - 0.01f), .Zero, 0.0f, ref other, angle) == 0 || !direct, scope $"clear before impact {name}");
					Check(!direct || Cast(world, Query(query), from + direction * (hit.distance + 0.01f), .Zero, 0.0f, ref other, angle) == 1, scope $"overlap after impact {name}");
					Check(Near(hit.normal.Length, 1.0f), scope $"unit normal {name}");
					Vector2D closest;
					Check(world.ClosestPoint(shape, hit.point, out closest) && Near(closest, hit.point), scope $"hit point on surface {name}");
				}
			}
		}
		Check(hitCount > 400, scope $"rotated casts mostly hit ({hitCount})");
	}

	private static void TestGrazing()
	{
		Vector2D right = .(1.0f, 0.0f);
		PhysicsWorld world = NewWorld();
		defer delete world;
		world.AddBody(.(5.0f, 0.0f), isStatic: true).AddCircleShape(0.5f);
		world.AddBody(.(5.0f, 10.0f), isStatic: true).AddBoxShape(1.0f, 1.0f);

		RayHit hit = .();
		Check(Cast(world, .Circle(0.5f), .(0.0f, 0.6f), right, 20.0f, ref hit) == 1 && Near(hit.distance, 4.2f), "offset circle toi");
		Check(Near(hit.normal, .(-0.8f, 0.6f)), "offset circle normal");
		Check(Cast(world, .Circle(0.5f), .(0.0f, 0.999f), right, 20.0f, ref hit) == 1, "circle grazing inside");
		Check(Cast(world, .Circle(0.5f), .(0.0f, 1.0f), right, 20.0f, ref hit) == 1 && Near(hit.distance, 5.0f, 0.02f), "circle tangent");
		Check(Cast(world, .Circle(0.5f), .(0.0f, 1.001f), right, 20.0f, ref hit) == 0, "circle near miss");
		Check(Cast(world, .Box(1.0f, 1.0f), .(0.0f, 11.0f), right, 20.0f, ref hit) == 1 && Near(hit.distance, 4.0f), "box face tangent");
		Check(Cast(world, .Box(1.0f, 1.0f), .(0.0f, 11.001f), right, 20.0f, ref hit) == 0, "box near miss");
		// Corner of the box against a round cap: centre offset (0.3, 0.4) from the corner.
		Check(Cast(world, .Circle(0.5f), .(0.0f, 10.9f), right, 20.0f, ref hit) == 1 && Near(hit.distance, 4.2f), "circle on box corner");
	}

	private static void TestRotatedAndRounded()
	{
		Vector2D right = .(1.0f, 0.0f);
		PhysicsWorld world = NewWorld();
		defer delete world;
		Rigidbody diamond = world.AddBody(.(5.0f, 0.0f), isStatic: true);
		diamond.AddBoxShape(1.0f, 1.0f);
		world.SetRotation(diamond.id, Pi * 0.25f);
		world.AddBody(.(5.0f, 10.0f), isStatic: true).AddSegmentShape(.(0.0f, -2.0f), .(0.0f, 2.0f));
		PolygonShape rounded;
		Vector2D[4] square = .(.(-0.5f, -0.5f), .(0.5f, -0.5f), .(0.5f, 0.5f), .(-0.5f, 0.5f));
		Check(PolygonShape.TryCreate(.(&square[0], 4), out rounded, radius: 0.25f), "rounded polygon created");
		world.AddBody(.(5.0f, 20.0f), isStatic: true).AddPolygonShape(rounded);
		world.Step(Dt);

		float halfDiagonal = Math.Sqrt(0.5f);
		RayHit hit = .();
		Check(Cast(world, .Circle(0.5f), .Zero, right, 20.0f, ref hit) == 1 && Near(hit.distance, 4.5f - halfDiagonal), "rotated target");
		Check(Cast(world, .Box(1.0f, 1.0f), .(0.0f, 10.0f), right, 20.0f, ref hit, Pi * 0.25f) == 1 && Near(hit.distance, 5.0f - halfDiagonal), "rotated box query");
		Check(Cast(world, .Capsule(0.3f, 0.2f), .(0.0f, 10.0f), right, 20.0f, ref hit, Pi * 0.5f) == 1 && Near(hit.distance, 4.8f), "rotated capsule query");
		Check(Cast(world, .Circle(0.5f), .(0.0f, 20.0f), right, 20.0f, ref hit) == 1 && Near(hit.distance, 3.75f), "rounded target");
		ColliderDesc roundedQuery = Query(3);
		roundedQuery.radius = 0.25f;
		Check(Cast(world, roundedQuery, .(0.0f, 10.0f), right, 20.0f, ref hit) == 1 && Near(hit.distance, 4.25f), "rounded query");

		// The segment is one-sided: casts from behind pass, overlaps still report it.
		Check(Cast(world, .Circle(0.5f), .(10.0f, 10.0f), -right, 20.0f, ref hit) == 0, "one-sided from behind");
		Check(Cast(world, .Circle(0.5f), .(5.2f, 10.0f), .Zero, 0.0f, ref hit) == 1 && Near(hit.normal, right), "one-sided overlap");
		world.AddBody(.(5.0f, 30.0f), isStatic: true).AddSegmentShape(.(0.0f, -2.0f), .(0.0f, 2.0f), isTwoSided: true);
		Check(Cast(world, .Circle(0.5f), .(10.0f, 30.0f), -right, 20.0f, ref hit) == 1 && Near(hit.distance, 4.5f), "two-sided from behind");
	}

	private static void TestDeepOverlaps()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		ShapeId big = world.AddBody(.Zero, isStatic: true).AddBoxShape(4.0f, 2.0f);
		ShapeId small = world.AddBody(.(0.0f, 0.5f), isStatic: true).AddCircleShape(0.1f);
		ShapeDistance result;
		Check(world.Distance(small, big, out result) && Near(result.distance, -0.6f) && Near(result.normal, .(0.0f, 1.0f)), "contained circle");
		ShapeId centred = world.AddBody(.Zero, isStatic: true).AddBoxShape(1.0f, 1.0f);
		Check(world.Distance(centred, big, out result) && Near(result.distance, -1.5f), "concentric boxes");
		ShapeId bar = world.AddBody(.Zero, isStatic: true).AddCapsuleShape(1.0f, 0.25f);
		ShapeId twin = world.AddBody(.Zero, isStatic: true).AddCapsuleShape(1.0f, 0.25f);
		Check(world.Distance(bar, twin, out result) && Near(result.distance, -0.5f) && Near(result.normal.Length, 1.0f), "coincident capsules");
		ShapeId dot = world.AddBody(.Zero, isStatic: true).AddCircleShape(0.5f);
		ShapeId dotTwin = world.AddBody(.Zero, isStatic: true).AddCircleShape(0.5f);
		Check(world.Distance(dot, dotTwin, out result) && Near(result.distance, -1.0f) && Near(result.normal.Length, 1.0f), "concentric circles");

		Vector2D[64] points = default;
		for (int i = 0; i < 64; i++)
			points[i] = .(Math.Cos(i * Pi / 32.0f), Math.Sin(i * Pi / 32.0f));
		ShapeId first = world.AddBody(.(10.0f, 0.0f), isStatic: true).AddPolygonShape(Span<Vector2D>(&points[0], 64));
		ShapeId second = world.AddBody(.(11.5f, 0.0f), isStatic: true).AddPolygonShape(Span<Vector2D>(&points[0], 64));
		Check(world.Distance(first, second, out result) && Near(result.distance, -0.4994f, 0.0005f) && result.normal.x < -0.998f, "64-gons overlapping");

		Check(!world.Distance(.Invalid, big, out result), "stale shape distance");
		Vector2D closest;
		Check(world.ClosestPoint(big, .(0.3f, 0.2f), out closest) && Near(closest, .(0.3f, 0.2f)), "interior closest point");
		Check(world.ClosestPoint(big, .(5.0f, 3.0f), out closest) && Near(closest, .(2.0f, 1.0f)), "corner closest point");
		Check(!world.ClosestPoint(.Invalid, .Zero, out closest), "stale shape closest point");
	}

	private static void TestPointAndAABB()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		world.AddBody(.Zero, isStatic: true).AddCircleShape(1.0f);
		world.AddBody(.(5.0f, 0.0f), isStatic: true).AddSegmentShape(.(0.0f, 0.0f), .(2.0f, 0.0f));

		RayHit[4] hits = default;
		Span<RayHit> span = .(&hits[0], 4);
		Check(world.OverlapPoint(.(0.5f, 0.5f), span) == 1 && hits[0].distance == 0.0f, "point inside");
		Check(world.OverlapPoint(.(1.0f, 0.0f), span) == 1, "point on boundary");
		Check(world.OverlapPoint(.(0.8f, 0.8f), span) == 0, "point in bounds but outside circle");
		Check(world.OverlapPoint(.(6.0f, 0.0f), span) == 1, "point on segment");
		Check(world.OverlapPoint(.(6.0f, 0.01f), span) == 0, "point off segment");
		Check(world.OverlapAABB(.(.(0.8f, 0.8f), .(2.0f, 2.0f)), span) == 0, "AABB clear of the circle");
		Check(world.OverlapAABB(.(.(0.6f, 0.6f), .(2.0f, 2.0f)), span) == 1, "AABB corner in the circle");
		Check(world.OverlapAABB(.(.(-3.0f, -3.0f), .(9.0f, 3.0f)), span) == 2 && hits[0].bodyToken < hits[1].bodyToken, "AABB containing both, ordered");
		Check(world.OverlapAABB(.(.(1.0f, 0.0f), .(1.0f, 0.0f)), span) == 1, "degenerate AABB");
	}

	private static void TestFilters()
	{
		Vector2D right = .(1.0f, 0.0f);
		PhysicsWorld world = NewWorld();
		defer delete world;
		Rigidbody near = world.AddBody(.(3.0f, 0.0f), isStatic: true);
		near.AddCircleShape(0.5f, filter: CollisionFilter(0x2, 0));
		Rigidbody sensor = world.AddBody(.(5.0f, 0.0f), isStatic: true);
		world.SetShapeSensor(sensor.AddCircleShape(0.5f), true);
		Rigidbody last = world.AddBody(.(7.0f, 0.0f), isStatic: true);
		last.AddCircleShape(0.5f);
		last.AddCircleShape(0.5f, offset: .(1.0f, 0.0f));
		uint32 nearToken = world.GetBodyToken(near.id);

		RayHit[8] hits = default;
		Span<RayHit> span = .(&hits[0], 8);
		ColliderDesc probe = .Circle(0.5f);
		Check(world.QueryShape(probe, .Zero, 0.0f, right, 20.0f, span) == 3 && hits[0].bodyToken == nearToken
			&& hits[1].colliderIndex == 0 && hits[2].colliderIndex == 1, "sorted, ignores pair filter, sensors off");
		Check(world.QueryShape(probe, .Zero, 0.0f, right, 20.0f, span, sensors: true) == 4 && hits[1].isSensor, "sensors opt-in");
		Check(world.QueryShape(probe, .Zero, 0.0f, right, 20.0f, span, mask: 0x2) == 1 && hits[0].bodyToken == nearToken, "mask selects category");
		Check(world.QueryShape(probe, .Zero, 0.0f, right, 20.0f, span, mask: 0x4) == 0, "mask selects nothing");
		Check(world.QueryShape(probe, .Zero, 0.0f, right, 20.0f, span, exclude: nearToken) == 2, "exclude");
		Check(world.OverlapPoint(.(3.0f, 0.0f), span, exclude: nearToken) == 0, "point exclude");
		Check(world.OverlapPoint(.(5.0f, 0.0f), span) == 0 && world.OverlapPoint(.(5.0f, 0.0f), span, sensors: true) == 1, "point sensors");
		Check(world.OverlapAABB(.(.(0.0f, -1.0f), .(9.0f, 1.0f)), span, mask: 0x2) == 1, "AABB mask");
		Check(world.QueryShape(probe, .Zero, 0.0f, right, 20.0f, default) == 3, "empty span counts");
		RayHit[1] one = default;
		Check(world.QueryShape(probe, .Zero, 0.0f, right, 20.0f, .(&one[0], 1)) == 3 && one[0].bodyToken == nearToken, "truncated keeps nearest");
	}

	private static void TestInvalid()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		world.AddBody(.Zero, isStatic: true).AddCircleShape(1.0f);
		RayHit[1] hits = default;
		hits[0].distance = 123.0f;
		Span<RayHit> span = .(&hits[0], 1);
		float nan = float.NaN;
		ColliderDesc circle = .Circle(0.5f);

		Check(world.QueryShape(circle, .(nan, 0.0f), 0.0f, .(1.0f, 0.0f), 1.0f, span) == -1, "NaN centre");
		Check(world.QueryShape(circle, .Zero, nan, .(1.0f, 0.0f), 1.0f, span) == -1, "NaN angle");
		Check(world.QueryShape(circle, .Zero, 0.0f, .Zero, 1.0f, span) == -1, "zero direction cast");
		Check(world.QueryShape(circle, .Zero, 0.0f, .(1.0f, 0.0f), -1.0f, span) == -1, "negative distance");
		Check(world.QueryShape(.Circle(0.0f), .Zero, 0.0f, .Zero, 0.0f, span) == -1, "zero radius");
		Check(world.QueryShape(.Box(-1.0f, 1.0f), .Zero, 0.0f, .Zero, 0.0f, span) == -1, "negative box");
		Check(world.QueryShape(.Capsule(nan, 0.2f), .Zero, 0.0f, .Zero, 0.0f, span) == -1, "NaN capsule");
		Check(world.QueryShape(.Polygon(default), .Zero, 0.0f, .Zero, 0.0f, span) == -1, "empty polygon");
		Check(world.OverlapPoint(.(0.0f, nan), span) == -1, "NaN point");
		Check(world.OverlapAABB(.(.(1.0f, 1.0f), .(0.0f, 0.0f)), span) == -1, "inverted AABB");
		Check(hits[0].distance == 123.0f, "invalid input leaves hits untouched");
	}

	private static uint64 Mix(uint64 hash, float value)
	{
		var value;
		return (hash ^ (uint64)*(uint32*)&value) * 1099511628211UL;
	}

	private static uint64 QueryHash(int32 workers)
	{
		PhysicsWorld world = NewWorld(workers);
		defer delete world;
		world.gravity = .(0.0f, -10.0f);

		world.AddBody(.(0.0f, -1.0f), isStatic: true).AddBoxShape(60.0f, 1.0f);
		for (int i = 0; i < 200; i++)
		{
			Rigidbody body = world.AddBody(.((i % 20) * 1.1f - 11.0f, (i / 20) * 1.1f + 0.5f), mass: 1.0f);
			AddShape(body, i % 4);
		}

		uint64 hash = 14695981039346656037UL;
		RayHit[16] hits = default;
		for (int tick = 0; tick < 120; tick++)
		{
			world.Step(Dt);
			for (int cast = 0; cast < 8; cast++)
			{
				int total = world.QueryShape(Query(cast % 4), .(-20.0f, cast * 1.3f), cast * 0.3f, .(1.0f, 0.05f), 50.0f, .(&hits[0], 16));
				hash = (hash ^ (uint64)total) * 1099511628211UL;
				for (int i = 0; i < Math.Min(total, 16); i++)
				{
					hash = Mix(hash, hits[i].distance);
					hash = Mix(hash, hits[i].point.x);
					hash = Mix(hash, hits[i].point.y);
					hash = Mix(hash, hits[i].normal.x);
					hash = Mix(hash, hits[i].normal.y);
				}
			}
		}
		return hash;
	}

	private static void TestParity()
	{
		Check(QueryHash(0) == QueryHash(4), "ST/MT query results identical");
	}
}
