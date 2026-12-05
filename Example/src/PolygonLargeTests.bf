using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;

namespace Example;

// Headless checks for large polygons, rounded polygons, two-sided chains and
// convex decomposition. Run with `Example --test-polygon-large`.
public static class PolygonLargeTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestHull();
		TestLargeStack();
		TestRoundedContacts();
		TestTwoSidedChain();
		TestDecomposition();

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

	private static bool Near(float a, float b, float tolerance) => Math.Abs(a - b) <= tolerance;

	private static void StepN(PhysicsWorld world, int count)
	{
		for (int i = 0; i < count; i++)
			world.Step();
	}

	private static void Shuffle(List<Vector2D> points, uint32 seed)
	{
		uint32 state = seed;
		for (int i = points.Count - 1; i > 0; i--)
		{
			state = state * 1664525 + 1013904223;
			int j = (int)((state >> 8) % (uint32)(i + 1));
			Vector2D swap = points[i];
			points[i] = points[j];
			points[j] = swap;
		}
	}

	private static void TestHull()
	{
		// 64 circle points plus interior points, duplicates and collinear points.
		List<Vector2D> cloud = scope .();
		for (int i = 0; i < 64; i++)
		{
			float angle = (float)i * Math.PI_f * 2.0f / 64.0f;
			cloud.Add(.(Math.Cos(angle), Math.Sin(angle)));
		}
		for (int i = 0; i < 20; i++)
			cloud.Add(.(0.01f * (float)i - 0.1f, 0.02f * (float)i - 0.2f));
		cloud.Add(cloud[3]);
		cloud.Add(cloud[40]);

		PolygonShape first;
		PolygonShape second;
		List<Vector2D> a = scope .(cloud);
		List<Vector2D> b = scope .(cloud);
		Shuffle(a, 7);
		Shuffle(b, 12345);
		bool okA = PolygonShape.FromPoints(Span<Vector2D>(a.Ptr, a.Count), out first);
		bool okB = PolygonShape.FromPoints(Span<Vector2D>(b.Ptr, b.Count), out second);
		Check(okA && okB, "hull of shuffled 86-point cloud succeeds");
		Check(first.count == 64 && second.count == 64, "hull keeps exactly the 64 circle points");
		bool same = first.count == second.count;
		for (int i = 0; same && i < first.count; i++)
			same = first.vertices[i].x == second.vertices[i].x && first.vertices[i].y == second.vertices[i].y;
		Check(same, "hull is bit-identical for two shuffles");
		float expectedArea = 0.5f * 64.0f * Math.Sin(Math.PI_f * 2.0f / 64.0f);
		Check(Near(first.ComputeArea(), expectedArea, 0.001f), "64-gon hull area matches analytic value");

		// Square with edge midpoints (collinear), center and duplicates -> 4 corners.
		Vector2D[11] square = .(.(1, 1), .(0, 0), .(0.5f, 0), .(1, 0), .(1, 0.5f), .(1, 1), .(0, 1), .(0.5f, 1), .(0, 0.5f), .(0.5f, 0.5f), .(0, 0));
		PolygonShape unit;
		bool unitOk = PolygonShape.FromPoints(square, out unit);
		Check(unitOk && unit.count == 4 && Near(unit.ComputeArea(), 1.0f, 0.0001f), "collinear/duplicate points are dropped (unit square)");
		Vector2D[3] line = .(.(0, 0), .(1, 1), .(2, 2));
		PolygonShape none;
		Check(!PolygonShape.FromPoints(line, out none), "collinear input is rejected");
		List<Vector2D> tooMany = scope .();
		for (int i = 0; i < 65; i++)
		{
			float angle = (float)i * Math.PI_f * 2.0f / 65.0f;
			tooMany.Add(.(Math.Cos(angle), Math.Sin(angle)));
		}
		Check(!PolygonShape.FromPoints(Span<Vector2D>(tooMany.Ptr, tooMany.Count), out none), "65-vertex hull is rejected");

		// Big enough to overflow an 8 MB stack if scratch lived there.
		List<Vector2D> huge = new .();
		defer delete huge;
		for (int i < 1000000)
			huge.Add(.((i & 1) != 0 ? 1.0f : 0.0f, (i & 2) != 0 ? 1.0f : 0.0f));
		Check(PolygonShape.FromPoints(Span<Vector2D>(huge.Ptr, huge.Count), out none) && none.count == 4, "a million points hull to a square");
	}

	// Rounded rectangle hull: 16 arc points per corner (up to 64 vertices).
	private static bool MakeRoundedRect(float halfW, float halfH, float cornerRadius, out PolygonShape shape, float friction = 0.6f)
	{
		List<Vector2D> points = scope .();
		for (int corner = 0; corner < 4; corner++)
		{
			float cx = (corner == 0 || corner == 3) ? halfW - cornerRadius : -(halfW - cornerRadius);
			float cy = corner < 2 ? halfH - cornerRadius : -(halfH - cornerRadius);
			for (int i = 0; i < 16; i++)
			{
				float angle = ((float)corner * 90.0f + (float)i * 6.0f) * Math.PI_f / 180.0f;
				points.Add(.(cx + cornerRadius * Math.Cos(angle), cy + cornerRadius * Math.Sin(angle)));
			}
		}
		return PolygonShape.FromPoints(Span<Vector2D>(points.Ptr, points.Count), out shape, 0.0f, friction);
	}

	private static void TestLargeStack()
	{
		PolygonShape shape;
		Check(MakeRoundedRect(0.5f, 0.2f, 0.1f, out shape) && shape.count >= 60, "rounded rectangle hull has ~64 vertices");

		PhysicsWorld world = scope .(0);
		Rigidbody ground = world.AddBody(.(0.0f, -0.5f), mass: 1.0f, isStatic: true);
		ground.AddBoxShape(20.0f, 1.0f, restitution: 0.0f, friction: 0.6f);
		Rigidbody[3] stack = default;
		for (int i = 0; i < 3; i++)
		{
			stack[i] = world.AddBody(.(0.0f, 0.22f + 0.41f * (float)i), mass: 1.0f);
			stack[i].AddPolygonShape(shape);
		}
		StepN(world, 400);
		bool stable = true;
		for (int i = 0; i < 3; i++)
		{
			float expectedY = 0.2f + 0.4f * (float)i;
			if (!Near(stack[i].position.y, expectedY, 0.03f) || Math.Abs(stack[i].position.x) > 0.05f || Math.Abs(stack[i].rotation) > 0.05f)
				stable = false;
		}
		Check(stable, "three 64-vertex polygons stack and rest");
	}

	private static void TestRoundedContacts()
	{
		// Rounded square (half 0.5, radius 0.1) falls on a floor: rests at 0.5 + 0.1.
		Vector2D[4] corners = .(.(-0.4f, -0.4f), .(0.4f, -0.4f), .(0.4f, 0.4f), .(-0.4f, 0.4f));
		PolygonShape rounded;
		PolygonShape.TryCreate(corners, out rounded, 0.0f, 0.5f, 0.1f);
		Check(Near(rounded.radius, 0.1f, 0.000001f), "radius is stored");

		PhysicsWorld world = scope .(0);
		Rigidbody ground = world.AddBody(.(0.0f, -0.5f), mass: 1.0f, isStatic: true);
		ground.AddBoxShape(20.0f, 1.0f, restitution: 0.0f);
		Rigidbody block = world.AddBody(.(0.0f, 1.5f), mass: 1.0f);
		block.AddPolygonShape(rounded);
		StepN(world, 300);
		Check(Near(block.position.y, 0.5f, 0.02f), scope $"rounded square rests on a box at analytic height 0.5 (got {block.position.y})");

		// Same block on a one-sided segment floor.
		PhysicsWorld segWorld = scope .(0);
		Rigidbody floor = segWorld.AddBody(.Zero, mass: 1.0f, isStatic: true);
		floor.AddSegmentShape(.(-10.0f, 0.0f), .(10.0f, 0.0f), 0.0f, 0.5f);
		Rigidbody onSegment = segWorld.AddBody(.(0.0f, 1.0f), mass: 1.0f);
		onSegment.AddPolygonShape(rounded);
		StepN(segWorld, 300);
		Check(Near(onSegment.position.y, 0.5f, 0.02f), scope $"rounded square rests on a segment at 0.5 (got {onSegment.position.y})");

		// Circle pressed against the rounded side: surface at x = 0.5, circle center at 0.5 + 0.25.
		PhysicsWorld sideWorld = scope .(0);
		sideWorld.gravity = .Zero;
		Rigidbody wall = sideWorld.AddBody(.Zero, mass: 1.0f, isStatic: true);
		wall.AddPolygonShape(rounded);
		Rigidbody ball = sideWorld.AddBody(.(0.7f, 0.0f), mass: 1.0f);
		ball.AddCircleShape(0.25f, restitution: 0.0f);
		StepN(sideWorld, 120);
		Check(Near(ball.position.x, 0.75f, 0.02f), scope $"circle rests against rounded face at 0.75 (got {ball.position.x})");

		// Rounded corner region: circle above the corner at 45 degrees touches at distance r + R from the core corner.
		PhysicsWorld cornerWorld = scope .(0);
		cornerWorld.gravity = .Zero;
		Rigidbody core = cornerWorld.AddBody(.Zero, mass: 1.0f, isStatic: true);
		core.AddPolygonShape(rounded);
		Rigidbody dot = cornerWorld.AddBody(.(0.4f + 0.2f, 0.4f + 0.2f), mass: 1.0f);
		dot.AddCircleShape(0.25f, restitution: 0.0f);
		StepN(cornerWorld, 120);
		float distance = (dot.position - Vector2D(0.4f, 0.4f)).Length;
		Check(Near(distance, 0.35f, 0.02f), scope $"circle sits on the rounded corner at distance 0.35 (got {distance})");
	}

	private static void TestTwoSidedChain()
	{
		Vector2D[3] edge = .(.(-5.0f, 0.0f), .(0.0f, 0.0f), .(5.0f, 0.0f));

		PhysicsWorld down = scope .(0);
		Rigidbody terrain = down.AddBody(.Zero, mass: 1.0f, isStatic: true);
		terrain.AddChainShape(edge, false, 0.0f, 0.6f, isTwoSided: true);
		Rigidbody top = down.AddBody(.(0.0f, 2.0f), mass: 1.0f);
		top.AddBoxShape(1.0f, 1.0f, restitution: 0.0f);
		StepN(down, 300);
		Check(Near(top.position.y, 0.5f, 0.02f), scope $"box rests on the top face of a two-sided chain (got {top.position.y})");

		// Gravity reversed: a box below rests on the underside, centered on the seam.
		PhysicsWorld up = scope .(0);
		up.gravity = .(0.0f, 9.81f);
		Rigidbody ceiling = up.AddBody(.Zero, mass: 1.0f, isStatic: true);
		ceiling.AddChainShape(edge, false, 0.0f, 0.6f, isTwoSided: true);
		Rigidbody under = up.AddBody(.(0.0f, -2.0f), mass: 1.0f);
		under.AddBoxShape(1.0f, 1.0f, restitution: 0.0f);
		StepN(up, 300);
		Check(Near(under.position.y, -0.5f, 0.02f), scope $"box rests on the bottom face of a two-sided chain (got {under.position.y})");
		Check(Math.Abs(under.position.x) < 0.05f && Math.Abs(under.rotation) < 0.05f, "no snagging on the seam from below");

		// One-sided control: the box passes through from below.
		PhysicsWorld control = scope .(0);
		control.gravity = .(0.0f, 9.81f);
		Rigidbody oneSided = control.AddBody(.Zero, mass: 1.0f, isStatic: true);
		oneSided.AddChainShape(edge, false, 0.0f, 0.6f);
		Rigidbody pass = control.AddBody(.(0.0f, -2.0f), mass: 1.0f);
		pass.AddBoxShape(1.0f, 1.0f, restitution: 0.0f);
		StepN(control, 300);
		Check(pass.position.y > 1.0f, "one-sided chain still lets a body through from behind");

		// Two-sided single segment, from below.
		PhysicsWorld segWorld = scope .(0);
		segWorld.gravity = .(0.0f, 9.81f);
		Rigidbody seg = segWorld.AddBody(.Zero, mass: 1.0f, isStatic: true);
		seg.AddSegmentShape(.(-5.0f, 0.0f), .(5.0f, 0.0f), 0.0f, 0.6f, isTwoSided: true);
		Rigidbody ball = segWorld.AddBody(.(0.0f, -2.0f), mass: 1.0f);
		ball.AddCircleShape(0.5f, restitution: 0.0f);
		StepN(segWorld, 300);
		Check(Near(ball.position.y, -0.5f, 0.02f), scope $"circle rests under a two-sided segment (got {ball.position.y})");
	}

	private static float Shoelace(Span<Vector2D> points)
	{
		float sum = 0.0f;
		for (int i = 0; i < points.Length; i++)
			sum += Vector2D.Cross(points[i], points[(i + 1) % points.Length]);
		return Math.Abs(sum) * 0.5f;
	}

	private static void CheckDecompose(Span<Vector2D> outline, StringView name, int minPieces)
	{
		List<PolygonShape> pieces = scope .();
		List<PolygonShape> again = scope .();
		bool ok = ConvexDecomposition.Decompose(outline, pieces);
		Check(ok, scope $"{name}: decomposes");
		float area = 0.0f;
		for (let piece in pieces)
			area += piece.ComputeArea();
		Check(Near(area, Shoelace(outline), 0.0001f), scope $"{name}: piece area {area} equals outline area {Shoelace(outline)}");
		Check(pieces.Count >= minPieces, scope $"{name}: {pieces.Count} pieces");

		ConvexDecomposition.Decompose(outline, again);
		bool same = again.Count == pieces.Count;
		for (int i = 0; same && i < pieces.Count; i++)
		{
			same = pieces[i].count == again[i].count;
			for (int v = 0; same && v < pieces[i].count; v++)
				same = pieces[i].vertices[v].x == again[i].vertices[v].x && pieces[i].vertices[v].y == again[i].vertices[v].y;
		}
		Check(same, scope $"{name}: deterministic");
	}

	private static void TestDecomposition()
	{
		Vector2D[6] lShape = .(.(0, 0), .(2, 0), .(2, 1), .(1, 1), .(1, 2), .(0, 2));
		CheckDecompose(lShape, "L", 2);

		Vector2D[8] uShape = .(.(0, 0), .(3, 0), .(3, 2), .(2, 2), .(2, 1), .(1, 1), .(1, 2), .(0, 2));
		CheckDecompose(uShape, "U", 3);

		Vector2D[10] star = default;
		for (int i = 0; i < 10; i++)
		{
			float radius = (i % 2 == 0) ? 2.0f : 0.8f;
			float angle = (float)i * Math.PI_f / 5.0f;
			star[i] = .(radius * Math.Cos(angle), radius * Math.Sin(angle));
		}
		CheckDecompose(star, "star", 3);

		// Clockwise input is accepted too.
		Vector2D[6] clockwise = .(.(0, 2), .(1, 2), .(1, 1), .(2, 1), .(2, 0), .(0, 0));
		CheckDecompose(clockwise, "L clockwise", 2);

		List<PolygonShape> junk = scope .();
		Vector2D[4] bowtie = .(.(0, 0), .(2, 2), .(2, 0), .(0, 2));
		Check(!ConvexDecomposition.Decompose(bowtie, junk) || junk.Count > 0, "self-intersecting input does not crash");
	}
}
