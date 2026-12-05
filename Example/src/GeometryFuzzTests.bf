using System;
using System.Collections;
using System.Diagnostics;
using System.IO;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Globals;

namespace Example;

// Seeded property tests for geometry and handle lifecycle against double
// precision oracles. Replays Example/corpus/geometry-fuzz.txt first. All seeds
// and case counts are fixed. Run with `Example --test-geometry-fuzz`.
public static class GeometryFuzzTests
{
	private static int checks;
	private static int failures;
	private static uint32 state;

	public static int Run()
	{
		checks = 0;
		failures = 0;
		Stopwatch watch = scope .();
		watch.Start();

		ReplayCorpus();
		FuzzPolygons();
		FuzzHulls();
		FuzzScales();
		FuzzDecomposition();
		FuzzCasts();
		FuzzRejection();
		FuzzLifecycle();

		Check(watch.ElapsedMilliseconds < 30000, "runtime stays under 30 s");
		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures), {watch.ElapsedMilliseconds} ms");
		return failures == 0 ? 0 : 1;
	}

	// Prints only the first failures so a systematic bug cannot flood the log.
	private static void Check(bool condition, StringView message)
	{
		checks++;
		if (!condition)
		{
			failures++;
			if (failures <= 40)
				Console.WriteLine(scope $"FAIL: {message}");
		}
	}

	private static void Seed(uint32 seed)
	{
		state = seed;
	}

	private static uint32 Next()
	{
		state ^= state << 13;
		state ^= state >> 17;
		state ^= state << 5;
		return state;
	}

	private static int Index(int count) => (int)(Next() % (uint32)count);
	private static float Range(float min, float max) => min + (max - min) * (float)(Next() >> 8) / 16777216.0f;

	// ---- double precision oracles ----

	private static double Cross(Vector2D o, Vector2D a, Vector2D b)
		=> ((double)a.x - o.x) * ((double)b.y - o.y) - ((double)a.y - o.y) * ((double)b.x - o.x);

	private static double SegmentDistance(double px, double py, Vector2D a, Vector2D b)
	{
		double ex = (double)b.x - a.x, ey = (double)b.y - a.y;
		double wx = px - a.x, wy = py - a.y;
		double length = ex * ex + ey * ey;
		double t = length > 0 ? Math.Clamp((wx * ex + wy * ey) / length, 0.0, 1.0) : 0.0;
		double dx = wx - ex * t, dy = wy - ey * t;
		return Math.Sqrt(dx * dx + dy * dy);
	}

	// Signed distance to a point, segment or CCW convex core inflated by radius.
	private static double CoreDistance(double px, double py, Span<Vector2D> core, double radius)
	{
		if (core.Length == 1)
			return SegmentDistance(px, py, core[0], core[0]) - radius;
		double best = double.MaxValue;
		bool inside = core.Length >= 3;
		for (int i = 0; i < core.Length; i++)
		{
			Vector2D a = core[i], b = core[(i + 1) % core.Length];
			best = Math.Min(best, SegmentDistance(px, py, a, b));
			if (((double)b.x - a.x) * (py - a.y) - ((double)b.y - a.y) * (px - a.x) < 0)
				inside = false;
		}
		return (inside ? -best : best) - radius;
	}

	private static void Moments(Span<Vector2D> v, out double area, out double cx, out double cy, out double inertiaPerMass)
	{
		double ox = v[0].x, oy = v[0].y;
		double sum = 0, sx = 0, sy = 0, second = 0;
		for (int i = 0; i < v.Length; i++)
		{
			double ax = v[i].x - ox, ay = v[i].y - oy;
			double bx = v[(i + 1) % v.Length].x - ox, by = v[(i + 1) % v.Length].y - oy;
			double cross = ax * by - ay * bx;
			sum += cross;
			sx += (ax + bx) * cross;
			sy += (ay + by) * cross;
			second += cross * (ax * ax + ay * ay + ax * bx + ay * by + bx * bx + by * by);
		}
		area = sum * 0.5;
		double lx = sx / (3 * sum), ly = sy / (3 * sum);
		cx = ox + lx;
		cy = oy + ly;
		inertiaPerMass = second / (6 * sum) - (lx * lx + ly * ly);
	}

	private static bool SegmentsTouch(Vector2D a, Vector2D b, Vector2D c, Vector2D d)
	{
		double d1 = Cross(c, d, a), d2 = Cross(c, d, b), d3 = Cross(a, b, c), d4 = Cross(a, b, d);
		if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0)))
			return true;
		return (d1 == 0 && SegmentDistance(a.x, a.y, c, d) == 0) || (d2 == 0 && SegmentDistance(b.x, b.y, c, d) == 0)
			|| (d3 == 0 && SegmentDistance(c.x, c.y, a, b) == 0) || (d4 == 0 && SegmentDistance(d.x, d.y, a, b) == 0);
	}

	private static bool IsSimple(Span<Vector2D> v)
	{
		int n = v.Length;
		for (int i = 0; i < n; i++)
		{
			for (int j = i + 2; j < n; j++)
			{
				if ((j + 1) % n != i && SegmentsTouch(v[i], v[i + 1], v[j], v[(j + 1) % n]))
					return false;
			}
		}
		return true;
	}

	private static bool EvenOdd(double px, double py, Span<Vector2D> v)
	{
		bool inside = false;
		for (int i = 0; i < v.Length; i++)
		{
			Vector2D a = v[i], b = v[(i + 1) % v.Length];
			if ((a.y > py) != (b.y > py) && px < a.x + (py - a.y) * ((double)b.x - a.x) / ((double)b.y - a.y))
				inside = !inside;
		}
		return inside;
	}

	// ---- shared properties ----

	private static bool IsDefault(PolygonShape shape) => shape.count == 0 && !shape.IsValid();

	// An accepted polygon is a finite, CCW, strictly convex, single-turn loop
	// with outward unit normals.
	private static bool IsSound(PolygonShape shape)
	{
		var shape;
		if (shape.count < 3 || shape.count > PolygonShape.MaxVertices)
			return false;
		for (int i = 0; i < shape.count; i++)
		{
			Vector2D a = shape.vertices[i], b = shape.vertices[(i + 1) % shape.count];
			if (!(Math.Abs(a.x) <= float.MaxValue && Math.Abs(a.y) <= float.MaxValue))
				return false;
			Vector2D normal = shape.normals[i];
			if (!(Math.Abs(normal.Length - 1.0f) <= 0.001f))
				return false;
			for (int k = 2; k < shape.count; k++)
			{
				Vector2D p = shape.vertices[(i + k) % shape.count];
				if (!(Cross(a, b, p) > 0))
					return false;
				if (!((double)(p.x - a.x) * normal.x + (double)(p.y - a.y) * normal.y < 0))
					return false;
			}
		}
		return true;
	}

	private static bool MassMatches(PolygonShape shape)
	{
		var shape;
		double area, cx, cy, inertia;
		Moments(.(&shape.vertices[0], shape.count), out area, out cx, out cy, out inertia);
		double size = Math.Sqrt(area);
		double ulp = Math.Max(Math.Abs(cx), Math.Abs(cy)) * 2.4e-7;
		Vector2D centroid = shape.ComputeCentroid();
		return Math.Abs(shape.ComputeArea() - area) <= area * 0.001
			&& Math.Abs(centroid.x - cx) <= size * 0.001 + ulp && Math.Abs(centroid.y - cy) <= size * 0.001 + ulp
			&& Math.Abs(shape.ComputeInertia(2.0f) - 2.0 * inertia) <= 2.0 * inertia * 0.005;
	}

	// Points on a circle (hence convex), CCW, with angular gaps bounded below.
	private static void Convex(List<Vector2D> points, int count, float radius, Vector2D centre)
	{
		points.Clear();
		float phase = Range(0.0f, 6.28f);
		for (int i = 0; i < count; i++)
		{
			float angle = phase + ((float)i + Range(-0.3f, 0.3f)) * 2.0f * Math.PI_f / (float)count;
			points.Add(centre + .(Math.Cos(angle) * radius, Math.Sin(angle) * radius));
		}
	}

	// Radially ordered with varying radius: simple, usually concave.
	private static void Radial(List<Vector2D> points, int count)
	{
		points.Clear();
		for (int i = 0; i < count; i++)
		{
			float angle = ((float)i + Range(-0.3f, 0.3f)) * 2.0f * Math.PI_f / (float)count;
			float radius = Range(0.4f, 2.0f);
			points.Add(.(Math.Cos(angle) * radius, Math.Sin(angle) * radius));
		}
	}

	private static void Reverse(List<Vector2D> points)
	{
		for (int i = 0; i < points.Count / 2; i++)
			Swap!(points[i], points[points.Count - 1 - i]);
	}

	// ---- corpus ----

	// `<kind> <expect> x y ...`: kind polygon | hull | decompose, expect accept | reject.
	private static bool RunCase(StringView kind, bool accept, List<Vector2D> points)
	{
		Span<Vector2D> span = .(points.Ptr, points.Count);
		if (kind == "decompose")
		{
			List<PolygonShape> pieces = scope .();
			pieces.Add(default);
			bool ok = ConvexDecomposition.Decompose(span, pieces);
			if (!ok)
				return !accept && pieces.Count == 1;
			if (!accept)
				return false;
			double area = 0;
			for (int i = 1; i < pieces.Count; i++)
			{
				if (!IsSound(pieces[i]))
					return false;
				area += pieces[i].ComputeArea();
			}
			double expected, cx, cy, inertia;
			Moments(span, out expected, out cx, out cy, out inertia);
			return Math.Abs(area - Math.Abs(expected)) <= Math.Abs(expected) * 0.001;
		}

		PolygonShape shape;
		bool created;
		if (kind == "hull")
			created = PolygonShape.FromPoints(span, out shape);
		else
			created = PolygonShape.TryCreate(span, out shape);
		if (!created)
			return !accept && IsDefault(shape);
		return accept && IsSound(shape) && MassMatches(shape);
	}

	private static void ReplayCorpus()
	{
		String path = File.Exists("Example/corpus/geometry-fuzz.txt") ? "Example/corpus/geometry-fuzz.txt" : "corpus/geometry-fuzz.txt";
		String text = scope .();
		if (File.ReadAllText(path, text) case .Err)
		{
			Check(false, "corpus file is readable");
			return;
		}

		int cases = 0;
		List<Vector2D> points = scope .();
		List<StringView> fields = scope .();
		for (var line in text.Split('\n'))
		{
			line.Trim();
			if (line.IsEmpty || line[0] == '#')
				continue;
			fields.Clear();
			for (let field in line.Split(' ', .RemoveEmptyEntries))
				fields.Add(field);
			points.Clear();
			bool parsed = fields.Count >= 2 && fields.Count % 2 == 0;
			for (int i = 2; parsed && i + 1 < fields.Count; i += 2)
			{
				float x = 0, y = 0;
				parsed = ParseFloat(fields[i], out x) && ParseFloat(fields[i + 1], out y);
				points.Add(.(x, y));
			}
			Check(parsed && RunCase(fields[0], fields[1] == "accept", points), scope $"corpus: {line}");
			cases++;
		}
		Check(cases >= 8, "corpus holds its regressions");
	}

	private static bool ParseFloat(StringView text, out float value)
	{
		value = 0;
		if (text == "nan")
			value = float.NaN;
		else if (text == "inf")
			value = float.PositiveInfinity;
		else if (float.Parse(text) case .Ok(let parsed))
			value = parsed;
		else
			return false;
		return true;
	}

	// Drops vertices while the case still fails, then prints it in corpus form.
	private static void Report(StringView kind, bool accept, List<Vector2D> points, StringView label)
	{
		// Minimize only where removal cannot turn the case into a different one.
		if (failures < 20 && (accept || (kind == "decompose" && IsSimple(.(points.Ptr, points.Count)) == false)))
		{
			for (int i = points.Count - 1; i >= 0 && points.Count > 3; i--)
			{
				Vector2D removed = points[i];
				points.RemoveAt(i);
				// Dropping a vertex must not change what the case expects.
				bool sameExpectation = kind != "decompose" || IsSimple(.(points.Ptr, points.Count)) == accept;
				if (!sameExpectation || RunCase(kind, accept, points))
					points.Insert(i, removed);
			}
		}
		String line = scope $"{kind} {(accept ? "accept" : "reject")}";
		for (let point in points)
			line.AppendF(" {} {}", point.x, point.y);
		Check(false, scope $"{label}: {line}");
	}

	private static void Expect(StringView kind, bool accept, List<Vector2D> points, StringView label)
	{
		if (RunCase(kind, accept, points))
			checks++;
		else
			Report(kind, accept, points, label);
	}

	// ---- polygon creation ----

	private static void FuzzPolygons()
	{
		Seed(0x5EED0001);
		List<Vector2D> points = scope .();
		for (int iteration = 0; iteration < 600; iteration++)
		{
			int count = 3 + Index(14);
			Convex(points, count, Range(0.5f, 3.0f), .(Range(-5.0f, 5.0f), Range(-5.0f, 5.0f)));
			if ((iteration & 1) == 1)
				Reverse(points);
			Expect("polygon", true, points, scope $"convex #{iteration}");

			int at = Index(count);
			Vector2D a = points[at], b = points[(at + 1) % count];
			switch (iteration % 6)
			{
			case 0: points.Insert(at + 1, a); // duplicate
			case 1: points.Insert(at + 1, a + (b - a) * 2.0f); // spike, reflex
			case 2: points[at] = .(float.NaN, a.y);
			case 3: points[at] = .(a.x, float.PositiveInfinity);
			case 4: points[at] = .(1e30f, a.y);
			case 5:
				points.Clear(); // collinear
				for (int i = 0; i < count; i++)
					points.Add(.((float)i * 0.5f, (float)i * 0.25f));
			}
			Expect("polygon", false, points, scope $"broken #{iteration}");
		}

		// Star polygons {n/k}: every turn is a left turn but the loop winds k times.
		for (int n = 5; n <= 13; n += 2)
		{
			for (int step = 2; step <= n / 2; step++)
			{
				if (n % step == 0)
					continue;
				points.Clear();
				for (int i = 0; i < n; i++)
				{
					float angle = (float)(i * step % n) * 2.0f * Math.PI_f / (float)n;
					points.Add(.(Math.Cos(angle), Math.Sin(angle)));
				}
				Expect("polygon", false, points, scope $"star {n}/{step}");
				Reverse(points);
				Expect("polygon", false, points, scope $"star {n}/{step} reversed");
			}
		}

		PolygonShape shape;
		Vector2D[3] triangle = .(.(0, 0), .(1, 0), .(0, 1));
		Check(!PolygonShape.TryCreate(triangle, out shape, 0.5f, 0.4f, float.PositiveInfinity) && IsDefault(shape), "infinite corner radius is rejected");
		Check(!PolygonShape.TryCreate(triangle, out shape, 0.5f, 0.4f, float.NaN) && IsDefault(shape), "NaN corner radius is rejected");
	}

	private static void FuzzHulls()
	{
		Seed(0x5EED0002);
		List<Vector2D> points = scope .();
		for (int iteration = 0; iteration < 400; iteration++)
		{
			points.Clear();
			int count = 3 + Index(30);
			// Every fourth cloud sits on a coarse grid: many duplicates and collinear runs.
			bool grid = iteration % 4 == 0;
			for (int i = 0; i < count; i++)
				points.Add(grid ? .((float)Index(4), (float)Index(4)) : .(Range(-3.0f, 3.0f), Range(-3.0f, 3.0f)));

			PolygonShape shape;
			bool ok = PolygonShape.FromPoints(.(points.Ptr, points.Count), out shape);
			bool spread = false;
			for (int i = 2; i < count; i++)
				for (int j = 1; j < i; j++)
					spread |= Math.Abs(Cross(points[0], points[j], points[i])) > 0.01;
			Check(ok || !spread, scope $"hull #{iteration}: a spread cloud has a hull");
			if (!ok)
			{
				Check(IsDefault(shape), scope $"hull #{iteration}: failure leaves default");
				continue;
			}
			Check(IsSound(shape), scope $"hull #{iteration}: sound");
			bool contains = true;
			for (let point in points)
				contains &= CoreDistance(point.x, point.y, .(&shape.vertices[0], shape.count), 0) <= 0.001;
			Check(contains, scope $"hull #{iteration}: contains every input point");
			bool fromInput = true;
			for (int i = 0; i < shape.count; i++)
			{
				bool found = false;
				for (let point in points)
					found |= point.x == shape.vertices[i].x && point.y == shape.vertices[i].y;
				fromInput &= found;
			}
			Check(fromInput, scope $"hull #{iteration}: corners come from the input");

			points[Index(count)] = .(float.NaN, 0);
			Check(!PolygonShape.FromPoints(.(points.Ptr, points.Count), out shape) && IsDefault(shape), scope $"hull #{iteration}: NaN point is rejected");
		}
	}

	// Mass properties across sizes and distances from the body origin.
	private static void FuzzScales()
	{
		Seed(0x5EED0003);
		List<Vector2D> points = scope .();
		float[4] scales = .(0.1f, 1.0f, 100.0f, 10000.0f);
		float[3] offsets = .(0.0f, 30.0f, 1000.0f);
		for (int iteration = 0; iteration < 240; iteration++)
		{
			float scale = scales[iteration % 4];
			float offset = offsets[iteration % 3];
			Convex(points, 3 + Index(8), scale, .(offset, -offset * 0.5f));
			Expect("polygon", true, points, scope $"scale {scale} offset {offset} #{iteration}");
		}
	}

	// ---- decomposition ----

	private static void FuzzDecomposition()
	{
		Seed(0x5EED0004);
		List<Vector2D> points = scope .();
		List<PolygonShape> pieces = scope .();
		for (int iteration = 0; iteration < 300; iteration++)
		{
			Radial(points, 4 + Index(20));
			if ((iteration & 1) == 1)
				Reverse(points);
			if (!IsSimple(.(points.Ptr, points.Count)))
				continue;
			Expect("decompose", true, points, scope $"simple outline #{iteration}");

			pieces.Clear();
			if (!ConvexDecomposition.Decompose(.(points.Ptr, points.Count), pieces))
				continue;
			bool covered = true;
			for (int sample = 0; sample < 40; sample++)
			{
				float x = Range(-2.0f, 2.0f), y = Range(-2.0f, 2.0f);
				double edge = double.MaxValue;
				for (int i = 0; i < points.Count; i++)
					edge = Math.Min(edge, SegmentDistance(x, y, points[i], points[(i + 1) % points.Count]));
				if (edge < 0.01)
					continue;
				bool inPiece = false;
				for (var piece in pieces)
					inPiece |= CoreDistance(x, y, .(&piece.vertices[0], piece.count), 0) <= 0;
				covered &= inPiece == EvenOdd(x, y, .(points.Ptr, points.Count));
			}
			Check(covered, scope $"simple outline #{iteration}: pieces cover the same region");
		}

		for (int iteration = 0; iteration < 600; iteration++)
		{
			points.Clear();
			int count = 4 + Index(8);
			for (int i = 0; i < count; i++)
				points.Add(.(Range(-2.0f, 2.0f), Range(-2.0f, 2.0f)));
			if (!IsSimple(.(points.Ptr, points.Count)))
				Expect("decompose", false, points, scope $"self-intersecting #{iteration}");
		}
	}

	// ---- queries ----

	// Rays and circle casts against one static collider; the oracle sphere-traces
	// the exact distance function and skips grazing paths.
	private static void FuzzCasts()
	{
		Seed(0x5EED0005);
		List<Vector2D> local = scope .();
		int expectedHits = 0, expectedMisses = 0;
		for (int iteration = 0; iteration < 600; iteration++)
		{
			PhysicsWorld world = scope .();
			world.useWorldBounds = false;
			float far = (iteration % 5 == 0) ? 2000.0f : 0.0f;
			Vector2D position = .(far + Range(-3.0f, 3.0f), -far + Range(-3.0f, 3.0f));
			BodyId body = world.CreateBody(position, 1.0f, true);

			int kind = iteration % 5;
			double radius = 0;
			bool chain = false;
			bool loop = false;
			ShapeId shape = .Invalid;
			local.Clear();
			switch (kind)
			{
			case 0:
				radius = Range(0.2f, 2.0f);
				local.Add(.Zero);
				shape = world.AddCircleShape(body, (float)radius);
			case 1:
				float half = Range(0.1f, 2.0f);
				radius = Range(0.1f, 1.0f);
				local.Add(.(-half, 0));
				local.Add(.(half, 0));
				shape = world.AddCapsuleShape(body, half, (float)radius);
			case 2:
				Convex(local, 3 + Index(10), Range(0.5f, 2.0f), .Zero);
				shape = world.AddPolygonShape(body, Span<Vector2D>(local.Ptr, local.Count));
			case 3:
				local.Add(.(Range(-2.0f, -0.2f), Range(-2.0f, 2.0f)));
				local.Add(.(Range(0.2f, 2.0f), Range(-2.0f, 2.0f)));
				shape = world.AddSegmentShape(body, local[0], local[1], 0.5f, 0.4f, .Default, 1.0f, true);
			default:
				chain = true;
				loop = (Next() & 1) == 0;
				Radial(local, 3 + Index(8));
				shape = world.AddChainShape(body, .(local.Ptr, local.Count), loop, 0.5f, 0.4f, .Default, 1.0f, true);
			}
			Check(world.IsShapeValid(shape), scope $"cast #{iteration}: shape created");

			List<Vector2D> core = scope .();
			for (let point in local)
				core.Add(position + point);

			for (int cast = 0; cast < 6; cast++)
			{
				float angle = Range(0.0f, 6.28f);
				Vector2D origin = position + .(Math.Cos(angle), Math.Sin(angle)) * Range(0.0f, 6.0f);
				Vector2D target = position + .(Range(-1.5f, 1.5f), Range(-1.5f, 1.5f));
				Vector2D direction = target - origin;
				if (direction.LengthSquared < 0.01f)
					continue;
				direction = direction.Normalized;
				const double Max = 12.0;

				// Cast radius 0 is the ray.
				float castRadius = (cast & 1) == 0 ? 0.0f : Range(0.05f, 0.5f);
				double total = radius + castRadius;

				double t = 0, closest = double.MaxValue;
				double hitAt = -1;
				// Fixed fine steps near contact keep a grazing path from stalling the trace.
				for (int step = 0; step < 4000 && t <= Max; step++)
				{
					double px = origin.x + direction.x * t, py = origin.y + direction.y * t;
					double distance;
					if (chain)
					{
						distance = double.MaxValue;
						int links = loop ? core.Count : core.Count - 1;
						for (int i = 0; i < links; i++)
							distance = Math.Min(distance, SegmentDistance(px, py, core[i], core[(i + 1) % core.Count]));
						distance -= total;
					}
					else
						distance = CoreDistance(px, py, .(core.Ptr, core.Count), total);
					closest = Math.Min(closest, distance);
					if (distance <= 1e-5)
					{
						hitAt = t;
						break;
					}
					t += distance;
				}

				// A zero-thickness ray crossing a segment or chain is found by line intersection.
				if (castRadius == 0.0f && (kind == 3 || chain))
				{
					hitAt = -1;
					bool grazing = false;
					int links = (chain && loop) ? core.Count : core.Count - 1;
					for (int i = 0; i < links; i++)
					{
						Vector2D a = core[i], b = core[(i + 1) % core.Count];
						double ex = (double)b.x - a.x, ey = (double)b.y - a.y;
						double denominator = direction.x * ey - direction.y * ex;
						if (Math.Abs(denominator) < 0.05 * Math.Sqrt(ex * ex + ey * ey))
						{
							grazing = true;
							continue;
						}
						double ax = (double)a.x - origin.x, ay = (double)a.y - origin.y;
						double along = (ax * ey - ay * ex) / denominator;
						double s = (ax * direction.y - ay * direction.x) / denominator;
						if (Math.Abs(s) < 0.01 || Math.Abs(s - 1) < 0.01 || (Math.Abs(along) < 0.01 && s > 0 && s < 1))
							grazing = true;
						if (along >= 0 && along <= Max && s >= 0 && s <= 1 && (hitAt < 0 || along < hitAt))
							hitAt = along;
					}
					if (grazing)
						continue;
				}
				else if (hitAt < 0 && closest < 0.01)
					continue;
				else if (hitAt >= 0)
				{
					// Skip contacts the path only brushes: it must get 1 cm deep soon after.
					bool deep = false;
					for (int step = 1; step <= 40; step++)
					{
						double probe = hitAt + step * 0.01;
						double px = origin.x + direction.x * probe, py = origin.y + direction.y * probe;
						if (!chain)
							deep |= CoreDistance(px, py, .(core.Ptr, core.Count), total) < -0.01;
						else
						{
							int links = loop ? core.Count : core.Count - 1;
							for (int i = 0; i < links; i++)
								deep |= SegmentDistance(px, py, core[i], core[(i + 1) % core.Count]) - total < -0.01;
						}
					}
					if (!deep)
						continue;
				}

				RayHit[1] hits = default;
				int found = castRadius == 0.0f
					? world.RaycastAll(origin, direction, (float)Max, hits)
					: world.QueryShape(ColliderDesc.Circle(castRadius), origin, 0.0f, direction, (float)Max, hits);
				String label = scope $"cast #{iteration}.{cast} kind {kind} radius {castRadius}";
				if (hitAt >= 0 && hitAt < Max - 0.05)
				{
					expectedHits++;
					Check(found == 1 && Math.Abs(hits[0].distance - hitAt) <= 0.01 + far * 1e-5,
						scope $"{label}: expected hit at {hitAt}, got {found} at {hits[0].distance}");
				}
				else if (hitAt < 0)
				{
					expectedMisses++;
					Check(found == 0, scope $"{label}: expected miss, got {found} at {hits[0].distance}");
				}
			}

			Vector2D probe = position + .(Range(-4.0f, 4.0f), Range(-4.0f, 4.0f));
			Vector2D nearest;
			if (!chain && world.ClosestPoint(shape, probe, out nearest))
			{
				double expected = CoreDistance(probe.x, probe.y, .(core.Ptr, core.Count), radius);
				Check(Math.Abs((probe - nearest).Length - Math.Max(expected, 0.0)) <= 0.002 + far * 1e-5,
					scope $"cast #{iteration} kind {kind}: closest point distance {(probe - nearest).Length} vs {expected}");
			}
		}
		// The grazing filters must not hollow out the comparison.
		Console.WriteLine(scope $"casts compared: {expectedHits} hits, {expectedMisses} misses");
		Check(expectedHits > 1000 && expectedMisses > 300, "enough casts reach the oracle");
	}

	// ---- world rejection and lifecycle ----

	// Every rejected collider leaves the world bit-identical.
	private static void FuzzRejection()
	{
		PhysicsWorld world = scope .();
		BodyId body = world.CreateBody(.(0, 0));
		world.AddBoxShape(body, 1.0f, 1.0f);
		uint64 hash = world.ComputeStateHash();
		int count = world.GetShapeCount(body);
		float nan = float.NaN, inf = float.PositiveInfinity;

		void Rejected(ShapeId shape, StringView label)
		{
			Check(!shape.IsValid && world.GetShapeCount(body) == count && world.ComputeStateHash() == hash, label);
			if (shape.IsValid)
			{
				world.RemoveShape(shape);
				hash = world.ComputeStateHash();
			}
		}

		ColliderSettings settings = .();
		float[4] bad = .(nan, inf, -1.0f, 0.0f);
		for (let value in bad)
		{
			Rejected(world.AddCollider(body, .Circle(value), .Zero, settings), scope $"AddCollider circle radius {value}");
			Rejected(world.AddCollider(body, .Box(value, 1.0f), .Zero, settings), scope $"AddCollider box width {value}");
			Rejected(world.AddCollider(body, .Box(1.0f, value), .Zero, settings, 0.5f), scope $"AddCollider rotated box height {value}");
			Rejected(world.AddCollider(body, .Capsule(1.0f, value), .Zero, settings), scope $"AddCollider capsule radius {value}");
		}
		Rejected(world.AddCollider(body, .Capsule(-1.0f, 1.0f), .Zero, settings), "AddCollider capsule negative half length");
		Rejected(world.AddCollider(body, .Capsule(nan, 1.0f), .Zero, settings), "AddCollider capsule NaN half length");
		Rejected(world.AddCollider(body, default, .Zero, settings), "AddCollider untyped desc");

		Vector2D[3] nanTriangle = .(.(0, 0), .(1, 0), .(nan, 1));
		Vector2D[3] hugeTriangle = .(.(0, 0), .(1e30f, 0), .(0, 1e30f));
		Vector2D[3] flat = .(.(0, 0), .(1, 0), .(2, 0));
		Rejected(world.AddCollider(body, .Polygon(nanTriangle), .Zero, settings), "AddCollider NaN polygon");
		Rejected(world.AddCollider(body, .Polygon(hugeTriangle), .Zero, settings), "AddCollider overflowing polygon");
		Rejected(world.AddCollider(body, .Polygon(flat), .Zero, settings), "AddCollider flat polygon");
		ColliderDesc corrupt = .Polygon(flat);
		corrupt.vertexCount = PolygonShape.MaxVertices + 1;
		Rejected(world.AddCollider(body, corrupt, .Zero, settings), "AddCollider oversized vertex count");
		corrupt.vertexCount = -1;
		Rejected(world.AddCollider(body, corrupt, .Zero, settings), "AddCollider negative vertex count");

		Rejected(world.AddPolygonShape(body, nanTriangle), "AddPolygonShape NaN");
		Rejected(world.AddPolygonShape(body, hugeTriangle), "AddPolygonShape overflow");
		Rejected(world.AddPolygonShape(body, flat), "AddPolygonShape flat");
		Rejected(world.AddSegmentShape(body, .(0, 0), .(nan, 0)), "AddSegmentShape NaN");
		Rejected(world.AddChainShape(body, nanTriangle), "AddChainShape NaN");
		Rejected(world.AddChainShape(body, .(&flat[0], 1)), "AddChainShape single vertex");

		RayHit[1] hits = default;
		Check(world.QueryShape(.Polygon(hugeTriangle), .Zero, 0.0f, .Zero, 0.0f, hits) == -1, "QueryShape rejects an overflowing polygon");
	}

	// Random create/destroy/attach/remove against a reference model of live handles.
	private static void FuzzLifecycle()
	{
		Seed(0x5EED0006);
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;
		List<BodyId> live = scope .();
		List<BodyId> deadBodies = scope .();
		List<ShapeId> shapes = scope .();
		List<BodyId> owners = scope .();
		List<ShapeId> deadShapes = scope .();
		List<Vector2D> points = scope .();

		void Retire(int at)
		{
			deadShapes.Add(shapes[at]);
			shapes.RemoveAt(at);
			owners.RemoveAt(at);
		}

		for (int op = 0; op < 4000; op++)
		{
			switch (Index(8))
			{
			case 0:
				if (live.Count < 40)
					live.Add(world.CreateBody(.(Range(-20.0f, 20.0f), Range(-20.0f, 20.0f))));
			case 1:
				if (!live.IsEmpty)
				{
					int at = Index(live.Count);
					BodyId body = live[at];
					world.DestroyBody(body);
					live.RemoveAt(at);
					deadBodies.Add(body);
					for (int i = shapes.Count - 1; i >= 0; i--)
						if (owners[i] == body)
							Retire(i);
				}
			case 2, 3:
				if (!live.IsEmpty && shapes.Count < 120)
				{
					BodyId body = live[Index(live.Count)];
					ShapeId shape;
					switch (Index(3))
					{
					case 0: shape = world.AddCircleShape(body, Range(0.1f, 1.0f));
					case 1:
						Convex(points, 3 + Index(5), 1.0f, .Zero);
						shape = world.AddPolygonShape(body, Span<Vector2D>(points.Ptr, points.Count));
					default:
						// Varying lengths exercise the shared chain vertex free list.
						Radial(points, 2 + Index(9));
						shape = world.AddChainShape(body, .(points.Ptr, points.Count));
					}
					shapes.Add(shape);
					owners.Add(body);
				}
			case 4:
				if (!shapes.IsEmpty)
				{
					int at = Index(shapes.Count);
					Check(world.RemoveShape(shapes[at]), scope $"op {op}: live shape removes");
					Retire(at);
				}
			case 5:
				if (!deadBodies.IsEmpty)
				{
					uint64 hash = world.ComputeStateHash();
					BodyId stale = deadBodies[Index(deadBodies.Count)];
					bool refused = !world.AddCircleShape(stale, 1.0f).IsValid;
					refused &= !world.AddCollider(stale, .Box(1, 1), .Zero, .()).IsValid;
					world.DestroyBody(stale);
					Check(refused && world.ComputeStateHash() == hash, scope $"op {op}: stale body is inert");
				}
			case 6:
				if (!deadShapes.IsEmpty)
				{
					uint64 hash = world.ComputeStateHash();
					ShapeId stale = deadShapes[Index(deadShapes.Count)];
					Vector2D closest;
					bool refused = !world.RemoveShape(stale) && !world.ClosestPoint(stale, .Zero, out closest);
					ShapeDistance distance;
					refused &= !world.Distance(stale, stale, out distance);
					Check(refused && world.ComputeStateHash() == hash, scope $"op {op}: stale shape is inert");
				}
			default:
				if (op % 4 == 0)
					world.Step();
			}

			if (op % 100 == 99)
			{
				bool matches = true;
				for (let shape in shapes)
					matches &= world.IsShapeValid(shape);
				for (let shape in deadShapes)
					matches &= !world.IsShapeValid(shape);
				for (let body in live)
				{
					int owned = 0;
					for (let owner in owners)
						if (owner == body)
							owned++;
					matches &= world.GetShapeCount(body) == owned;
				}
				for (let body in deadBodies)
					matches &= world.GetShapeCount(body) <= 0;
				Check(matches, scope $"op {op}: handles match the model");
			}
		}
	}
}
