using System;
using System.Collections;
using Stampede2D.Globals;

namespace Stampede2D.Colliders;

// Strictly convex polygon primitive. Vertices are body-local and stored in
// counter-clockwise order; TryCreate enforces that invariant (a clockwise input
// is auto-reversed) and precomputes one outward unit normal per edge so the
// narrowphase and the SAT test never recompute them.
public struct PolygonShape
{
	public const int MaxVertices = 64;
	public const int MinVertices = 3;

	// Strict convexity rejects any collinear triple. The tolerance keeps float
	// noise on unit-scale shapes from creating false rejections.
	private const float WindingEpsilon = 0.000001f;

	public int count;
	public Vector2D[MaxVertices] vertices;
	public Vector2D[MaxVertices] normals;
	public float restitution;
	public float friction;
	// Corner radius: the shape is the convex core inflated by this distance.
	// shortcut: mass, inertia and capsule/ray/cast queries use the sharp core, upgrade if rounded mass matters.
	public float radius;

	// Deterministic convex hull of any point set (monotone chain, points sorted by
	// x then y, duplicates and collinear points dropped, CCW from the lowest-left
	// point). Fails for fewer than 3 hull vertices or more than MaxVertices.
	// Allocates scratch, so call it at setup time only.
	public static bool FromPoints(Span<Vector2D> points, out PolygonShape shape, float restitution = 0.5f, float friction = 0.4f, float radius = 0.0f)
	{
		shape = default;
		if (points.Length < MinVertices)
			return false;

		List<Vector2D> sorted = scope .(points.Length);
		for (let point in points)
			sorted.Add(point);
		sorted.Sort(scope (a, b) =>
		{
			if (a.x != b.x)
				return a.x < b.x ? -1 : 1;
			if (a.y != b.y)
				return a.y < b.y ? -1 : 1;
			return 0;
		});

		List<Vector2D> hull = scope .(sorted.Count * 2);
		for (int pass = 0; pass < 2; pass++)
		{
			int floor = pass == 0 ? 2 : hull.Count + 1;
			for (int n = 0; n < sorted.Count; n++)
			{
				Vector2D point = pass == 0 ? sorted[n] : sorted[sorted.Count - 1 - n];
				if (hull.Count > 0 && (point - hull.Back).LengthSquared <= PhysicsMath.Epsilon)
					continue;
				while (hull.Count >= floor
					&& Vector2D.Cross(hull[hull.Count - 1] - hull[hull.Count - 2], point - hull[hull.Count - 2]) <= WindingEpsilon)
					hull.PopBack();
				hull.Add(point);
			}
		}
		hull.PopBack(); // the upper pass ends on the first point again

		if (hull.Count < MinVertices || hull.Count > MaxVertices)
			return false;
		return TryCreate(Span<Vector2D>(hull.Ptr, hull.Count), out shape, restitution, friction, radius);
	}

	// Validates and copies the caller's vertices. Returns false (and leaves shape
	// at its default) for degenerate, non-convex, duplicated or oversized input;
	// clockwise input is accepted and rewound to CCW.
	public static bool TryCreate(Span<Vector2D> input, out PolygonShape shape, float restitution = 0.5f, float friction = 0.4f, float radius = 0.0f)
	{
		shape = default;

		int inputCount = input.Length;
		if (inputCount < MinVertices || inputCount > MaxVertices)
			return false;

		// Duplicated adjacent vertices create zero-length edges and make the
		// winding tests ambiguous.
		for (int i = 0; i < inputCount; i++)
		{
			int next = (i + 1) % inputCount;
			if ((input[next] - input[i]).LengthSquared <= PhysicsMath.Epsilon)
				return false;
		}

		// Shoelace signed area; positive is CCW. Zero area is degenerate.
		float doubleArea = 0.0f;
		for (int i = 0; i < inputCount; i++)
		{
			int next = (i + 1) % inputCount;
			doubleArea += Vector2D.Cross(input[i], input[next]);
		}

		if (Math.Abs(doubleArea) <= PhysicsMath.Epsilon)
			return false;

		bool reverse = doubleArea < 0.0f;

		shape.count = inputCount;
		for (int i = 0; i < inputCount; i++)
			shape.vertices[i] = reverse ? input[inputCount - 1 - i] : input[i];

		// Strict convexity: once wound CCW, every turn must be a left turn with a
		// strictly positive cross product. Zero is a collinear vertex and a
		// negative cross is a reflex vertex.
		for (int i = 0; i < inputCount; i++)
		{
			int next = (i + 1) % inputCount;
			int nextNext = (i + 2) % inputCount;
			Vector2D firstEdge = shape.vertices[next] - shape.vertices[i];
			Vector2D secondEdge = shape.vertices[nextNext] - shape.vertices[next];
			if (Vector2D.Cross(firstEdge, secondEdge) <= WindingEpsilon)
			{
				// Leave the output at its default so a failed call never hands back
				// a partially copied (and still "valid" looking) polygon.
				shape = default;
				return false;
			}
		}

		shape.restitution = restitution;
		shape.friction = friction;
		shape.radius = Math.Max(radius, 0.0f);

		// Outward normals: for CCW winding the right-hand perpendicular of each
		// edge points away from the interior.
		for (int i = 0; i < inputCount; i++)
		{
			int next = (i + 1) % inputCount;
			Vector2D edge = shape.vertices[next] - shape.vertices[i];
			shape.normals[i] = .(edge.y, -edge.x).Normalized;
		}

		return true;
	}

	public bool IsValid()
	{
		return count >= MinVertices && count <= MaxVertices;
	}

	public Vector2D GetNormal(int index)
	{
		return normals[index];
	}

	public float ComputeArea()
	{
		if (!IsValid())
			return 0.0f;

		float doubleArea = 0.0f;
		for (int i = 0; i < count; i++)
		{
			int next = (i + 1) % count;
			doubleArea += Vector2D.Cross(vertices[i], vertices[next]);
		}

		return 0.5f * doubleArea;
	}

	public Vector2D ComputeCentroid()
	{
		if (!IsValid())
			return .Zero;

		float doubleArea = 0.0f;
		float weightedX = 0.0f;
		float weightedY = 0.0f;

		for (int i = 0; i < count; i++)
		{
			int next = (i + 1) % count;
			Vector2D current = vertices[i];
			Vector2D following = vertices[next];
			float cross = Vector2D.Cross(current, following);

			doubleArea += cross;
			weightedX += (current.x + following.x) * cross;
			weightedY += (current.y + following.y) * cross;
		}

		if (Math.Abs(doubleArea) <= PhysicsMath.Epsilon)
			return .Zero;

		// 1 / (6 * area), with area = doubleArea / 2.
		float inverse = 1.0f / (3.0f * doubleArea);
		return .(weightedX * inverse, weightedY * inverse);
	}

	// Inertia about the polygon's own centroid. computed about the body origin
	// first, then shifted with the parallel axis theorem.
	public float ComputeInertia(float mass)
	{
		if (mass <= 0.0f || !IsValid())
			return 0.0f;

		float doubleArea = 0.0f;
		float secondMoment = 0.0f;

		for (int i = 0; i < count; i++)
		{
			int next = (i + 1) % count;
			Vector2D current = vertices[i];
			Vector2D following = vertices[next];
			float cross = Vector2D.Cross(current, following);

			doubleArea += cross;
			secondMoment += cross * (Vector2D.Dot(current, current)
				+ Vector2D.Dot(current, following)
				+ Vector2D.Dot(following, following));
		}

		if (doubleArea <= PhysicsMath.Epsilon)
			return 0.0f;

		// I_origin = m / (12 * area) * sum, and 12 * area = 6 * doubleArea.
		float aboutOrigin = mass * secondMoment / (6.0f * doubleArea);
		Vector2D centroid = ComputeCentroid();
		return Math.Max(aboutOrigin - mass * centroid.LengthSquared, 0.0f);
	}

	public AABB ComputeAABB(Vector2D bodyPosition, float rotation)
	{
		if (!IsValid())
			return .(bodyPosition, bodyPosition);

		float cos = PhysicsMath.Cos(rotation);
		float sin = PhysicsMath.Sin(rotation);

		Vector2D local = vertices[0];
		Vector2D first = bodyPosition + .(local.x * cos - local.y * sin, local.x * sin + local.y * cos);
		Vector2D min = first;
		Vector2D max = first;

		for (int i = 1; i < count; i++)
		{
			local = vertices[i];
			Vector2D world = bodyPosition + .(local.x * cos - local.y * sin, local.x * sin + local.y * cos);
			min = Vector2D.Min(min, world);
			max = Vector2D.Max(max, world);
		}

		return .(min - Vector2D(radius, radius), max + Vector2D(radius, radius));
	}
}
