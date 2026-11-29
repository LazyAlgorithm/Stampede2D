using System;
using Stampede2D.Globals;

namespace Stampede2D.Colliders;

// Strictly convex polygon primitive. Vertices are body-local and stored in
// counter-clockwise order; TryCreate enforces that invariant (a clockwise input
// is auto-reversed) and precomputes one outward unit normal per edge so the
// narrowphase and the SAT test never recompute them.
public struct PolygonShape
{
	public const int MaxVertices = 8;
	public const int MinVertices = 3;

	// Strict convexity rejects any collinear triple. The tolerance keeps float
	// noise on unit-scale shapes from creating false rejections.
	private const float WindingEpsilon = 0.000001f;

	public int count;
	public nVector2[MaxVertices] vertices;
	public nVector2[MaxVertices] normals;
	public float restitution;
	public float friction;

	// Validates and copies the caller's vertices. Returns false (and leaves shape
	// at its default) for degenerate, non-convex, duplicated or oversized input;
	// clockwise input is accepted and rewound to CCW.
	public static bool TryCreate(Span<nVector2> input, out PolygonShape shape, float restitution = 0.5f, float friction = 0.4f)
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
			doubleArea += nVector2.Cross(input[i], input[next]);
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
			nVector2 firstEdge = shape.vertices[next] - shape.vertices[i];
			nVector2 secondEdge = shape.vertices[nextNext] - shape.vertices[next];
			if (nVector2.Cross(firstEdge, secondEdge) <= WindingEpsilon)
			{
				// Leave the output at its default so a failed call never hands back
				// a partially copied (and still "valid" looking) polygon.
				shape = default;
				return false;
			}
		}

		shape.restitution = restitution;
		shape.friction = friction;

		// Outward normals: for CCW winding the right-hand perpendicular of each
		// edge points away from the interior.
		for (int i = 0; i < inputCount; i++)
		{
			int next = (i + 1) % inputCount;
			nVector2 edge = shape.vertices[next] - shape.vertices[i];
			shape.normals[i] = .(edge.y, -edge.x).Normalized;
		}

		return true;
	}

	public bool IsValid()
	{
		return count >= MinVertices && count <= MaxVertices;
	}

	public nVector2 GetNormal(int index)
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
			doubleArea += nVector2.Cross(vertices[i], vertices[next]);
		}

		return 0.5f * doubleArea;
	}

	public nVector2 ComputeCentroid()
	{
		if (!IsValid())
			return .Zero;

		float doubleArea = 0.0f;
		float weightedX = 0.0f;
		float weightedY = 0.0f;

		for (int i = 0; i < count; i++)
		{
			int next = (i + 1) % count;
			nVector2 current = vertices[i];
			nVector2 following = vertices[next];
			float cross = nVector2.Cross(current, following);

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
			nVector2 current = vertices[i];
			nVector2 following = vertices[next];
			float cross = nVector2.Cross(current, following);

			doubleArea += cross;
			secondMoment += cross * (nVector2.Dot(current, current)
				+ nVector2.Dot(current, following)
				+ nVector2.Dot(following, following));
		}

		if (doubleArea <= PhysicsMath.Epsilon)
			return 0.0f;

		// I_origin = m / (12 * area) * sum, and 12 * area = 6 * doubleArea.
		float aboutOrigin = mass * secondMoment / (6.0f * doubleArea);
		nVector2 centroid = ComputeCentroid();
		return Math.Max(aboutOrigin - mass * centroid.LengthSquared, 0.0f);
	}

	public AABB ComputeAABB(nVector2 bodyPosition, float rotation)
	{
		if (!IsValid())
			return .(bodyPosition, bodyPosition);

		float cos = PhysicsMath.Cos(rotation);
		float sin = PhysicsMath.Sin(rotation);

		nVector2 local = vertices[0];
		nVector2 first = bodyPosition + .(local.x * cos - local.y * sin, local.x * sin + local.y * cos);
		nVector2 min = first;
		nVector2 max = first;

		for (int i = 1; i < count; i++)
		{
			local = vertices[i];
			nVector2 world = bodyPosition + .(local.x * cos - local.y * sin, local.x * sin + local.y * cos);
			min = nVector2.Min(min, world);
			max = nVector2.Max(max, world);
		}

		return .(min, max);
	}
}
