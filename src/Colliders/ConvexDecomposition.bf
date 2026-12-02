using System;
using System.Collections;
using Stampede2D.Globals;

namespace Stampede2D.Colliders;

// Splits a simple (non-self-intersecting) polygon outline into convex pieces:
// ear clipping into triangles, then Hertel-Mehlhorn merging of neighbouring
// pieces while they stay strictly convex and within PolygonShape.MaxVertices.
// Every scan runs in index order, so the result is deterministic. Setup-time
// helper (it allocates); use the pieces as compound polygon colliders.
public static class ConvexDecomposition
{
	private const float Eps = 0.000001f;

	// Appends the convex pieces to `pieces`. Returns false for fewer than 3
	// usable points or an outline that cannot be triangulated (self-intersecting).
	public static bool Decompose(Span<Vector2D> points, List<PolygonShape> pieces, float restitution = 0.5f, float friction = 0.4f)
	{
		List<Vector2D> pts = scope .(points.Length);
		for (let point in points)
			pts.Add(point);

		float doubleArea = 0.0f;
		for (int i = 0; i < pts.Count; i++)
			doubleArea += Vector2D.Cross(pts[i], pts[(i + 1) % pts.Count]);
		if (doubleArea < 0.0f)
		{
			for (int i = 0; i < pts.Count / 2; i++)
			{
				Vector2D swap = pts[i];
				pts[i] = pts[pts.Count - 1 - i];
				pts[pts.Count - 1 - i] = swap;
			}
		}

		// Drop duplicate and collinear vertices so every ring vertex is a real corner.
		bool removed = true;
		while (removed && pts.Count >= 3)
		{
			removed = false;
			for (int i = 0; i < pts.Count; i++)
			{
				Vector2D prev = pts[(i + pts.Count - 1) % pts.Count];
				Vector2D next = pts[(i + 1) % pts.Count];
				if ((pts[i] - prev).LengthSquared <= PhysicsMath.Epsilon || Math.Abs(Vector2D.Cross(pts[i] - prev, next - pts[i])) <= Eps)
				{
					pts.RemoveAt(i);
					removed = true;
					break;
				}
			}
		}
		if (pts.Count < 3)
			return false;

		List<List<int>> polys = scope .();
		defer { for (let poly in polys) delete poly; }

		// Ear clipping.
		List<int> ring = scope .();
		for (int i = 0; i < pts.Count; i++)
			ring.Add(i);
		while (ring.Count > 3)
		{
			bool clipped = false;
			for (int i = 0; i < ring.Count && !clipped; i++)
			{
				int a = ring[(i + ring.Count - 1) % ring.Count];
				int b = ring[i];
				int c = ring[(i + 1) % ring.Count];
				if (Vector2D.Cross(pts[b] - pts[a], pts[c] - pts[b]) <= Eps)
					continue;

				bool isEar = true;
				for (let other in ring)
				{
					if (other == a || other == b || other == c)
						continue;
					Vector2D p = pts[other];
					if (Vector2D.Cross(pts[b] - pts[a], p - pts[a]) >= -Eps
						&& Vector2D.Cross(pts[c] - pts[b], p - pts[b]) >= -Eps
						&& Vector2D.Cross(pts[a] - pts[c], p - pts[c]) >= -Eps)
					{
						isEar = false;
						break;
					}
				}
				if (!isEar)
					continue;

				List<int> triangle = new .();
				triangle.Add(a);
				triangle.Add(b);
				triangle.Add(c);
				polys.Add(triangle);
				ring.RemoveAt(i);
				clipped = true;
			}
			if (!clipped)
				return false;
		}
		List<int> last = new .();
		for (let index in ring)
			last.Add(index);
		polys.Add(last);

		// Hertel-Mehlhorn: merge across a shared edge while both joints stay convex.
		bool merged = true;
		while (merged)
		{
			merged = false;
			for (int p = 0; p < polys.Count && !merged; p++)
			{
				for (int q = p + 1; q < polys.Count && !merged; q++)
					merged = TryMerge(pts, polys, p, q);
			}
		}

		for (let poly in polys)
		{
			Vector2D[PolygonShape.MaxVertices] corners = default;
			for (int i = 0; i < poly.Count; i++)
				corners[i] = pts[poly[i]];
			PolygonShape shape;
			if (!PolygonShape.TryCreate(Span<Vector2D>(&corners[0], poly.Count), out shape, restitution, friction))
				return false;
			pieces.Add(shape);
		}
		return true;
	}

	private static bool TryMerge(List<Vector2D> pts, List<List<int>> polys, int p, int q)
	{
		List<int> polyP = polys[p];
		List<int> polyQ = polys[q];
		int np = polyP.Count;
		int nq = polyQ.Count;
		if (np + nq - 2 > PolygonShape.MaxVertices)
			return false;

		for (int i = 0; i < np; i++)
		{
			int a = polyP[i];
			int b = polyP[(i + 1) % np];
			for (int j = 0; j < nq; j++)
			{
				if (polyQ[j] != b || polyQ[(j + 1) % nq] != a)
					continue;

				Vector2D prevA = pts[polyP[(i + np - 1) % np]];
				Vector2D nextA = pts[polyQ[(j + 2) % nq]];
				Vector2D prevB = pts[polyQ[(j + nq - 1) % nq]];
				Vector2D nextB = pts[polyP[(i + 2) % np]];
				if (Vector2D.Cross(pts[a] - prevA, nextA - pts[a]) <= Eps
					|| Vector2D.Cross(pts[b] - prevB, nextB - pts[b]) <= Eps)
					return false;

				List<int> result = new .();
				for (int k = 1; k <= np; k++)
					result.Add(polyP[(i + k) % np]);
				for (int k = 2; k < nq; k++)
					result.Add(polyQ[(j + k) % nq]);

				polys[p] = result;
				polys.RemoveAt(q);
				delete polyP;
				delete polyQ;
				return true;
			}
		}
		return false;
	}
}
