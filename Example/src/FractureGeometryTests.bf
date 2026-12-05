using System;
using Stampede2D;
using Stampede2D.Colliders;

namespace Example;

public static class FractureGeometryTests
{
	private const double Tolerance = 0.00001;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;
		TestRectangle();
		TestVertexCuts();
		TestRejections();
		TestTranslatedCut();
		TestVertexCapacity();
		TestObliqueCuts();
		Console.WriteLine(scope $"fracture-geometry: {checks - failures}/{checks} checks passed");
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

	private static bool Near(double first, double second) => Math.Abs(first - second) <= Tolerance;

	private static bool SamePoint(Vector2D first, Vector2D second) => first.x == second.x && first.y == second.y;

	private static bool SameShape(PolygonShape first, PolygonShape second)
	{
		if (first.count != second.count || first.radius != second.radius ||
			first.friction != second.friction || first.restitution != second.restitution)
			return false;
		for (int i = 0; i < first.count; i++)
		{
			if (!SamePoint(first.vertices[i], second.vertices[i]) || !SamePoint(first.normals[i], second.normals[i]))
				return false;
		}
		return true;
	}

	private static PolygonShape Rectangle()
	{
		Vector2D[4] points = .(.(-2, -1), .(2, -1), .(2, 1), .(-2, 1));
		PolygonShape rectangle;
		Check(PolygonShape.TryCreate(points, out rectangle, 0.25f, 0.75f), "rectangle fixture");
		return rectangle;
	}

	private static double Side(Vector2D start, Vector2D end, Vector2D point) =>
		((double)end.x - start.x) * ((double)point.y - start.y) - ((double)end.y - start.y) * ((double)point.x - start.x);

	private static bool Contains(PolygonShape shape, Vector2D point)
	{
		for (int i = 0; i < shape.count; i++)
		{
			if (Side(shape.vertices[i], shape.vertices[(i + 1) % shape.count], point) < 0.0)
				return false;
		}
		return true;
	}

	private static bool Partition(PolygonShape negative, PolygonShape positive, Vector2D start, Vector2D end)
	{
		// Each convex child stays in its half-plane and shares the same chord
		// with opposite winding. All other vertices must lie off the chord.
		int negativeSeam = -1;
		int positiveSeam = -1;
		for (int i = 0; i < negative.count; i++)
		{
			Vector2D a = negative.vertices[i];
			Vector2D b = negative.vertices[(i + 1) % negative.count];
			if (Side(start, end, a) > Tolerance)
				return false;
			for (int j = 0; j < positive.count; j++)
			{
				if (SamePoint(a, positive.vertices[(j + 1) % positive.count]) && SamePoint(b, positive.vertices[j]))
				{
					if (negativeSeam != -1 || !Near(Side(start, end, a), 0) || !Near(Side(start, end, b), 0))
						return false;
					negativeSeam = i;
					positiveSeam = j;
				}
			}
		}
		for (int i = 0; i < positive.count; i++)
		{
			if (Side(start, end, positive.vertices[i]) < -Tolerance)
				return false;
		}
		return negativeSeam >= 0 && positiveSeam >= 0;
	}

	private static void TestRectangle()
	{
		let parent = Rectangle();
		Vector2D start = .(0.5f, -2);
		Vector2D end = .(0.5f, 2);
		PolygonShape negative, positive;
		Check(FractureGeometry.TrySplit(parent, start, end, out negative, out positive), "frozen cut succeeds");
		Check(negative.count == 4 && positive.count == 4 && Partition(negative, positive, start, end), "frozen cut shares a complementary chord");
		Check(Near(negative.ComputeArea(), 3) && Near(positive.ComputeArea(), 5), "unit-density masses match analytic rectangle areas");
		Vector2D firstCenter = negative.ComputeCentroid();
		Vector2D secondCenter = positive.ComputeCentroid();
		Check(Near(firstCenter.x, 1.25) && Near(firstCenter.y, 0) && Near(secondCenter.x, -0.75) && Near(secondCenter.y, 0), "analytic rectangle centroids");
		Check(Near(negative.ComputeInertia(3), 3 * (1.5 * 1.5 + 4) / 12)
			&& Near(positive.ComputeInertia(5), 5 * (2.5 * 2.5 + 4) / 12), "analytic rectangle centroidal inertias");
		Check(negative.radius == 0 && positive.radius == 0 && negative.restitution == parent.restitution
			&& positive.restitution == parent.restitution && negative.friction == parent.friction
			&& positive.friction == parent.friction, "both child colliders preserve material");

		PolygonShape reverseNegative, reversePositive;
		Check(FractureGeometry.TrySplit(parent, end, start, out reverseNegative, out reversePositive)
			&& SameShape(negative, reversePositive) && SameShape(positive, reverseNegative), "reversing the line swaps children exactly");
		PolygonShape beyondNegative, beyondPositive;
		Check(FractureGeometry.TrySplit(parent, .(0.5f, 4), .(0.5f, 5), out beyondNegative, out beyondPositive)
			&& SameShape(negative, beyondNegative) && SameShape(positive, beyondPositive), "endpoints define a line even outside the parent");
		PolygonShape lower, upper;
		Check(FractureGeometry.TrySplit(negative, .(-3, 0), .(3, 0), out lower, out upper)
			&& Near(lower.ComputeArea(), 1.5) && Near(upper.ComputeArea(), 1.5), "a child can be cut again");
		PolygonShape absent, alsoAbsent;
		Check(!FractureGeometry.TrySplit(negative, start, end, out absent, out alsoAbsent)
			&& absent.count == 0 && alsoAbsent.count == 0, "recutting the existing seam fails atomically");
	}

	private static void TestVertexCuts()
	{
		let parent = Rectangle();
		Vector2D start = .(-2, -1);
		Vector2D end = .(2, 1);
		PolygonShape negative, positive;
		Check(FractureGeometry.TrySplit(parent, start, end, out negative, out positive)
			&& negative.count == 3 && positive.count == 3 && Partition(negative, positive, start, end)
			&& Near(negative.ComputeArea(), 4) && Near(positive.ComputeArea(), 4), "a cut through two vertices emits each vertex once");
		Vector2D a = negative.ComputeCentroid();
		Vector2D b = positive.ComputeCentroid();
		Check(Near(a.x, 2.0 / 3) && Near(a.y, -1.0 / 3) && Near(b.x, -2.0 / 3) && Near(b.y, 1.0 / 3)
			&& Near(negative.ComputeInertia(4), 4 * (16.0 + 4) / 18)
			&& Near(positive.ComputeInertia(4), 4 * (16.0 + 4) / 18), "right-triangle centroids and inertias");
		end = .(2, 0);
		Check(FractureGeometry.TrySplit(parent, start, end, out negative, out positive)
			&& negative.count == 3 && positive.count == 4 && Partition(negative, positive, start, end)
			&& Near(negative.ComputeArea(), 2) && Near(positive.ComputeArea(), 6), "a cut through one vertex and an edge");
		Check(FractureGeometry.TrySplit(parent, .(-float.MaxValue, 0), .(float.MaxValue, 0), out negative, out positive)
			&& Near(negative.ComputeArea(), 4) && Near(positive.ComputeArea(), 4), "finite direction larger than float range");
	}

	private static void CheckRejected(PolygonShape parent, Vector2D start, Vector2D end, String label)
	{
		PolygonShape first = parent;
		PolygonShape second = parent;
		Check(!FractureGeometry.TrySplit(parent, start, end, out first, out second)
			&& SameShape(first, default) && SameShape(second, default), label);
	}

	private static void TestRejections()
	{
		let parent = Rectangle();
		CheckRejected(parent, .(3, 0), .(3, 1), "miss");
		CheckRejected(parent, .(0, -1), .(1, -1), "collinear with supporting edge");
		CheckRejected(parent, .(2, 1), .(3, 0), "vertex tangent");
		CheckRejected(parent, .Zero, .Zero, "coincident cut endpoints");
		CheckRejected(parent, .(float.NaN, 0), .(3, 0), "NaN cut endpoint");
		CheckRejected(parent, .Zero, .(float.PositiveInfinity, 0), "infinite cut endpoint");
		CheckRejected(parent, .(1.99f, 1), .(2, 0.99f), "sub-minimum triangle with valid edge lengths");
		PolygonShape tip, rest;
		Check(FractureGeometry.TrySplit(parent, .(1.98f, 1), .(2, 0.98f), out rest, out tip)
			&& Near(tip.ComputeArea(), 0.0002) && Near(tip.ComputeArea() + rest.ComputeArea(), 8), "triangle above minimum area");
		CheckRejected(parent, .(1.9999f, 1), .(2, -1), "above-minimum sliver with invalid short edge");

		var malformed = parent;
		malformed.radius = 0.1f;
		CheckRejected(malformed, .Zero, .(1, 0), "rounded parent");
		malformed = parent;
		malformed.count = PolygonShape.MaxVertices + 1;
		CheckRejected(malformed, .Zero, .(1, 0), "out-of-range count");
		malformed = parent;
		malformed.vertices[1] = parent.vertices[3];
		malformed.vertices[3] = parent.vertices[1];
		CheckRejected(malformed, .Zero, .(1, 0), "clockwise parent");
		malformed = parent;
		malformed.vertices[1] = parent.vertices[2];
		malformed.vertices[2] = parent.vertices[1];
		CheckRejected(malformed, .Zero, .(1, 0), "self-intersection");
		malformed = parent;
		malformed.vertices[2] = .(0, -0.5f);
		CheckRejected(malformed, .Zero, .(1, 0), "concave parent");
		malformed.vertices[2] = .(float.NaN, -0.5f);
		CheckRejected(malformed, .Zero, .(1, 0), "nonfinite parent vertex");
		Check(SameShape(parent, Rectangle()), "failed cuts leave input geometry and material intact");
	}

	private static void TestTranslatedCut()
	{
		const float offset = 1048576;
		Vector2D[4] points = .(.(offset - 2, -1), .(offset + 2, -1), .(offset + 2, 1), .(offset - 2, 1));
		PolygonShape parent, negative, positive;
		Check(PolygonShape.TryCreate(points, out parent), "translated fixture");
		Check(FractureGeometry.TrySplit(parent, .(offset + 0.5f, -2), .(offset + 0.5f, 2), out negative, out positive)
			&& Near(negative.ComputeArea(), 3) && Near(positive.ComputeArea(), 5), "representable translated cut");
		CheckRejected(parent, .(offset, -2), .(offset + 0.375f, 2), "reject crossings whose float rounding exceeds the area allowance");
	}

	private static void TestVertexCapacity()
	{
		Vector2D[PolygonShape.MaxVertices] points = .();
		for (int i = 0; i < points.Count; i++)
		{
			float angle = (float)i * 2 * Math.PI_f / (float)points.Count;
			points[i] = .(Math.Cos(angle), Math.Sin(angle));
		}
		PolygonShape parent;
		Check(PolygonShape.TryCreate(points, out parent), "64-vertex fixture");
		float x = (points[0].x + points[1].x) * 0.5f;
		CheckRejected(parent, .(x, -1), .(x, 1), "reject a cut producing a 65-vertex fragment");
		Vector2D start = Vector2D.Lerp(points[63], points[0], 0.5f);
		Vector2D end = points[1];
		PolygonShape negative, positive;
		Check(FractureGeometry.TrySplit(parent, start, end, out negative, out positive)
			&& negative.count == 3 && positive.count == 64 && Partition(negative, positive, start, end)
			&& Near(negative.ComputeArea() + positive.ComputeArea(), parent.ComputeArea()), "accept a cut producing exactly 64 vertices");
	}

	private static void TestObliqueCuts()
	{
		Vector2D[6] points = .(.(-2, 0), .(-1, -2), .(1, -2), .(3, 0), .(1, 2), .(-1, 1));
		PolygonShape parent;
		Check(PolygonShape.TryCreate(points, out parent), "oblique fixture");
		Vector2D parentCenter = parent.ComputeCentroid();
		double parentArea = parent.ComputeArea();
		double parentInertia = parent.ComputeInertia((float)parentArea);
		for (int i = 0; i < 32; i++)
		{
			float angle = (float)i * Math.PI_f / 16;
			Vector2D start = .(0.125f, 0.25f);
			Vector2D end = start + Vector2D(Math.Cos(angle), Math.Sin(angle));
			PolygonShape negative, positive;
			bool split = FractureGeometry.TrySplit(parent, start, end, out negative, out positive);
			Check(split && Partition(negative, positive, start, end), scope $"oblique cut {i} has two separated sides and a shared seam");
			if (!split)
				continue;

			float areaA = negative.ComputeArea();
			float areaB = positive.ComputeArea();
			Vector2D a = negative.ComputeCentroid() - parentCenter;
			Vector2D b = positive.ComputeCentroid() - parentCenter;
			double combinedInertia = (double)negative.ComputeInertia(areaA) + positive.ComputeInertia(areaB)
				+ (double)areaA * a.LengthSquared + (double)areaB * b.LengthSquared;
			Check(Math.Abs(areaA + (double)areaB - parentArea) <= Tolerance * parentArea
				&& Near((a.x * (double)areaA + b.x * (double)areaB) / parentArea, 0)
				&& Near((a.y * (double)areaA + b.y * (double)areaB) / parentArea, 0)
				&& Math.Abs(combinedInertia - parentInertia) <= Tolerance * parentInertia,
				scope $"oblique cut {i} conserves area, centroid and polar moment");

			bool covered = true;
			for (int row = 0; row < 16; row++)
			{
				for (int column = 0; column < 20; column++)
				{
					Vector2D sample = .(-2 + 0.25f * column + 0.03125f, -2 + 0.25f * row + 0.0625f);
					if (Math.Abs(Side(start, end, sample)) <= Tolerance)
						continue;
					int covering = (Contains(negative, sample) ? 1 : 0) + (Contains(positive, sample) ? 1 : 0);
					covered &= covering == (Contains(parent, sample) ? 1 : 0);
				}
			}
			Check(covered, scope $"oblique cut {i} partitions the sampled interior and exterior");
		}
	}
}
