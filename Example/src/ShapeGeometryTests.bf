using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;

namespace Example;

// Headless checks for the capsule, polygon, segment and chain primitives. Run
// with `Example --test-shapes-geometry`; no window is created.
public static class ShapeGeometryTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestPolygonWindingAndValidation();
		TestPolygonMassProperties();
		TestCapsuleGeometry();
		TestSegmentAndChainGeometry();
		TestStorageWiring();
		TestNewShapeSnapshotRoundTrip();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	private static void TestPolygonWindingAndValidation()
	{
		// A CCW unit square is accepted as-is and gets outward edge normals.
		nVector2[4] ccw = .(.(0.0f, 0.0f), .(1.0f, 0.0f), .(1.0f, 1.0f), .(0.0f, 1.0f));
		PolygonShape polygon;
		Check(PolygonShape.TryCreate(Span<nVector2>(&ccw[0], 4), out polygon), "CCW square is accepted");
		Check(polygon.count == 4, "CCW square keeps four vertices");
		CheckNear(polygon.ComputeArea(), 1.0f, 0.00001f, "CCW square area");
		CheckNear(polygon.normals[0].x, 0.0f, 0.00001f, "bottom edge normal x");
		CheckNear(polygon.normals[0].y, -1.0f, 0.00001f, "bottom edge normal y");
		CheckNear(polygon.normals[1].x, 1.0f, 0.00001f, "right edge normal x");
		CheckNear(polygon.normals[1].y, 0.0f, 0.00001f, "right edge normal y");
		CheckNear(polygon.normals[2].x, 0.0f, 0.00001f, "top edge normal x");
		CheckNear(polygon.normals[2].y, 1.0f, 0.00001f, "top edge normal y");
		CheckNear(polygon.normals[3].x, -1.0f, 0.00001f, "left edge normal x");
		CheckNear(polygon.normals[3].y, 0.0f, 0.00001f, "left edge normal y");

		// A clockwise square is auto-reversed into CCW order.
		nVector2[4] clockwise = .(.(0.0f, 0.0f), .(0.0f, 1.0f), .(1.0f, 1.0f), .(1.0f, 0.0f));
		PolygonShape wound;
		Check(PolygonShape.TryCreate(Span<nVector2>(&clockwise[0], 4), out wound), "CW square is accepted");
		Check(wound.ComputeArea() > 0.9999f, "CW input is rewound to CCW");
		CheckNear(wound.ComputeCentroid().x, 0.5f, 0.00001f, "rewound square centroid x");
		CheckNear(wound.ComputeCentroid().y, 0.5f, 0.00001f, "rewound square centroid y");
		CheckNear(wound.normals[0].x, 1.0f, 0.00001f, "rewound first edge normal x");
		CheckNear(wound.normals[0].y, 0.0f, 0.00001f, "rewound first edge normal y");

		// Non-convex, oversized, collinear, duplicated and degenerate polygons
		// are all rejected and leave the output untouched.
		nVector2[6] concave = .(.(0.0f, 0.0f), .(2.0f, 0.0f), .(2.0f, 1.0f), .(1.0f, 1.0f), .(1.0f, 2.0f), .(0.0f, 2.0f));
		PolygonShape rejected;
		Check(!PolygonShape.TryCreate(Span<nVector2>(&concave[0], 6), out rejected), "concave polygon is rejected");
		Check(!rejected.IsValid(), "rejected polygon stays invalid");

		nVector2[9] oversized = .(
			.(0.0f, 0.0f), .(1.0f, 0.0f), .(2.0f, 0.0f), .(3.0f, 0.0f), .(4.0f, 0.0f),
			.(5.0f, 0.0f), .(6.0f, 0.0f), .(7.0f, 0.0f), .(8.0f, 1.0f));
		Check(!PolygonShape.TryCreate(Span<nVector2>(&oversized[0], 9), out rejected), "more than eight vertices is rejected");

		nVector2[5] collinear = .(.(0.0f, 0.0f), .(0.5f, 0.0f), .(1.0f, 0.0f), .(1.0f, 1.0f), .(0.0f, 1.0f));
		Check(!PolygonShape.TryCreate(Span<nVector2>(&collinear[0], 5), out rejected), "collinear vertex is rejected");

		nVector2[4] duplicated = .(.(0.0f, 0.0f), .(1.0f, 0.0f), .(1.0f, 1.0f), .(1.0f, 1.0f));
		Check(!PolygonShape.TryCreate(Span<nVector2>(&duplicated[0], 4), out rejected), "duplicate vertex is rejected");

		nVector2[3] degenerate = .(.(0.0f, 0.0f), .(1.0f, 0.0f), .(2.0f, 0.0f));
		Check(!PolygonShape.TryCreate(Span<nVector2>(&degenerate[0], 3), out rejected), "zero-area polygon is rejected");
	}

	private static void TestPolygonMassProperties()
	{
		nVector2[4] square = .(.(0.0f, 0.0f), .(1.0f, 0.0f), .(1.0f, 1.0f), .(0.0f, 1.0f));
		PolygonShape polygon;
		Check(PolygonShape.TryCreate(Span<nVector2>(&square[0], 4), out polygon), "square polygon for mass checks");

		// Solid square: I = m * (w^2 + h^2) / 12 = m / 6 for a unit square.
		CheckNear(polygon.ComputeInertia(1.0f), 1.0f / 6.0f, 0.000001f, "unit square inertia");
		CheckNear(polygon.ComputeInertia(6.0f), 1.0f, 0.000001f, "polygon inertia scales with mass");
		CheckNear(polygon.ComputeCentroid().x, 0.5f, 0.000001f, "unit square centroid x");
		CheckNear(polygon.ComputeCentroid().y, 0.5f, 0.000001f, "unit square centroid y");

		AABB flat = polygon.ComputeAABB(.(2.0f, 3.0f), 0.0f);
		CheckNear(flat.min.x, 2.0f, 0.00001f, "polygon AABB min x");
		CheckNear(flat.min.y, 3.0f, 0.00001f, "polygon AABB min y");
		CheckNear(flat.max.x, 3.0f, 0.00001f, "polygon AABB max x");
		CheckNear(flat.max.y, 4.0f, 0.00001f, "polygon AABB max y");

		AABB quarter = polygon.ComputeAABB(.(2.0f, 3.0f), Math.PI_f * 0.5f);
		CheckNear(quarter.min.x, 1.0f, 0.0001f, "rotated polygon AABB min x");
		CheckNear(quarter.min.y, 3.0f, 0.0001f, "rotated polygon AABB min y");
		CheckNear(quarter.max.x, 2.0f, 0.0001f, "rotated polygon AABB max x");
		CheckNear(quarter.max.y, 4.0f, 0.0001f, "rotated polygon AABB max y");

		// Inertia is reported about the centroid, so translating the vertices
		// must not change it.
		nVector2[4] translated = .(.(5.0f, 7.0f), .(6.0f, 7.0f), .(6.0f, 8.0f), .(5.0f, 8.0f));
		PolygonShape moved;
		Check(PolygonShape.TryCreate(Span<nVector2>(&translated[0], 4), out moved), "translated square is accepted");
		CheckNear(moved.ComputeCentroid().x, 5.5f, 0.00001f, "translated square centroid x");
		CheckNear(moved.ComputeCentroid().y, 7.5f, 0.00001f, "translated square centroid y");
		CheckNear(moved.ComputeInertia(1.0f), 1.0f / 6.0f, 0.00001f, "polygon inertia is translation invariant");

		// Right triangle with unit legs: I = m * (a^2 + b^2) / 18 = 1/9.
		nVector2[3] triangle = .(.(0.0f, 0.0f), .(1.0f, 0.0f), .(0.0f, 1.0f));
		PolygonShape rightTriangle;
		Check(PolygonShape.TryCreate(Span<nVector2>(&triangle[0], 3), out rightTriangle), "triangle is accepted");
		CheckNear(rightTriangle.ComputeArea(), 0.5f, 0.00001f, "triangle area");
		CheckNear(rightTriangle.ComputeCentroid().x, 1.0f / 3.0f, 0.00001f, "triangle centroid x");
		CheckNear(rightTriangle.ComputeCentroid().y, 1.0f / 3.0f, 0.00001f, "triangle centroid y");
		CheckNear(rightTriangle.ComputeInertia(1.0f), 1.0f / 9.0f, 0.00001f, "triangle inertia");
	}

	private static void TestCapsuleGeometry()
	{
		CapsuleShape capsule = .(.( -1.0f, 0.0f), .(1.0f, 0.0f), 0.5f, 0.6f, 0.4f);

		// Area: 2rL rectangle plus two half discs.
		CheckNear(capsule.ComputeArea(), 2.0f + Math.PI_f * 0.25f, 0.00001f, "capsule area");
		CheckNear(capsule.GetCenter().x, 0.0f, 0.00001f, "capsule centroid x");
		CheckNear(capsule.GetCenter().y, 0.0f, 0.00001f, "capsule centroid y");
		CheckNear(capsule.Length, 2.0f, 0.00001f, "capsule length");
		CheckNear(capsule.HalfLength, 1.0f, 0.00001f, "capsule half length");

		// Analytic inertia about the midpoint (rectangle + two half discs).
		CheckNear(capsule.ComputeInertia(1.0f), 0.736074f, 0.0001f, "capsule inertia");

		// Zero-length capsule degenerates to a solid disc.
		CapsuleShape disc = .(.Zero, .Zero, 0.5f);
		CheckNear(disc.ComputeArea(), Math.PI_f * 0.25f, 0.00001f, "disc capsule area");
		CheckNear(disc.ComputeInertia(2.0f), 0.25f, 0.00001f, "disc capsule inertia is 0.5 m r^2");

		// AABB of the rotated endpoints expanded by the radius.
		AABB flat = capsule.ComputeAABB(.(2.0f, 3.0f), 0.0f);
		CheckNear(flat.min.x, 0.5f, 0.00001f, "capsule AABB min x");
		CheckNear(flat.min.y, 2.5f, 0.00001f, "capsule AABB min y");
		CheckNear(flat.max.x, 3.5f, 0.00001f, "capsule AABB max x");
		CheckNear(flat.max.y, 3.5f, 0.00001f, "capsule AABB max y");

		AABB quarter = capsule.ComputeAABB(.(2.0f, 3.0f), Math.PI_f * 0.5f);
		CheckNear(quarter.min.x, 1.5f, 0.0001f, "rotated capsule AABB min x");
		CheckNear(quarter.min.y, 1.5f, 0.0001f, "rotated capsule AABB min y");
		CheckNear(quarter.max.x, 2.5f, 0.0001f, "rotated capsule AABB max x");
		CheckNear(quarter.max.y, 4.5f, 0.0001f, "rotated capsule AABB max y");

		CapsuleShape offsetCapsule = CapsuleShape.FromCenterHalfLength(.(-2.0f, 0.0f), 1.0f, 0.5f);
		CheckNear(offsetCapsule.p1.x, -3.0f, 0.00001f, "offset capsule first endpoint");
		CheckNear(offsetCapsule.p2.x, -1.0f, 0.00001f, "offset capsule second endpoint");
	}

	private static void TestSegmentAndChainGeometry()
	{
		SegmentShape segment = .(.(0.0f, 0.0f), .(2.0f, 1.0f));
		CheckNear(segment.ComputeArea(), 0.0f, 0.000001f, "segment has no area");
		CheckNear(segment.ComputeInertia(5.0f), 0.0f, 0.000001f, "segment has no inertia");
		CheckNear(segment.GetCenter().x, 1.0f, 0.00001f, "segment centroid x");
		CheckNear(segment.GetCenter().y, 0.5f, 0.00001f, "segment centroid y");

		AABB flat = segment.ComputeAABB(.(1.0f, 1.0f), 0.0f);
		CheckNear(flat.min.x, 1.0f, 0.00001f, "segment AABB min x");
		CheckNear(flat.min.y, 1.0f, 0.00001f, "segment AABB min y");
		CheckNear(flat.max.x, 3.0f, 0.00001f, "segment AABB max x");
		CheckNear(flat.max.y, 2.0f, 0.00001f, "segment AABB max y");

		AABB quarter = segment.ComputeAABB(.(1.0f, 1.0f), Math.PI_f * 0.5f);
		CheckNear(quarter.min.x, 0.0f, 0.0001f, "rotated segment AABB min x");
		CheckNear(quarter.min.y, 1.0f, 0.0001f, "rotated segment AABB min y");
		CheckNear(quarter.max.x, 1.0f, 0.0001f, "rotated segment AABB max x");
		CheckNear(quarter.max.y, 3.0f, 0.0001f, "rotated segment AABB max y");

		List<nVector2> vertices = scope .();
		vertices.Add(.(0.0f, 0.0f));
		vertices.Add(.(1.0f, 0.0f));
		vertices.Add(.(1.0f, 1.0f));

		ChainShape chain = .(vertices, 0, 3, false);
		Check(chain.SegmentCount == 2, "open chain has two segments");
		CheckNear(chain.ComputeArea(), 0.0f, 0.000001f, "chain has no area");
		CheckNear(chain.ComputeInertia(1.0f), 0.0f, 0.000001f, "chain has no inertia");

		AABB chainAABB = chain.ComputeAABB(.Zero, 0.0f);
		CheckNear(chainAABB.min.x, 0.0f, 0.00001f, "chain AABB min x");
		CheckNear(chainAABB.min.y, 0.0f, 0.00001f, "chain AABB min y");
		CheckNear(chainAABB.max.x, 1.0f, 0.00001f, "chain AABB max x");
		CheckNear(chainAABB.max.y, 1.0f, 0.00001f, "chain AABB max y");

		AABB movedChain = chain.ComputeAABB(.(10.0f, 5.0f), 0.0f);
		CheckNear(movedChain.min.x, 10.0f, 0.00001f, "translated chain AABB min x");
		CheckNear(movedChain.max.y, 6.0f, 0.00001f, "translated chain AABB max y");

		AABB rotatedChain = chain.ComputeAABB(.Zero, Math.PI_f * 0.5f);
		CheckNear(rotatedChain.min.x, -1.0f, 0.0001f, "rotated chain AABB min x");
		CheckNear(rotatedChain.min.y, 0.0f, 0.0001f, "rotated chain AABB min y");
		CheckNear(rotatedChain.max.x, 0.0f, 0.0001f, "rotated chain AABB max x");
		CheckNear(rotatedChain.max.y, 1.0f, 0.0001f, "rotated chain AABB max y");

		ChainShape loopChain = .(vertices, 0, 3, true);
		Check(loopChain.SegmentCount == 3, "loop chain closes the last segment");
	}

	private static void TestStorageWiring()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		// Dynamic body with a polygon square of side 1 centred at (2, 0).
		Rigidbody body = world.AddBody(.Zero, mass: 2.0f);
		nVector2[4] square = .(.(1.5f, -0.5f), .(2.5f, -0.5f), .(2.5f, 0.5f), .(1.5f, 0.5f));
		ShapeId polygonShape = body.AddPolygonShape(Span<nVector2>(&square[0], 4));

		Check(polygonShape.IsValid, "polygon shape is created through Rigidbody");
		Check(world.IsShapeValid(polygonShape), "polygon shape is live in storage");
		Check(body.shapeCount == 1, "body owns the polygon shape");
		CheckNear(body.mass, 2.0f, 0.000001f, "polygon body mass is preserved");
		CheckNear(body.centerOfMass.x, 2.0f, 0.0001f, "polygon body center of mass x");
		CheckNear(body.centerOfMass.y, 0.0f, 0.0001f, "polygon body center of mass y");

		// I = I_cm + m * d^2 = (1/6) * 2 * 1 + 2 * 4.
		CheckNear(body.inertia, 25.0f / 3.0f, 0.0001f, "polygon body inertia uses parallel axis theorem");

		AABB polygonAABB = body.GetAABB();
		CheckNear(polygonAABB.min.x, 1.5f, 0.0001f, "polygon body AABB min x");
		CheckNear(polygonAABB.min.y, -0.5f, 0.0001f, "polygon body AABB min y");
		CheckNear(polygonAABB.max.x, 2.5f, 0.0001f, "polygon body AABB max x");
		CheckNear(polygonAABB.max.y, 0.5f, 0.0001f, "polygon body AABB max y");

		// Add a capsule at (-2, 0) and verify the compound mass data.
		ShapeId capsuleShape = body.AddCapsuleShape(1.0f, 0.5f, offset: .(-2.0f, 0.0f));
		Check(capsuleShape.IsValid, "capsule shape is created through Rigidbody");
		Check(body.shapeCount == 2, "body now owns two shapes");
		CheckNear(body.mass, 2.0f, 0.000001f, "compound body mass is preserved");

		float polygonArea = 1.0f;
		float capsuleArea = 2.0f * 0.5f * 2.0f + Math.PI_f * 0.25f;
		float polygonMass = 2.0f * polygonArea / (polygonArea + capsuleArea);
		float capsuleMass = 2.0f - polygonMass;

		CheckNear(body.centerOfMass.x, (polygonMass * 2.0f + capsuleMass * -2.0f) / 2.0f, 0.0001f, "compound center of mass x");

		CapsuleShape capsuleMassData = .(.( -3.0f, 0.0f), .(-1.0f, 0.0f), 0.5f);
		float expectedInertia = polygonMass * (1.0f / 6.0f) + polygonMass * 4.0f
			+ capsuleMassData.ComputeInertia(capsuleMass) + capsuleMass * 4.0f;
		CheckNear(body.inertia, expectedInertia, 0.0001f, "compound inertia combines polygon and capsule");

		AABB compoundAABB = body.GetAABB();
		CheckNear(compoundAABB.min.x, -3.5f, 0.0001f, "compound AABB min x");
		CheckNear(compoundAABB.min.y, -0.5f, 0.0001f, "compound AABB min y");
		CheckNear(compoundAABB.max.x, 2.5f, 0.0001f, "compound AABB max x");
		CheckNear(compoundAABB.max.y, 0.5f, 0.0001f, "compound AABB max y");

		// A concave polygon is rejected at the creation API and never attaches.
		int shapeCountBefore = body.shapeCount;
		nVector2[6] concave = .(.(0.0f, 0.0f), .(2.0f, 0.0f), .(2.0f, 1.0f), .(1.0f, 1.0f), .(1.0f, 2.0f), .(0.0f, 2.0f));
		ShapeId rejected = body.AddPolygonShape(Span<nVector2>(&concave[0], 6));
		Check(!rejected.IsValid, "concave polygon is rejected by the creation API");
		Check(body.shapeCount == shapeCountBefore, "rejected polygon does not attach to the body");

		// Capsule-only body inertia matches the primitive's own mass data.
		Rigidbody capsuleBody = world.AddBody(.Zero, mass: 3.0f);
		Check(capsuleBody.AddCapsuleShape(1.0f, 0.5f).IsValid, "capsule-only body accepts its shape");
		CheckNear(capsuleBody.inertia, capsuleMassData.ComputeInertia(3.0f), 0.0001f, "capsule-only body inertia");

		// Static terrain built from a chain and a segment.
		Rigidbody terrain = world.AddBody(.Zero, mass: 1.0f, isStatic: true);
		List<nVector2> chainVertices = scope .();
		chainVertices.Add(.(0.0f, 0.0f));
		chainVertices.Add(.(1.0f, 0.0f));
		chainVertices.Add(.(1.0f, 1.0f));

		ShapeId chainShape = terrain.AddChainShape(chainVertices);
		Check(chainShape.IsValid, "chain shape is created through Rigidbody");
		Check(world.IsShapeValid(chainShape), "chain shape is live in storage");
		Check(terrain.AddSegmentShape(.(-1.0f, -1.0f), .(1.0f, -1.0f)).IsValid, "segment shape is created through Rigidbody");
		Check(terrain.shapeCount == 2, "terrain owns the chain and segment");

		AABB terrainAABB = terrain.GetAABB();
		CheckNear(terrainAABB.min.x, -1.0f, 0.0001f, "terrain AABB min x");
		CheckNear(terrainAABB.min.y, -1.0f, 0.0001f, "terrain AABB min y");
		CheckNear(terrainAABB.max.x, 1.0f, 0.0001f, "terrain AABB max x");
		CheckNear(terrainAABB.max.y, 1.0f, 0.0001f, "terrain AABB max y");
	}

	// The P1c snapshot format now carries the four new pools too; a rollback must
	// restore them (and the chain's vertex-pool reference) bit-for-bit.
	private static void TestNewShapeSnapshotRoundTrip()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, mass: 2.0f);
		nVector2[4] square = .(.(1.5f, -0.5f), .(2.5f, -0.5f), .(2.5f, 0.5f), .(1.5f, 0.5f));
		body.AddPolygonShape(Span<nVector2>(&square[0], 4));
		body.AddCapsuleShape(1.0f, 0.5f, offset: .(-2.0f, 0.0f));

		Rigidbody terrain = world.AddBody(.Zero, mass: 1.0f, isStatic: true);
		List<nVector2> chainVertices = scope .();
		chainVertices.Add(.(0.0f, 0.0f));
		chainVertices.Add(.(1.0f, 0.0f));
		chainVertices.Add(.(1.0f, 1.0f));
		terrain.AddChainShape(chainVertices, loop: true);
		terrain.AddSegmentShape(.(-1.0f, -1.0f), .(1.0f, -1.0f));

		uint64 before = world.ComputeStateHash();
		world.SaveSnapshot();

		// Mutate the world, then roll back and require an identical state hash.
		body.Destroy();
		Check(world.ComputeStateHash() != before, "destroying the body changes the state hash");

		Check(world.RestoreSnapshot(), "snapshot restores after new-shape mutation");
		Check(world.ComputeStateHash() == before, "snapshot round-trip is bit-identical for new shapes");
		Check(world.GetShapeCount(body.id) == 2, "restored body keeps its polygon and capsule");
		Check(world.GetShapeCount(terrain.id) == 2, "restored terrain keeps its chain and segment");

		AABB restoredAABB = body.GetAABB();
		CheckNear(restoredAABB.min.x, -3.5f, 0.0001f, "restored compound AABB min x");
		CheckNear(restoredAABB.max.x, 2.5f, 0.0001f, "restored compound AABB max x");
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
		checks++;
		if (Math.Abs(actual - expected) > tolerance)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {message} (actual {actual}, expected {expected})");
		}
	}
}
