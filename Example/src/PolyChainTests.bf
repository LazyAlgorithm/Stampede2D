using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Collision;
using Stampede2D.Colliders;
using Stampede2D.Globals;

namespace Example;

// Headless checks for the Polygon, Segment and Chain narrowphase. Run with
// `Example --test-narrowphase-poly-chain`; no window is created.
//
// The suite covers polygon vs circle/box/capsule/polygon (including the 2-point
// SAT stacking contact), one-sided segment vs circle/box/capsule/polygon, chain
// segment decomposition with (shapeIndex, segmentIndex) sub-keys, ghost-vertex
// normal clamping at seams, and full dynamic slides of a capsule and a shape
// along flat tiled chain terrain with zero seam snagging.
public static class PolyChainTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestPolygonVsCircle();
		TestPolygonVsBox();
		TestPolygonVsCapsule();
		TestPolygonVsPolygon();
		TestSegmentPairs();
		TestChainDecomposition();
		TestGhostVertexAntiSnag();
		TestChainSliding();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	private static void TestPolygonVsCircle()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody polygonBody = world.AddBody(.Zero);
		nVector2[4] square = .( .(-1.0f, -1.0f), .(1.0f, -1.0f), .(1.0f, 1.0f), .(-1.0f, 1.0f) );
		Check(polygonBody.AddPolygonShape(Span<nVector2>(&square[0], 4)).IsValid, "polygon body is created");

		// Center inside the polygon: pushed out through the nearest face.
		Rigidbody insideCircle = world.AddBody(.(0.0f, 0.9f));
		insideCircle.SetCircleShape(0.5f);

		ContactManifold manifold;
		Check(world.TryGetContact(insideCircle.id, polygonBody.id, out manifold), "polygon overlaps an inside circle center");
		Check(manifold.pointCount == 1, "polygon vs circle emits one point");
		CheckVector(manifold.normal, .(0.0f, 1.0f), 0.0001f, "polygon vs circle inside normal points B -> A");
		CheckNear(manifold.points[0].penetration, 0.6f, 0.0001f, "polygon vs circle inside penetration");
		CheckSwapInvariance(world, insideCircle.id, polygonBody.id, "polygon vs circle");

		// Center outside: the closest boundary point drives the normal.
		Rigidbody outsideCircle = world.AddBody(.(0.0f, 1.4f));
		outsideCircle.SetCircleShape(0.5f);

		Check(world.TryGetContact(outsideCircle.id, polygonBody.id, out manifold), "polygon overlaps an outside circle center");
		CheckVector(manifold.normal, .(0.0f, 1.0f), 0.0001f, "polygon face normal points toward the circle");
		CheckNear(manifold.points[0].penetration, 0.1f, 0.0001f, "polygon face penetration");

		// Corner Voronoi region: diagonal normal toward the polygon corner.
		Rigidbody cornerCircle = world.AddBody(.(1.3f, 1.3f));
		cornerCircle.SetCircleShape(0.5f);

		Check(world.TryGetContact(cornerCircle.id, polygonBody.id, out manifold), "polygon corner meets the circle");
		CheckNear(manifold.normal.x, 0.7071068f, 0.001f, "polygon corner normal x");
		CheckNear(manifold.normal.y, 0.7071068f, 0.001f, "polygon corner normal y");
		CheckNear(manifold.points[0].penetration, 0.075736f, 0.001f, "polygon corner penetration");
	}

	private static void TestPolygonVsBox()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody polygonBody = world.AddBody(.Zero);
		nVector2[4] square = .( .(-1.0f, -1.0f), .(1.0f, -1.0f), .(1.0f, 1.0f), .(-1.0f, 1.0f) );
		polygonBody.AddPolygonShape(Span<nVector2>(&square[0], 4));

		Rigidbody boxBody = world.AddBody(.(0.0f, 1.1f));
		boxBody.SetBoxShape(2.0f, 0.4f);

		ContactManifold manifold;
		Check(world.TryGetContact(boxBody.id, polygonBody.id, out manifold), "box overlaps the polygon top face");
		Check(manifold.pointCount == 2, "box vs polygon face emits two points");
		CheckVector(manifold.normal, .(0.0f, 1.0f), 0.0001f, "box vs polygon normal points B -> A");
		CheckNear(manifold.points[0].penetration, 0.1f, 0.0001f, "box vs polygon first penetration");
		CheckNear(manifold.points[1].penetration, 0.1f, 0.0001f, "box vs polygon second penetration");

		float minX = Math.Min(manifold.points[0].position.x, manifold.points[1].position.x);
		float maxX = Math.Max(manifold.points[0].position.x, manifold.points[1].position.x);
		CheckNear(minX, -1.0f, 0.0001f, "box vs polygon contact reaches the left edge");
		CheckNear(maxX, 1.0f, 0.0001f, "box vs polygon contact reaches the right edge");
		Check(manifold.points[0].featureId != manifold.points[1].featureId, "box vs polygon point features differ");

		CheckSwapInvariance(world, boxBody.id, polygonBody.id, "box vs polygon");

		// Rotated box resting on the polygon face still produces two points.
		PhysicsWorld rotatedWorld = scope .();
		rotatedWorld.useWorldBounds = false;
		Rigidbody rotatedPolygon = rotatedWorld.AddBody(.Zero);
		rotatedPolygon.AddPolygonShape(Span<nVector2>(&square[0], 4));
		Rigidbody rotatedBox = rotatedWorld.AddBody(.(0.2f, 1.1f));
		rotatedBox.SetBoxShape(1.5f, 0.4f);
		rotatedBox.rotation = 0.1f;

		Check(rotatedWorld.TryGetContact(rotatedBox.id, rotatedPolygon.id, out manifold), "rotated box overlaps the polygon face");
		Check(manifold.pointCount == 2, "rotated box vs polygon still emits two points");
		CheckVector(manifold.normal, .(0.0f, 1.0f), 0.01f, "rotated box vs polygon normal stays vertical");
		Check(manifold.points[0].penetration > 0.0f && manifold.points[0].penetration < 0.2f, "rotated box first penetration is bounded");
		Check(manifold.points[1].penetration > 0.0f && manifold.points[1].penetration < 0.2f, "rotated box second penetration is bounded");
		Check(manifold.points[0].penetration != manifold.points[1].penetration, "angled box face produces distinct depths");
	}

	private static void TestPolygonVsCapsule()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody polygonBody = world.AddBody(.Zero);
		nVector2[4] square = .( .(-1.0f, -1.0f), .(1.0f, -1.0f), .(1.0f, 1.0f), .(-1.0f, 1.0f) );
		polygonBody.AddPolygonShape(Span<nVector2>(&square[0], 4));

		Rigidbody capsuleBody = world.AddBody(.(0.0f, 1.2f));
		capsuleBody.AddCapsuleShape(0.8f, 0.3f);

		ContactManifold manifold;
		Check(world.TryGetContact(capsuleBody.id, polygonBody.id, out manifold), "capsule side overlaps the polygon face");
		Check(manifold.pointCount == 2, "parallel capsule vs polygon face emits two points");
		CheckVector(manifold.normal, .(0.0f, 1.0f), 0.0001f, "capsule vs polygon normal points B -> A");
		CheckNear(manifold.points[0].penetration, 0.1f, 0.0001f, "capsule vs polygon first penetration");
		CheckNear(manifold.points[1].penetration, 0.1f, 0.0001f, "capsule vs polygon second penetration");

		CheckSwapInvariance(world, capsuleBody.id, polygonBody.id, "capsule vs polygon");

		// Rounded cap meeting a polygon corner.
		Rigidbody cornerCapsule = world.AddBody(.(1.15f, 1.15f));
		cornerCapsule.AddCapsuleShape(0.05f, 0.2f);

		Check(world.TryGetContact(cornerCapsule.id, polygonBody.id, out manifold), "capsule cap meets the polygon corner");
		Check(manifold.pointCount >= 1, "capsule corner contact emits a point");
		Check(manifold.points[0].penetration > 0.0f, "capsule corner penetration is positive");
	}

	private static void TestPolygonVsPolygon()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		nVector2[4] square = .( .(-1.0f, -1.0f), .(1.0f, -1.0f), .(1.0f, 1.0f), .(-1.0f, 1.0f) );

		Rigidbody lower = world.AddBody(.Zero);
		lower.AddPolygonShape(Span<nVector2>(&square[0], 4));

		Rigidbody upper = world.AddBody(.(0.0f, 1.9f));
		upper.AddPolygonShape(Span<nVector2>(&square[0], 4));

		ContactManifold manifold;
		Check(world.TryGetContact(lower.id, upper.id, out manifold), "stacked polygons collide");
		Check(manifold.pointCount == 2, "stacked polygons emit a two-point contact");
		CheckVector(manifold.normal, .(0.0f, -1.0f), 0.0001f, "polygon vs polygon normal points B -> A");
		CheckNear(manifold.points[0].penetration, 0.1f, 0.0001f, "polygon stack first penetration");
		CheckNear(manifold.points[1].penetration, 0.1f, 0.0001f, "polygon stack second penetration");

		float minX = Math.Min(manifold.points[0].position.x, manifold.points[1].position.x);
		float maxX = Math.Max(manifold.points[0].position.x, manifold.points[1].position.x);
		CheckNear(minX, -1.0f, 0.0001f, "polygon stack contact left edge");
		CheckNear(maxX, 1.0f, 0.0001f, "polygon stack contact right edge");
		Check(manifold.points[0].featureId != manifold.points[1].featureId, "polygon stack features differ");

		CheckSwapInvariance(world, lower.id, upper.id, "polygon vs polygon");

		// Hexagon on a square face: the clipped contact is limited to the hexagon.
		PhysicsWorld hexWorld = scope .();
		hexWorld.useWorldBounds = false;
		Rigidbody hexLower = hexWorld.AddBody(.Zero);
		hexLower.AddPolygonShape(Span<nVector2>(&square[0], 4));

		nVector2[6] hexagon = .(
			.(-0.6f, -0.5f), .(0.6f, -0.5f), .(0.9f, 0.0f),
			.(0.6f, 0.5f), .(-0.6f, 0.5f), .(-0.9f, 0.0f)
		);
		Rigidbody hexUpper = hexWorld.AddBody(.(0.0f, 1.4f));
		hexUpper.AddPolygonShape(Span<nVector2>(&hexagon[0], 6));

		ContactManifold hexManifold;
		Check(hexWorld.TryGetContact(hexLower.id, hexUpper.id, out hexManifold), "hexagon rests on the square");
		Check(hexManifold.pointCount == 2, "hexagon face contact emits two points");
		CheckNear(hexManifold.points[0].penetration, 0.1f, 0.001f, "hexagon first penetration");
		CheckNear(hexManifold.points[1].penetration, 0.1f, 0.001f, "hexagon second penetration");
	}

	private static void TestSegmentPairs()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody terrain = world.AddBody(.Zero, isStatic: true);
		terrain.AddSegmentShape(.(0.0f, 0.0f), .(2.0f, 0.0f), 0.0f, 0.0f);

		ContactManifold manifold;

		Rigidbody circle = world.AddBody(.(1.0f, 0.4f));
		circle.SetCircleShape(0.5f);
		Check(world.TryGetContact(circle.id, terrain.id, out manifold), "circle overlaps the segment top");
		Check(manifold.pointCount == 1, "segment vs circle emits one point");
		CheckVector(manifold.normal, .(0.0f, 1.0f), 0.0001f, "segment vs circle normal points B -> A");
		CheckNear(manifold.points[0].penetration, 0.1f, 0.0001f, "segment vs circle penetration");
		CheckSwapInvariance(world, circle.id, terrain.id, "segment vs circle");

		// One-sided check: a circle under the segment never collides.
		Rigidbody underCircle = world.AddBody(.(1.0f, -0.4f));
		underCircle.SetCircleShape(0.5f);
		Check(!world.TryGetContact(underCircle.id, terrain.id, out manifold), "segment rejects a circle behind its one-sided face");

		Rigidbody boxBody = world.AddBody(.(1.0f, 0.4f));
		boxBody.SetBoxShape(1.0f, 1.0f);
		Check(world.TryGetContact(boxBody.id, terrain.id, out manifold), "box overlaps the segment top");
		Check(manifold.pointCount == 2, "segment vs box face emits two points");
		CheckVector(manifold.normal, .(0.0f, 1.0f), 0.0001f, "segment vs box normal points B -> A");
		CheckNear(manifold.points[0].penetration, 0.1f, 0.0001f, "segment vs box first penetration");
		CheckNear(manifold.points[1].penetration, 0.1f, 0.0001f, "segment vs box second penetration");
		CheckSwapInvariance(world, boxBody.id, terrain.id, "segment vs box");

		// Box behind the one-sided surface is rejected.
		Rigidbody underBox = world.AddBody(.(1.0f, -1.0f));
		underBox.SetBoxShape(1.0f, 1.0f);
		Check(!world.TryGetContact(underBox.id, terrain.id, out manifold), "segment rejects a box behind its one-sided face");

		Rigidbody capsule = world.AddBody(.(1.0f, 0.2f));
		capsule.AddCapsuleShape(0.8f, 0.3f);
		Check(world.TryGetContact(capsule.id, terrain.id, out manifold), "capsule overlaps the segment top");
		Check(manifold.pointCount == 2, "parallel segment vs capsule emits two points");
		CheckVector(manifold.normal, .(0.0f, 1.0f), 0.0001f, "segment vs capsule normal points B -> A");
		CheckNear(manifold.points[0].penetration, 0.1f, 0.0001f, "segment vs capsule first penetration");
		CheckNear(manifold.points[1].penetration, 0.1f, 0.0001f, "segment vs capsule second penetration");
		CheckSwapInvariance(world, capsule.id, terrain.id, "segment vs capsule");

		nVector2[4] squareShape = .( .(-0.5f, -0.5f), .(0.5f, -0.5f), .(0.5f, 0.5f), .(-0.5f, 0.5f) );
		Rigidbody polygonBody = world.AddBody(.(1.0f, 0.4f));
		polygonBody.AddPolygonShape(Span<nVector2>(&squareShape[0], 4));
		Check(world.TryGetContact(polygonBody.id, terrain.id, out manifold), "polygon overlaps the segment top");
		Check(manifold.pointCount == 2, "segment vs polygon face emits two points");
		CheckVector(manifold.normal, .(0.0f, 1.0f), 0.0001f, "segment vs polygon normal points B -> A");
		CheckNear(manifold.points[0].penetration, 0.1f, 0.0001f, "segment vs polygon first penetration");
		CheckNear(manifold.points[1].penetration, 0.1f, 0.0001f, "segment vs polygon second penetration");
		CheckSwapInvariance(world, polygonBody.id, terrain.id, "segment vs polygon");

		Rigidbody underPolygon = world.AddBody(.(1.0f, -1.0f));
		underPolygon.AddPolygonShape(Span<nVector2>(&squareShape[0], 4));
		Check(!world.TryGetContact(underPolygon.id, terrain.id, out manifold), "segment rejects a polygon behind its one-sided face");
	}

	private static void TestChainDecomposition()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		List<nVector2> vertices = scope .();
		vertices.Add(.(0.0f, 0.0f));
		vertices.Add(.(1.0f, 0.0f));
		vertices.Add(.(2.0f, 0.0f));
		vertices.Add(.(3.0f, 0.0f));

		Rigidbody chainBody = world.AddBody(.Zero, isStatic: true);
		ShapeId chainShape = chainBody.AddChainShape(vertices, false, 0.0f, 0.0f);
		Check(chainShape.IsValid, "chain shape is created");

		// The circle AABB spans the (1,0) seam, so both adjacent segments emit a
		// sub-manifold while the far segment is filtered out.
		Rigidbody circle = world.AddBody(.(0.9f, 0.4f));
		circle.SetCircleShape(0.5f);

		List<ContactManifold> manifolds = scope .();
		int count = world.TryGetContacts(circle.id, chainBody.id, manifolds);
		Check(count == 2, "chain decomposition emits one manifold per overlapping segment");
		Check(manifolds.Count == 2, "chain decomposition appends both sub-manifolds");
		Check(manifolds[0].subKey != manifolds[1].subKey, "chain sub-keys are distinct per segment");
		Check((int)(manifolds[0].subKey >> 32) == (int)chainShape.index, "chain sub-key high half is the shape index");
		Check((int)(manifolds[1].subKey >> 32) == (int)chainShape.index, "second chain sub-key high half is the shape index");
		Check((int)(manifolds[0].subKey & 0xFFFFFFFF) == 0, "chain sub-key low half is the first segment index");
		Check((int)(manifolds[1].subKey & 0xFFFFFFFF) == 1, "chain sub-key low half is the second segment index");
		Check(manifolds[0].subKey == ContactManifold.ComputeSubKey((int)chainShape.index, 0), "chain sub-key matches ComputeSubKey");
		Check(manifolds[0].pairKey == manifolds[1].pairKey, "chain sub-manifolds share the body pair key");
		Check(manifolds[0].bodyA == circle.id && manifolds[0].bodyB == chainBody.id, "chain sub-manifold keeps the caller body order");

		for (int i = 0; i < manifolds.Count; i++)
		{
			CheckNear(manifolds[i].normal.x, 0.0f, 0.0001f, "chain seam normal has no horizontal component");
			CheckNear(manifolds[i].normal.y, 1.0f, 0.0001f, "chain seam normal points out of the flat chain");
			CheckNear(manifolds[i].points[0].penetration, 0.1f, 0.0001f, "chain seam penetration");
		}

		// A circle far above the chain is AABB-filtered out.
		Rigidbody highCircle = world.AddBody(.(1.5f, 5.0f));
		highCircle.SetCircleShape(0.5f);
		List<ContactManifold> farManifolds = scope .();
		Check(world.TryGetContacts(highCircle.id, chainBody.id, farManifolds) == 0, "chain AABB filter rejects a distant shape");

		// The single-manifold query returns the deepest sub-manifold and keeps
		// its sub-key.
		ContactManifold best;
		Check(world.TryGetContact(circle.id, chainBody.id, out best), "single-manifold chain query collides");
		Check(best.subKey == manifolds[0].subKey || best.subKey == manifolds[1].subKey, "single-manifold chain query keeps a valid sub-key");
	}

	private static void TestGhostVertexAntiSnag()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		// A bare segment has no ghost neighbours: a circle sitting off the end
		// produces the diagonal close-point normal, which is exactly the snag the
		// chain ghosts suppress.
		Rigidbody bareTerrain = world.AddBody(.Zero, isStatic: true);
		bareTerrain.AddSegmentShape(.(0.0f, 0.0f), .(1.0f, 0.0f), 0.0f, 0.0f);

		Rigidbody bareCircle = world.AddBody(.(-0.2f, 0.3f));
		bareCircle.SetCircleShape(0.5f);

		ContactManifold bareManifold;
		Check(world.TryGetContact(bareCircle.id, bareTerrain.id, out bareManifold), "bare segment endpoint collides");
		Check(bareManifold.normal.x < -0.4f, "bare segment endpoint normal is diagonal");
		Check(bareManifold.normal.y < 0.9f, "bare segment endpoint normal is not the face normal");

		// The same geometry at the interior seam of a flat chain is clamped to
		// the face normal, so sliding never catches the internal edge.
		List<nVector2> vertices = scope .();
		vertices.Add(.(0.0f, 0.0f));
		vertices.Add(.(1.0f, 0.0f));
		vertices.Add(.(2.0f, 0.0f));

		Rigidbody chainBody = world.AddBody(.Zero, isStatic: true);
		chainBody.AddChainShape(vertices, false, 0.0f, 0.0f);

		Rigidbody seamCircle = world.AddBody(.(0.9f, 0.4f));
		seamCircle.SetCircleShape(0.5f);

		List<ContactManifold> manifolds = scope .();
		int count = world.TryGetContacts(seamCircle.id, chainBody.id, manifolds);
		Check(count == 2, "seam circle touches both chain segments");
		for (int i = 0; i < manifolds.Count; i++)
		{
			CheckNear(manifolds[i].normal.x, 0.0f, 0.0001f, "ghost clamp removes the seam horizontal normal");
			CheckNear(manifolds[i].normal.y, 1.0f, 0.0001f, "ghost clamp keeps the seam face normal");
		}

		// A capsule and a shape centred on the same seam are equally flat.
		Rigidbody seamCapsule = world.AddBody(.(0.9f, 0.15f));
		seamCapsule.AddCapsuleShape(0.2f, 0.25f);
		Check(world.TryGetContacts(seamCapsule.id, chainBody.id, manifolds) > 0, "seam capsule collides");
		for (int i = 0; i < manifolds.Count; i++)
			CheckNear(manifolds[i].normal.x, 0.0f, 0.0001f, "ghost clamp keeps the capsule seam normal flat");

		Rigidbody seamShape = world.AddBody(.(0.9f, 0.15f));
		seamShape.SetBoxShape(0.6f, 0.4f);
		Check(world.TryGetContacts(seamShape.id, chainBody.id, manifolds) > 0, "seam box collides");
		for (int i = 0; i < manifolds.Count; i++)
			CheckNear(manifolds[i].normal.x, 0.0f, 0.0001f, "ghost clamp keeps the box seam normal flat");
	}

	private static void TestChainSliding()
	{
		RunSlidingTest(false, "box");
		RunSlidingTest(true, "capsule");
	}

	// Slides a dynamic shape across a flat eight-segment chain. With the chain
	// contact normals flat, zero friction and frozen rotation, the horizontal
	// velocity must stay constant for the whole run; any seam snag would show up
	// as a horizontal speed drop or an upward position spike.
	private static void RunSlidingTest(bool useCapsule, String label)
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		List<nVector2> vertices = scope .();
		for (int i = 0; i <= 8; i++)
			vertices.Add(.((float)i, 0.0f));

		Rigidbody ground = world.AddBody(.Zero, isStatic: true);
		ShapeId chainShape = ground.AddChainShape(vertices, false, 0.0f, 0.0f);
		Check(chainShape.IsValid, scope $"{label} sliding chain is created");

		Rigidbody slider = world.AddBody(.(0.5f, 0.2f), mass: 1.0f, freezeRotation: true);
		if (useCapsule)
			slider.AddCapsuleShape(0.3f, 0.2f, 0.0f, 0.0f);
		else
			slider.AddBoxShape(0.6f, 0.4f, 0.0f, 0.0f);

		slider.velocity = .(2.0f, 0.0f);

		const int tickCount = 180;
		const float initialVelocityX = 2.0f;

		float minimumVelocityX = float.MaxValue;
		float maximumVelocityDrop = 0.0f;
		float previousVelocityX = initialVelocityX;
		float minimumY = float.MaxValue;
		float maximumY = -float.MaxValue;
		float finalX = 0.0f;

		for (int tick = 0; tick < tickCount; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);

			nVector2 position;
			nVector2 velocity;
			world.TryGetPosition(slider.id, out position);
			world.TryGetVelocity(slider.id, out velocity);

			float drop = previousVelocityX - velocity.x;
			if (drop > maximumVelocityDrop)
				maximumVelocityDrop = drop;
			previousVelocityX = velocity.x;

			minimumVelocityX = Math.Min(minimumVelocityX, velocity.x);
			minimumY = Math.Min(minimumY, position.y);
			maximumY = Math.Max(maximumY, position.y);
			finalX = position.x;
		}

		CheckNear(maximumVelocityDrop, 0.0f, 0.2f, scope $"{label} keeps horizontal speed across every chain seam");
		Check(minimumVelocityX > 1.5f, scope $"{label} never stalls on a chain seam");
		Check(finalX > 4.5f, scope $"{label} slides across several chain segments");
		Check(minimumY > 0.05f, scope $"{label} never falls through the chain");
		Check(maximumY < 0.6f, scope $"{label} never snags upward on a chain seam");
	}

	private static void CheckSwapInvariance(PhysicsWorld world, BodyId bodyA, BodyId bodyB, String context)
	{
		ContactManifold forward;
		ContactManifold reverse;
		Check(world.TryGetContact(bodyA, bodyB, out forward), scope $"{context} forward detection");
		Check(world.TryGetContact(bodyB, bodyA, out reverse), scope $"{context} reverse detection");

		Check(forward.bodyA == reverse.bodyB && forward.bodyB == reverse.bodyA, scope $"{context} swap exchanges body handles");
		CheckVector(forward.normal, -reverse.normal, 0.0001f, scope $"{context} swap negates the normal");
		Check(forward.pairKey == reverse.pairKey, scope $"{context} swap keeps the pair key");
		Check(forward.subKey == reverse.subKey, scope $"{context} swap keeps the sub-key");
		Check(forward.pointCount == reverse.pointCount, scope $"{context} swap keeps the point count");

		int pointCount = Math.Min(forward.pointCount, reverse.pointCount);
		for (int i = 0; i < pointCount; i++)
		{
			CheckVector(forward.points[i].position, reverse.points[i].position, 0.00001f, scope $"{context} swap keeps point {i} position");
			CheckNear(forward.points[i].penetration, reverse.points[i].penetration, 0.00001f, scope $"{context} swap keeps point {i} penetration");
			Check(forward.points[i].featureId == reverse.points[i].featureId, scope $"{context} swap keeps point {i} feature id");
		}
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

	private static void CheckVector(nVector2 actual, nVector2 expected, float tolerance, String message)
	{
		checks++;
		if (Math.Abs(actual.x - expected.x) > tolerance || Math.Abs(actual.y - expected.y) > tolerance)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {message} (actual ({actual.x}, {actual.y}), expected ({expected.x}, {expected.y}))");
		}
	}
}
