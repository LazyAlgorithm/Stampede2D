using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Collision;
using Stampede2D.Colliders;

namespace Example;

// Headless checks for the two-point contact manifold and the Circle/Box/Capsule
// narrowphase. Run with `Example --test-narrowphase-basic`; no window is created.
// Every contact is checked for the B -> A normal convention, penetration depth,
// symmetric argument swap invariance and (where the features overlap) two-point
// emission.
public static class NarrowphaseTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestCircleVsCircle();
		TestCircleVsBox();
		TestCircleVsCapsule();
		TestBoxVsBox();
		TestBoxVsCapsule();
		TestCapsuleVsCapsule();
		TestCapsuleThroughPolygon();
		TestSeparatedPairs();
		TestManifoldMetadata();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// Both capsule ends are outside, so only the core crosses the polygon.
	private static void TestCapsuleThroughPolygon()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody post = world.AddBody(.Zero);
		Vector2D[4] square = .(.(-0.5f, -0.5f), .(0.5f, -0.5f), .(0.5f, 0.5f), .(-0.5f, 0.5f));
		PolygonShape shape;
		Check(PolygonShape.TryCreate(square, out shape), "post polygon is valid");
		post.AddPolygonShape(shape);
		Rigidbody bar = world.AddBody(.(0.0f, 0.3f));
		bar.AddCapsuleShape(2.0f, 0.1f);

		ContactManifold manifold;
		Check(world.TryGetContact(bar.id, post.id, out manifold), "bar through the post touches it");
		CheckVector(manifold.normal, .(0.0f, 1.0f), 0.0001f, "bar leaves through the near face");
		CheckNear(manifold.points[0].penetration, 0.3f, 0.0001f, "bar push depth");
		Check(manifold.pointCount == 2, "bar rests on two points");

		CheckSwapInvariance(world, bar.id, post.id, "bar through polygon");
	}

	private static void TestCircleVsCircle()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody bodyA = world.AddBody(.Zero);
		bodyA.SetCircleShape(0.5f);

		Rigidbody bodyB = world.AddBody(.(0.75f, 0.0f));
		bodyB.SetCircleShape(0.5f);

		ContactManifold manifold;
		Check(world.TryGetContact(bodyA.id, bodyB.id, out manifold), "overlapping circles produce a contact");
		Check(manifold.pointCount == 1, "circle vs circle emits one point");
		CheckVector(manifold.normal, .(-1.0f, 0.0f), 0.0001f, "circle vs circle normal points B -> A");
		CheckNear(manifold.points[0].penetration, 0.25f, 0.0001f, "circle vs circle penetration");
		CheckVector(manifold.points[0].position, .(0.375f, 0.0f), 0.0001f, "circle vs circle contact point");

		CheckSwapInvariance(world, bodyA.id, bodyB.id, "circle vs circle");
	}

	private static void TestCircleVsBox()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		// The shape is created first so the circle/box canonicalize path takes
		// the swap-back branch even though the arguments are (box, circle).
		Rigidbody bodyA = world.AddBody(.Zero);
		bodyA.SetBoxShape(2.0f, 1.0f);

		Rigidbody bodyB = world.AddBody(.(0.0f, 0.9f));
		bodyB.SetCircleShape(0.5f);

		ContactManifold manifold;
		Check(world.TryGetContact(bodyA.id, bodyB.id, out manifold), "circle overlaps the shape face");
		Check(manifold.pointCount == 1, "circle vs shape emits one point");
		Check(manifold.bodyA == bodyA.id && manifold.bodyB == bodyB.id, "circle vs shape keeps caller body order");
		CheckVector(manifold.normal, .(0.0f, -1.0f), 0.0001f, "circle vs shape normal points B -> A");
		CheckNear(manifold.points[0].penetration, 0.1f, 0.0001f, "circle vs shape penetration");

		CheckSwapInvariance(world, bodyA.id, bodyB.id, "circle vs shape");

		// Rotated shape: a 2x1 rectangle turned 90 degrees has its right face at
		// x = 0.5, so a circle centered at x = 0.6 overlaps it by 0.4.
		PhysicsWorld rotatedWorld = scope .();
		rotatedWorld.useWorldBounds = false;
		Rigidbody rotatedShape = rotatedWorld.AddBody(.Zero);
		rotatedShape.SetBoxShape(2.0f, 1.0f);
		rotatedShape.rotation = Math.PI_f * 0.5f;
		Rigidbody rotatedCircle = rotatedWorld.AddBody(.(0.6f, 0.0f));
		rotatedCircle.SetCircleShape(0.5f);

		ContactManifold rotatedManifold;
		Check(rotatedWorld.TryGetContact(rotatedShape.id, rotatedCircle.id, out rotatedManifold), "rotated shape meets the circle");
		CheckVector(rotatedManifold.normal, .(-1.0f, 0.0f), 0.0001f, "rotated shape normal points from the circle toward the shape");
		CheckNear(rotatedManifold.points[0].penetration, 0.4f, 0.0001f, "rotated shape penetration");
	}

	private static void TestCircleVsCapsule()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody capsuleBody = world.AddBody(.Zero);
		capsuleBody.AddCapsuleShape(1.0f, 0.3f);

		Rigidbody circleBody = world.AddBody(.(0.0f, 0.5f));
		circleBody.SetCircleShape(0.3f);

		ContactManifold manifold;
		Check(world.TryGetContact(capsuleBody.id, circleBody.id, out manifold), "circle overlaps the capsule side");
		Check(manifold.pointCount == 1, "circle vs capsule emits one point");
		CheckVector(manifold.normal, .(0.0f, -1.0f), 0.0001f, "circle vs capsule normal points B -> A");
		CheckNear(manifold.points[0].penetration, 0.1f, 0.0001f, "circle vs capsule penetration");

		CheckSwapInvariance(world, capsuleBody.id, circleBody.id, "circle vs capsule");

		// Circle approaching the rounded end cap.
		PhysicsWorld capWorld = scope .();
		capWorld.useWorldBounds = false;
		Rigidbody capCapsule = capWorld.AddBody(.Zero);
		capCapsule.AddCapsuleShape(1.0f, 0.3f);
		Rigidbody capCircle = capWorld.AddBody(.(1.25f, 0.0f));
		capCircle.SetCircleShape(0.3f);

		ContactManifold capManifold;
		Check(capWorld.TryGetContact(capCapsule.id, capCircle.id, out capManifold), "circle meets the capsule end cap");
		CheckVector(capManifold.normal, .(-1.0f, 0.0f), 0.0001f, "capsule cap normal points toward the circle");
		CheckNear(capManifold.points[0].penetration, 0.35f, 0.0001f, "capsule cap penetration");
	}

	private static void TestBoxVsBox()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody lower = world.AddBody(.Zero);
		lower.SetBoxShape(2.0f, 1.0f);

		Rigidbody upper = world.AddBody(.(0.0f, 0.9f));
		upper.SetBoxShape(2.0f, 1.0f);

		ContactManifold manifold;
		Check(world.TryGetContact(lower.id, upper.id, out manifold), "stacked shapes produce a contact");
		Check(manifold.pointCount == 2, "face-on face contact emits two points");
		CheckVector(manifold.normal, .(0.0f, -1.0f), 0.0001f, "shape vs shape normal points B -> A");

		CheckNear(manifold.points[0].penetration, 0.1f, 0.0001f, "first shape face penetration");
		CheckNear(manifold.points[1].penetration, 0.1f, 0.0001f, "second shape face penetration");
		CheckNear(manifold.points[0].position.y, 0.4f, 0.0001f, "first face contact y");
		CheckNear(manifold.points[1].position.y, 0.4f, 0.0001f, "second face contact y");

		float minX = Math.Min(manifold.points[0].position.x, manifold.points[1].position.x);
		float maxX = Math.Max(manifold.points[0].position.x, manifold.points[1].position.x);
		CheckNear(minX, -1.0f, 0.0001f, "shape face contact reaches the left edge");
		CheckNear(maxX, 1.0f, 0.0001f, "shape face contact reaches the right edge");
		Check(manifold.points[0].featureId != manifold.points[1].featureId, "two-point contact features are distinct");

		CheckSwapInvariance(world, lower.id, upper.id, "shape vs shape");

		// Offset face contact: the overlapping region is clipped to the smaller
		// face instead of extending across both shapes.
		PhysicsWorld offsetWorld = scope .();
		offsetWorld.useWorldBounds = false;
		Rigidbody offsetLower = offsetWorld.AddBody(.Zero);
		offsetLower.SetBoxShape(2.0f, 1.0f);
		Rigidbody offsetUpper = offsetWorld.AddBody(.(0.5f, 0.9f));
		offsetUpper.SetBoxShape(2.0f, 1.0f);

		ContactManifold offsetManifold;
		Check(offsetWorld.TryGetContact(offsetLower.id, offsetUpper.id, out offsetManifold), "offset faces overlap");
		Check(offsetManifold.pointCount == 2, "offset face contact still emits two points");
		minX = Math.Min(offsetManifold.points[0].position.x, offsetManifold.points[1].position.x);
		maxX = Math.Max(offsetManifold.points[0].position.x, offsetManifold.points[1].position.x);
		CheckNear(minX, -0.5f, 0.0001f, "offset contact clips to the left edge");
		CheckNear(maxX, 1.0f, 0.0001f, "offset contact clips to the right edge");

		// Rotated face contact: both shapes turned 45 degrees and stacked along
		// their shared local Y axis by 0.9, so the contact normal is the rotated
		// world-space axis (-sin45, cos45).
		PhysicsWorld rotatedWorld = scope .();
		rotatedWorld.useWorldBounds = false;
		Rigidbody rotatedLower = rotatedWorld.AddBody(.Zero);
		rotatedLower.SetBoxShape(2.0f, 1.0f);
		rotatedLower.rotation = Math.PI_f * 0.25f;
		Rigidbody rotatedUpper = rotatedWorld.AddBody(.(-0.6363961f, 0.6363961f));
		rotatedUpper.SetBoxShape(2.0f, 1.0f);
		rotatedUpper.rotation = Math.PI_f * 0.25f;

		ContactManifold rotatedManifold;
		Check(rotatedWorld.TryGetContact(rotatedLower.id, rotatedUpper.id, out rotatedManifold), "rotated faces overlap");
		Check(rotatedManifold.pointCount == 2, "rotated face contact emits two points");
		CheckVector(rotatedManifold.normal, .(0.7071068f, -0.7071068f), 0.001f, "rotated face normal points B -> A");
		CheckNear(rotatedManifold.points[0].penetration, 0.1f, 0.001f, "rotated first face penetration");
		CheckNear(rotatedManifold.points[1].penetration, 0.1f, 0.001f, "rotated second face penetration");
		CheckSwapInvariance(rotatedWorld, rotatedLower.id, rotatedUpper.id, "rotated shape vs shape");
	}

	private static void TestBoxVsCapsule()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody shapeBody = world.AddBody(.Zero);
		shapeBody.SetBoxShape(2.0f, 1.0f);

		Rigidbody capsuleBody = world.AddBody(.(0.0f, 0.6f));
		capsuleBody.AddCapsuleShape(0.8f, 0.2f);

		ContactManifold manifold;
		Check(world.TryGetContact(shapeBody.id, capsuleBody.id, out manifold), "capsule side overlaps the shape face");
		Check(manifold.pointCount == 2, "parallel capsule vs shape face emits two points");
		CheckVector(manifold.normal, .(0.0f, -1.0f), 0.0001f, "capsule vs shape normal points B -> A");
		CheckNear(manifold.points[0].penetration, 0.1f, 0.0001f, "first capsule side penetration");
		CheckNear(manifold.points[1].penetration, 0.1f, 0.0001f, "second capsule side penetration");
		CheckNear(manifold.points[0].position.y, 0.4f, 0.0001f, "first capsule side contact y");
		CheckNear(manifold.points[1].position.y, 0.4f, 0.0001f, "second capsule side contact y");

		float minX = Math.Min(manifold.points[0].position.x, manifold.points[1].position.x);
		float maxX = Math.Max(manifold.points[0].position.x, manifold.points[1].position.x);
		CheckNear(minX, -0.8f, 0.0001f, "capsule side contact left end");
		CheckNear(maxX, 0.8f, 0.0001f, "capsule side contact right end");

		CheckSwapInvariance(world, shapeBody.id, capsuleBody.id, "capsule vs shape");

		// A capsule whose rounded end cap reaches the shape corner, with no side
		// portion over the face, falls back to the closest-point normal.
		PhysicsWorld cornerWorld = scope .();
		cornerWorld.useWorldBounds = false;
		Rigidbody cornerShape = cornerWorld.AddBody(.Zero);
		cornerShape.SetBoxShape(2.0f, 1.0f);
		Rigidbody cornerCapsule = cornerWorld.AddBody(.(1.15f, 0.55f));
		cornerCapsule.AddCapsuleShape(0.05f, 0.2f);

		ContactManifold cornerManifold;
		Check(cornerWorld.TryGetContact(cornerShape.id, cornerCapsule.id, out cornerManifold), "capsule cap meets the shape corner");
		Check(cornerManifold.pointCount >= 1, "corner contact emits a point");
		Check(cornerManifold.points[0].penetration > 0.0f, "corner contact penetration is positive");
	}

	private static void TestCapsuleVsCapsule()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody lower = world.AddBody(.(-0.2f, 0.0f));
		lower.AddCapsuleShape(1.0f, 0.3f);

		Rigidbody upper = world.AddBody(.(0.2f, 0.5f));
		upper.AddCapsuleShape(1.0f, 0.3f);

		ContactManifold manifold;
		Check(world.TryGetContact(lower.id, upper.id, out manifold), "parallel capsules overlap");
		Check(manifold.pointCount == 2, "parallel capsule overlap emits two points");
		CheckVector(manifold.normal, .(0.0f, -1.0f), 0.0001f, "capsule vs capsule normal points B -> A");
		CheckNear(manifold.points[0].penetration, 0.1f, 0.0001f, "first capsule overlap penetration");
		CheckNear(manifold.points[1].penetration, 0.1f, 0.0001f, "second capsule overlap penetration");
		CheckNear(manifold.points[0].position.y, 0.25f, 0.0001f, "first capsule contact y");
		CheckNear(manifold.points[1].position.y, 0.25f, 0.0001f, "second capsule contact y");
		CheckNear(manifold.points[0].position.x, -0.8f, 0.0001f, "first capsule contact is the overlap start");
		CheckNear(manifold.points[1].position.x, 0.8f, 0.0001f, "second capsule contact is the overlap end");

		CheckSwapInvariance(world, lower.id, upper.id, "capsule vs capsule");

		// Perpendicular capsules: a single rounded-end contact.
		PhysicsWorld crossingWorld = scope .();
		crossingWorld.useWorldBounds = false;
		Rigidbody horizontal = crossingWorld.AddBody(.Zero);
		horizontal.AddCapsuleShape(1.0f, 0.3f);
		Rigidbody vertical = crossingWorld.AddBody(.(1.5f, 0.0f));
		vertical.AddCapsuleShape(1.0f, 0.3f);
		vertical.rotation = Math.PI_f * 0.5f;

		ContactManifold crossingManifold;
		Check(crossingWorld.TryGetContact(horizontal.id, vertical.id, out crossingManifold), "perpendicular capsules meet at their caps");
		Check(crossingManifold.pointCount == 1, "perpendicular capsules emit one point");
		CheckNear(crossingManifold.points[0].penetration, 0.1f, 0.0001f, "perpendicular capsule penetration");
		CheckVector(crossingManifold.normal, .(-1.0f, 0.0f), 0.0001f, "perpendicular capsule normal points B -> A");
	}

	private static void TestSeparatedPairs()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody circleA = world.AddBody(.Zero);
		circleA.SetCircleShape(0.5f);
		Rigidbody circleB = world.AddBody(.(3.0f, 0.0f));
		circleB.SetCircleShape(0.5f);

		Rigidbody shapeBody = world.AddBody(.(0.0f, 4.0f));
		shapeBody.SetBoxShape(1.0f, 1.0f);

		Rigidbody capsuleBody = world.AddBody(.(5.0f, 0.0f));
		capsuleBody.AddCapsuleShape(1.0f, 0.3f);

		ContactManifold manifold;
		Check(!world.TryGetContact(circleA.id, circleB.id, out manifold), "separated circles do not collide");
		Check(!world.TryGetContact(circleA.id, shapeBody.id, out manifold), "separated circle and shape do not collide");
		Check(!world.TryGetContact(circleA.id, capsuleBody.id, out manifold), "separated circle and capsule do not collide");
		Check(!world.TryGetContact(shapeBody.id, capsuleBody.id, out manifold), "separated shape and capsule do not collide");
	}

	private static void TestManifoldMetadata()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody bodyA = world.AddBody(.Zero);
		bodyA.SetBoxShape(2.0f, 1.0f);
		Rigidbody bodyB = world.AddBody(.(0.0f, 0.9f));
		bodyB.SetBoxShape(2.0f, 1.0f);

		ContactManifold forward;
		ContactManifold reverse;
		Check(world.TryGetContact(bodyA.id, bodyB.id, out forward), "metadata pair collides");
		Check(world.TryGetContact(bodyB.id, bodyA.id, out reverse), "metadata pair collides in reverse");

		uint64 expectedKey = ContactManifold.ComputePairKey(bodyA.id, bodyB.id);
		Check(forward.pairKey == expectedKey, "pair key is the canonical body-index key");
		Check(reverse.pairKey == expectedKey, "pair key is argument-order independent");
		Check(!forward.isSensor, "solid contacts are not sensors");
		Check(forward.color != 0, "manifold color is derived from the pair key");
		Check(forward.typeA == .Box && forward.typeB == .Box, "manifold records both collider types");
		Check(reverse.typeA == .Box && reverse.typeB == .Box, "reversed manifold records both collider types");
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

	private static void CheckVector(Vector2D actual, Vector2D expected, float tolerance, String message)
	{
		checks++;
		if (Math.Abs(actual.x - expected.x) > tolerance || Math.Abs(actual.y - expected.y) > tolerance)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {message} (actual ({actual.x}, {actual.y}), expected ({expected.x}, {expected.y}))");
		}
	}
}
