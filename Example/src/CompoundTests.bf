using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;

namespace Example;

// Headless checks for the multi-shape storage layer. Run with
// `Example --test-compound`; no window is created.
public static class CompoundTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestCompoundInertia();
		TestRotatedOffsetAABBs();
		TestShapeIdGenerations();
		TestCollisionFilters();
		TestCompoundRestsOnFloor(false);
		TestCompoundRestsOnFloor(true);

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// A compound dropped on the world-bounds floor (or a chain) must settle, also
	// when it lands on a shape other than its first one.
	private static void TestCompoundRestsOnFloor(bool chain)
	{
		for (int shapeSet < 2)
			for (int angle < 8)
			{
				PhysicsWorld world = scope .();
				world.SetWorldBounds(20.0f, 20.0f);
				if (chain)
				{
					Vector2D[3] ground = .(.(0.0f, 2.0f), .(10.0f, 2.0f), .(20.0f, 2.0f));
					world.AddBody(.Zero, mass: 1.0f, isStatic: true).AddChainShape(.(&ground[0], 3), false, 0.15f, 0.85f);
				}

				Rigidbody body = world.AddBody(.(10.0f, 6.0f), mass: 1.4f);
				if (shapeSet == 0)
				{
					body.AddBoxShape(0.9f, 0.3f, 0.3f, 0.5f);
					body.AddCircleShape(0.32f, 0.45f, 0.5f, .(0.55f, 0.0f));
				}
				else
				{
					body.AddBoxShape(1.0f, 0.22f, 0.2f, 0.5f);
					body.AddCircleShape(0.3f, 0.35f, 0.5f, .(-0.55f, 0.0f));
					body.AddCircleShape(0.3f, 0.35f, 0.5f, .(0.55f, 0.0f));
				}
				body.rotation = angle * Math.PI_f / 4.0f;

				for (int step < 900)
					world.Step();

				float speed = body.velocity.Length;
				float spin = Math.Abs(body.angularVelocity);
				Check(speed < 0.05f && spin < 0.05f,
					scope $"compound {shapeSet} at angle {angle} rests on {(chain ? "chain" : "bounds")} (speed {speed}, spin {spin}, y {body.position.y})");
			}
	}

	private static void TestCompoundInertia()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, mass: 6.0f);
		ShapeId circleShape = body.AddCircleShape(0.5f, offset: .(-1.0f, 0.0f));
		ShapeId boxShape = body.AddBoxShape(2.0f, 1.0f, offset: .(1.0f, 0.0f));

		Check(world.IsShapeValid(circleShape), "compound circle shape is valid");
		Check(world.IsShapeValid(boxShape), "compound box shape is valid");
		Check(body.shapeCount == 2, "compound body owns two shapes");
		CheckNear(body.mass, 6.0f, 0.000001f, "compound body mass is preserved");

		// Body mass is distributed over the shapes by area.
		float circleArea = Math.PI_f * 0.5f * 0.5f;
		float boxArea = 2.0f * 1.0f;
		float totalArea = circleArea + boxArea;
		float circleMass = 6.0f * circleArea / totalArea;
		float boxMass = 6.0f * boxArea / totalArea;

		float expectedCentroidX = (circleMass * -1.0f + boxMass * 1.0f) / 6.0f;
		float expectedInertia = circleMass * (0.5f * 0.5f * 0.5f + 1.0f * 1.0f)
			+ boxMass * ((2.0f * 2.0f + 1.0f * 1.0f) / 12.0f + 1.0f * 1.0f);

		CheckNear(body.centerOfMass.x, expectedCentroidX, 0.00001f, "compound center of mass x");
		CheckNear(body.centerOfMass.y, 0.0f, 0.00001f, "compound center of mass y");
		CheckNear(body.inertia, expectedInertia, 0.0001f, "compound inertia uses parallel axis theorem");

		body.Destroy();
	}

	private static void TestRotatedOffsetAABBs()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, mass: 1.0f);
		body.rotation = Math.PI_f * 0.5f;
		body.AddCircleShape(0.5f, offset: .(1.0f, 0.0f));

		AABB circleAABB = body.GetAABB();
		CheckNear(circleAABB.min.x, -0.5f, 0.001f, "rotated circle offset AABB min.x");
		CheckNear(circleAABB.min.y, 0.5f, 0.001f, "rotated circle offset AABB min.y");
		CheckNear(circleAABB.max.x, 0.5f, 0.001f, "rotated circle offset AABB max.x");
		CheckNear(circleAABB.max.y, 1.5f, 0.001f, "rotated circle offset AABB max.y");

		body.AddBoxShape(4.0f, 2.0f, offset: .(1.0f, 0.0f));

		AABB compoundAABB = body.GetAABB();
		CheckNear(compoundAABB.min.x, -1.0f, 0.001f, "rotated compound AABB min.x");
		CheckNear(compoundAABB.min.y, -1.0f, 0.001f, "rotated compound AABB min.y");
		CheckNear(compoundAABB.max.x, 1.0f, 0.001f, "rotated compound AABB max.x");
		CheckNear(compoundAABB.max.y, 3.0f, 0.001f, "rotated compound AABB max.y");

		body.Destroy();
	}

	private static void TestShapeIdGenerations()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, mass: 1.0f);
		BodyId bodyId = body.id;

		Check(bodyId == body.bodyId, "BodyId equality is value based");
		Check(!(bodyId != body.bodyId), "BodyId inequality is value based");
		Check(bodyId.GetHashCode() == body.bodyId.GetHashCode(), "BodyId hash matches equal ids");
		Check(bodyId != BodyId.Invalid, "BodyId differs from Invalid");

		ShapeId first = body.AddCircleShape(1.0f);
		Check(first.IsValid, "fresh ShapeId is valid");
		Check(world.IsShapeValid(first), "fresh ShapeId is live in storage");
		Check(world.RemoveShape(first), "ShapeId removes its shape");
		Check(!world.IsShapeValid(first), "removed ShapeId is invalid");
		Check(!world.RemoveShape(first), "stale ShapeId cannot be removed twice");

		ShapeId reused = body.AddCircleShape(1.0f);
		Check(world.IsShapeValid(reused), "new ShapeId is valid after reuse");
		Check(!world.IsShapeValid(first), "stale ShapeId stays invalid after slot reuse");
		Check(first.index == reused.index, "shape slot is reused");
		Check(first.generation != reused.generation, "generation changes on slot reuse");
		Check(first != reused, "ShapeId inequality detects generation change");
		Check(reused.GetHashCode() == reused.GetHashCode(), "ShapeId hash is stable");

		Check(body.shapeCount == 1, "body has one shape before destroy");
		body.Destroy();
		Check(!world.IsShapeValid(reused), "destroying the body invalidates its shapes");
		Check(world.GetShapeCount(bodyId) == 0, "invalid body reports no shapes");
	}

	private static void TestCollisionFilters()
	{
		CollisionFilter defaults = .Default;
		Check(defaults.ShouldCollide(.Default), "default filters collide");

		CollisionFilter layerA = .(0x00000002, 0x00000004, 0);
		CollisionFilter layerB = .(0x00000004, 0x00000002, 0);
		Check(layerA.ShouldCollide(layerB), "category/mask pair collides symmetrically");
		Check(layerB.ShouldCollide(layerA), "category/mask pair collides in reverse order");

		CollisionFilter layerC = .(0x00000008, 0x00000001, 0);
		Check(!layerA.ShouldCollide(layerC), "unmatched category and mask reject");

		CollisionFilter negativeGroup = .(0x00000001, 0xFFFFFFFF, -1);
		Check(!negativeGroup.ShouldCollide(negativeGroup), "negative group never collides");

		CollisionFilter positiveGroup = .(0x00000001, 0xFFFFFFFF, 1);
		Check(positiveGroup.ShouldCollide(positiveGroup), "positive group always collides");

		CollisionFilter unset = default;
		Check(unset.IsUnset, "zero filter reports unset");
		Check(unset.Normalized.ShouldCollide(.Default), "unset filter normalizes to default");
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
