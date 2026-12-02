using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Globals;

namespace Example;

// Headless checks for per-shape density and the two body mass modes. Run with
// `Example --test-density`; no window is created.
public static class DensityTests
{
	private static int checks;
	private static int failures;

	private const float Dt = 1.0f / 60.0f;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestDensityDerivedMass();
		TestDensityWeightsExplicitMass();
		TestDensityModeTracksShapeEdits();
		TestSetMassLeavesDensityMode();
		TestZeroDensityIsMassless();
		TestSnapshotRestoresDensity();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	private static void TestDensityDerivedMass()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, computeMassFromDensity: true);
		Check(body.usesDensityMass, "density mode is selected at creation");

		body.AddCircleShape(0.5f, density: 2.0f);

		float area = Math.PI_f * 0.5f * 0.5f;
		float mass = area * 2.0f;

		CheckNear(body.mass, mass, 0.00001f, "mass is area * density");
		CheckNear(body.inertia, 0.5f * mass * 0.5f * 0.5f, 0.00001f, "inertia follows the derived mass");
		CheckNear(body.centerOfMass.x, 0.0f, 0.00001f, "centered shape keeps the center of mass at the origin");
		CheckNear(body.centerOfMass.y, 0.0f, 0.00001f, "centered shape keeps the center of mass at the origin");

		body.Destroy();
	}

	private static void TestDensityWeightsExplicitMass()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, mass: 6.0f);
		body.AddCircleShape(0.5f, offset: .(-1.0f, 0.0f), density: 2.0f);
		body.AddBoxShape(2.0f, 1.0f, offset: .(1.0f, 0.0f), density: 1.0f);

		CheckNear(body.mass, 6.0f, 0.000001f, "explicit body mass is preserved");
		Check(!body.usesDensityMass, "explicit mass mode stays selected");

		// The explicit mass is shared by area * density, not by area alone.
		float circleWeight = Math.PI_f * 0.5f * 0.5f * 2.0f;
		float boxWeight = 2.0f * 1.0f * 1.0f;
		float totalWeight = circleWeight + boxWeight;
		float circleMass = 6.0f * circleWeight / totalWeight;
		float boxMass = 6.0f * boxWeight / totalWeight;

		float expectedCentroidX = (circleMass * -1.0f + boxMass * 1.0f) / 6.0f;
		float expectedInertia = circleMass * (0.5f * 0.5f * 0.5f + 1.0f * 1.0f)
			+ boxMass * ((2.0f * 2.0f + 1.0f * 1.0f) / 12.0f + 1.0f * 1.0f);

		CheckNear(body.centerOfMass.x, expectedCentroidX, 0.00001f, "density re-weights the explicit mass centroid");
		CheckNear(body.inertia, expectedInertia, 0.0001f, "density re-weights the explicit mass inertia");

		body.Destroy();
	}

	private static void TestDensityModeTracksShapeEdits()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, computeMassFromDensity: true);
		body.AddBoxShape(2.0f, 1.0f, density: 1.0f);
		ShapeId second = body.AddBoxShape(1.0f, 1.0f, density: 3.0f);

		CheckNear(body.mass, 5.0f, 0.00001f, "mass sums every shape's area * density");

		Check(body.SetShapeDensity(second, 1.0f), "SetShapeDensity accepts a live shape");
		world.Step(Dt);

		float density;
		Check(body.TryGetShapeDensity(second, out density), "shape density can be read back");
		CheckNear(density, 1.0f, 0.00001f, "shape density round-trips through the setter");
		CheckNear(body.mass, 3.0f, 0.00001f, "density changes recompute the body mass");

		body.RemoveShape(second);
		world.Step(Dt);
		CheckNear(body.mass, 2.0f, 0.00001f, "removing a shape recomputes the body mass");

		body.Destroy();
	}

	private static void TestSetMassLeavesDensityMode()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, computeMassFromDensity: true);
		body.AddBoxShape(2.0f, 1.0f, density: 1.0f);
		CheckNear(body.mass, 2.0f, 0.00001f, "density mode starts from the shape mass");

		body.mass = 7.0f;
		world.Step(Dt);
		CheckNear(body.mass, 7.0f, 0.00001f, "explicit SetMass wins over the derived mass");
		Check(!body.usesDensityMass, "SetMass switches the body back to explicit mode");

		body.AddBoxShape(1.0f, 1.0f, density: 4.0f);
		CheckNear(body.mass, 7.0f, 0.00001f, "later shape edits keep the explicit mass");
		Check(body.usesDensityMass == false, "later shape edits keep explicit mode");

		body.SetMassFromDensity();
		world.Step(Dt);
		Check(body.usesDensityMass, "SetMassFromDensity re-enables density mode");
		CheckNear(body.mass, 6.0f, 0.00001f, "density mode re-derives the total mass");

		body.Destroy();
	}

	private static void TestZeroDensityIsMassless()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.(0.0f, 10.0f), computeMassFromDensity: true);
		body.AddCircleShape(0.5f, density: 0.0f);

		CheckNear(body.mass, 0.0f, 0.000001f, "zero density gives zero mass");

		// Gravity is integrated as an acceleration for every dynamic body, but
		// impulses scale by inverse mass, so a massless body cannot be pushed.
		body.ApplyImpulse(.(100.0f, 0.0f));
		CheckNear(body.velocity.x, 0.0f, 0.000001f, "a massless dynamic body ignores linear impulses");

		body.Destroy();
	}

	private static void TestSnapshotRestoresDensity()
	{
		PhysicsWorld world = scope .();
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, computeMassFromDensity: true);
		ShapeId shape = body.AddBoxShape(2.0f, 1.0f, density: 2.0f);
		float massAtSave = body.mass;

		world.SaveSnapshot();

		Check(body.SetShapeDensity(shape, 5.0f), "density changes before the snapshot rollback");
		world.Step(Dt);
		CheckNear(body.mass, 10.0f, 0.00001f, "density change is applied before rollback");

		Check(world.RestoreSnapshot(), "snapshot restores a density-mode body");
		Check(body.usesDensityMass, "snapshot restores the mass mode");
		CheckNear(body.mass, massAtSave, 0.00001f, "snapshot restores the derived mass");

		float density;
		Check(body.TryGetShapeDensity(shape, out density), "shape density survives the snapshot");
		CheckNear(density, 2.0f, 0.00001f, "snapshot restores the shape density");

		body.Destroy();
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
