using System;
using Stampede2D;
using Stampede2D.Bodies;

namespace Example;

// Headless checks for mass properties and body limits. Run with `Example --test-mass-properties`.
public static class MassPropertiesTests
{
	private const float Dt = 1.0f / 60.0f;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestAnalytic();
		TestPrecedence();
		TestAdditionalMass();
		TestOffCentreTorque();
		TestSpeedClamps();
		TestAxisLocks();
		TestVelocityAtPoint();
		TestSnapshot();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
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

	private static void CheckNear(float actual, float expected, float tolerance, String message)
	{
		checks++;
		if (Math.Abs(actual - expected) > tolerance)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {message} (got {actual}, expected {expected})");
		}
	}

	private static PhysicsWorld NewWorld()
	{
		PhysicsWorld world = new .();
		world.useWorldBounds = false;
		world.gravity = .Zero;
		return world;
	}

	private static void TestAnalytic()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		Rigidbody plank = world.AddBody(.Zero, computeMassFromDensity: true);
		plank.AddBoxShape(2.0f, 1.0f);
		CheckNear(plank.mass, 2.0f, 0.0001f, "box mass");
		CheckNear(plank.centerOfMass.x, 0.0f, 0.0001f, "box CoM");
		CheckNear(plank.GetInertia(), 2.0f * 5.0f / 12.0f, 0.0001f, "box inertia");

		Rigidbody disk = world.AddBody(.Zero, computeMassFromDensity: true);
		disk.AddCircleShape(1.0f, offset: .(3.0f, 0.0f));
		float pi = Math.PI_f;
		CheckNear(disk.mass, pi, 0.0001f, "offset circle mass");
		CheckNear(disk.centerOfMass.x, 3.0f, 0.0001f, "offset circle CoM");
		CheckNear(disk.GetInertia(), 0.5f * pi + 9.0f * pi, 0.001f, "offset circle inertia about origin");

		Rigidbody pair = world.AddBody(.Zero, computeMassFromDensity: true);
		pair.AddBoxShape(2.0f, 1.0f, offset: .(-1.0f, 0.0f));
		pair.AddCircleShape(0.5f, offset: .(2.0f, 0.0f));
		float m2 = pi * 0.25f;
		float total = 2.0f + m2;
		CheckNear(pair.mass, total, 0.0001f, "compound mass");
		CheckNear(pair.centerOfMass.x, (-2.0f + 2.0f * m2) / total, 0.0001f, "compound CoM");
		CheckNear(pair.GetInertia(), (2.0f * 5.0f / 12.0f + 2.0f) + (0.5f * m2 * 0.25f + m2 * 4.0f), 0.001f, "compound inertia");
	}

	private static void TestPrecedence()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		Rigidbody body = world.AddBody(.Zero, computeMassFromDensity: true);
		body.AddBoxShape(2.0f, 1.0f);

		body.SetMass(10.0f);
		CheckNear(body.mass, 10.0f, 0.0001f, "SetMass overrides density");
		CheckNear(body.GetInertia(), 10.0f * 5.0f / 12.0f, 0.0001f, "SetMass scales inertia");
		Check(!body.usesDensityMass, "SetMass leaves density mode");

		body.SetMassProperties(4.0f, .(1.0f, 0.5f), 7.0f);
		CheckNear(body.mass, 4.0f, 0.0001f, "SetMassProperties mass");
		CheckNear(body.centerOfMass.y, 0.5f, 0.0001f, "SetMassProperties CoM");
		CheckNear(body.GetInertia(), 7.0f, 0.0001f, "SetMassProperties inertia");

		body.AddCircleShape(0.5f, offset: .(5.0f, 0.0f));
		CheckNear(body.mass, 4.0f, 0.0001f, "mass stays authoritative after adding a shape");
		CheckNear(body.centerOfMass.x, 1.0f, 0.0001f, "CoM stays authoritative after adding a shape");
		CheckNear(body.GetInertia(), 7.0f, 0.0001f, "inertia stays authoritative after adding a shape");

		body.SetCentreOfMass(.(-2.0f, 0.0f));
		CheckNear(body.centerOfMass.x, -2.0f, 0.0001f, "SetCentreOfMass");

		body.SetMassFromDensity();
		float expected = 2.0f + Math.PI_f * 0.25f;
		Check(body.usesDensityMass, "density mode selected again");
		CheckNear(body.mass, expected, 0.0001f, "density mode restores shape mass");
		Check(Math.Abs(body.centerOfMass.x + 2.0f) > 0.1f, "density mode drops the CoM override");
	}

	private static void TestAdditionalMass()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		Rigidbody body = world.AddBody(.Zero, mass: 2.0f);
		body.SetMassProperties(2.0f, .(1.0f, 0.0f), 3.0f);
		body.SetAdditionalMass(3.0f);
		world.ApplyImpulse(body.id, .(5.0f, 0.0f));
		CheckNear(body.velocity.x, 1.0f, 0.0001f, "impulse divides by base + additional mass");
		CheckNear(body.mass, 2.0f, 0.0001f, "base mass unchanged");

		Rigidbody density = world.AddBody(.Zero, computeMassFromDensity: true);
		density.AddCircleShape(1.0f, offset: .(2.0f, 0.0f));
		float baseInertia = density.GetInertia();
		density.SetAdditionalMass(1.0f);
		CheckNear(density.GetInertia(), baseInertia + 4.0f, 0.001f, "additional point mass adds m*|com|^2");
	}

	private static void TestOffCentreTorque()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		Rigidbody body = world.AddBody(.Zero, mass: 1.0f);
		body.SetMassProperties(1.0f, .(1.0f, 0.0f), 2.0f);
		body.angularDamping = 0.0f;
		// One unit from the CoM; inertia 2 about the origin is 1 about the CoM.
		world.ApplyForceAtPoint(body.id, .(0.0f, 1.0f), .(2.0f, 0.0f));
		world.Step(Dt);
		CheckNear(body.angularVelocity, Dt, 0.00001f, "force off the CoM produces torque / central inertia");
		CheckNear(body.velocity.y, Dt, 0.00001f, "force produces linear acceleration");
	}

	private static void TestSpeedClamps()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		Rigidbody body = world.AddBody(.Zero, mass: 1.0f);
		body.linearDamping = 0.0f;
		body.angularDamping = 0.0f;
		body.velocity = .(30.0f, 40.0f);
		body.angularVelocity = 9.0f;
		world.Step(Dt);
		CheckNear(body.velocity.Length, 50.0f, 0.001f, "no cap by default");
		CheckNear(body.angularVelocity, 9.0f, 0.0001f, "no angular cap by default");

		body.SetSpeedLimits(5.0f, 2.0f);
		world.Step(Dt);
		CheckNear(body.velocity.Length, 5.0f, 0.001f, "linear cap");
		CheckNear(body.velocity.x / body.velocity.y, 0.75f, 0.001f, "cap keeps direction");
		CheckNear(body.angularVelocity, 2.0f, 0.0001f, "angular cap");

		body.SetSpeedLimits(0.0f, 0.0f);
		body.velocity = .(30.0f, 0.0f);
		world.Step(Dt);
		CheckNear(body.velocity.x, 30.0f, 0.001f, "cap disabled again");
	}

	private static void TestAxisLocks()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		Rigidbody body = world.AddBody(.(1.0f, 2.0f), mass: 1.0f);
		body.AddCircleShape(0.5f);
		body.SetPositionLocks(true, false);
		body.velocity = .(3.0f, 3.0f);
		for (int i = 0; i < 30; i++)
			world.Step(Dt);
		CheckNear(body.position.x, 1.0f, 0.00001f, "locked X does not move");
		Check(body.position.y > 3.0f, "free Y moves");

		body.SetPositionLocks(false, true);
		body.velocity = .(3.0f, 3.0f);
		float y = body.position.y;
		for (int i = 0; i < 30; i++)
			world.Step(Dt);
		CheckNear(body.position.y, y, 0.00001f, "locked Y does not move");
		Check(body.position.x > 2.0f, "free X moves");
	}

	private static void TestVelocityAtPoint()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		Rigidbody body = world.AddBody(.(1.0f, 1.0f), mass: 1.0f);
		body.velocity = .(1.0f, 0.0f);
		body.angularVelocity = 2.0f;
		Vector2D v = body.GetVelocityAtPoint(.(1.0f, 2.0f));
		CheckNear(v.x, -1.0f, 0.0001f, "velocity at point x");
		CheckNear(v.y, 0.0f, 0.0001f, "velocity at point y");
	}

	private static void TestSnapshot()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		Rigidbody body = world.AddBody(.Zero, mass: 1.0f);
		body.AddBoxShape(1.0f, 1.0f);
		body.SetMassProperties(4.0f, .(0.5f, 0.0f), 3.0f);
		body.SetAdditionalMass(1.0f);
		body.SetSpeedLimits(7.0f, 3.0f);
		body.SetPositionLocks(true, false);
		world.SaveSnapshot();

		body.SetMassFromDensity();
		body.SetAdditionalMass(0.0f);
		body.SetSpeedLimits(0.0f, 0.0f);
		body.SetPositionLocks(false, false);

		Check(world.RestoreSnapshot(), "restore succeeds");
		CheckNear(body.mass, 4.0f, 0.0001f, "restored mass");
		CheckNear(body.centerOfMass.x, 0.5f, 0.0001f, "restored CoM");
		CheckNear(body.GetInertia(), 3.0f, 0.0001f, "restored inertia");
		BodyExtras extra;
		Check(world.TryGetBodyExtras(body.id, out extra), "extras readable");
		CheckNear(extra.additionalMass, 1.0f, 0.0001f, "restored additional mass");
		CheckNear(extra.maxLinearSpeed, 7.0f, 0.0001f, "restored linear cap");
		CheckNear(extra.maxAngularSpeed, 3.0f, 0.0001f, "restored angular cap");
		body.velocity = .(5.0f, 0.0f);
		world.Step(Dt);
		CheckNear(body.position.x, 0.0f, 0.00001f, "restored X lock");
		body.SetMassFromDensity();
		body.SetMassProperties(4.0f, .(0.5f, 0.0f), 3.0f);
		CheckNear(body.GetInertia(), 3.0f, 0.0001f, "overrides still stick after restore");
	}
}
