using System;
using Stampede2D;
using Stampede2D.Bodies;

namespace Example;

// Centre-of-mass frame checks: positions are the body origin, velocity is that of
// the centre of mass. Run with `Example --test-com`.
public static class CenterOfMassTests
{
	private const float Dt = 1.0f / 60.0f;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestFreeSpin();
		TestCompoundAndPointImpulse();
		TestMassEdits();
		TestDrivenAndFrozen();
		TestContactAndJoint();
		TestRotatedCompound();
		TestMomentum();
		TestParity();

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

	private static void CheckNear(Vector2D actual, Vector2D expected, float tolerance, String message)
	{
		Check((actual - expected).Length <= tolerance, scope $"{message} (got {actual.x},{actual.y}, expected {expected.x},{expected.y})");
	}

	private static PhysicsWorld NewWorld()
	{
		PhysicsWorld world = new .();
		world.useWorldBounds = false;
		world.gravity = .Zero;
		return world;
	}

	private static Rigidbody NoDrag(PhysicsWorld world, Rigidbody body)
	{
		world.SetLinearDamping(body.id, 0.0f);
		world.SetAngularDamping(body.id, 0.0f);
		return body;
	}

	private static Vector2D Com(Rigidbody body) => body.position + body.centerOfMass.Rotate(body.rotation);

	// A rotated body with an offset collider: the centre of mass flies straight, the origin orbits it.
	private static void TestFreeSpin()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		Rigidbody body = NoDrag(world, world.AddBody(.(1.0f, 2.0f), computeMassFromDensity: true));
		body.AddCircleShape(0.5f, offset: .(2.0f, 0.0f));
		world.SetRotation(body.id, Math.PI_f * 0.5f);
		CheckNear(Com(body), .(1.0f, 4.0f), 0.0001f, "rotated COM");

		world.SetVelocity(body.id, .(3.0f, 0.0f));
		world.SetAngularVelocity(body.id, 4.0f);
		for (int i = 0; i < 60; i++)
			world.Step(Dt);
		CheckNear(Com(body), .(4.0f, 4.0f), 0.001f, "COM moves at the stored velocity");
		CheckNear(body.position, Com(body) - Vector2D(2.0f, 0.0f).Rotate(body.rotation), 0.0001f, "origin orbits the COM");
		CheckNear(body.velocity, .(3.0f, 0.0f), 0.0001f, "velocity is the COM velocity");
		Vector2D atCom;
		world.TryGetVelocityAtPoint(body.id, Com(body), out atCom);
		CheckNear(atCom, .(3.0f, 0.0f), 0.001f, "point velocity at the COM");
	}

	private static void TestCompoundAndPointImpulse()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		// Equal boxes at x = 1 and x = 3: COM (2,0), central inertia 2 * (2/12 + 1).
		Rigidbody body = NoDrag(world, world.AddBody(.Zero, computeMassFromDensity: true));
		body.AddBoxShape(1.0f, 1.0f, offset: .(1.0f, 0.0f));
		body.AddBoxShape(1.0f, 1.0f, offset: .(3.0f, 0.0f));
		world.ApplyImpulseAtPoint(body.id, .(0.0f, 2.0f), .(2.0f, 0.0f));
		Check(Math.Abs(body.angularVelocity) < 0.0001f, "impulse through the COM does not spin");
		world.ApplyImpulseAtPoint(body.id, .(0.0f, 1.0f), .(3.0f, 0.0f));
		Check(Math.Abs(body.angularVelocity - 1.0f / (2.0f * (1.0f / 6.0f + 1.0f))) < 0.0001f, "spin uses central inertia");
	}

	// L-shaped compound at a rotated pose: COM levers must be rotated with the body.
	private static Rigidbody RotatedCompound(PhysicsWorld world, Vector2D position, float rotation)
	{
		Rigidbody body = NoDrag(world, world.AddBody(position, computeMassFromDensity: true));
		body.AddBoxShape(1.0f, 1.0f, offset: .(1.0f, 0.5f));
		body.AddBoxShape(1.0f, 1.0f, offset: .(2.0f, 0.5f));
		body.AddCircleShape(0.5f, offset: .(2.0f, 1.5f));
		world.SetRotation(body.id, rotation);
		return body;
	}

	private static void TestRotatedCompound()
	{
		PhysicsWorld world = NewWorld();
		PhysicsWorld reference = NewWorld();
		defer { delete world; delete reference; }
		Rigidbody body = RotatedCompound(world, .(1.0f, 2.0f), 2.1f);
		Rigidbody other = RotatedCompound(reference, .(1.0f, 2.0f), 2.1f);

		Vector2D com = Com(body);
		world.ApplyImpulseAtPoint(body.id, .(3.0f, -1.0f), com);
		Check(Math.Abs(body.angularVelocity) < 0.0001f, "rotated compound: impulse at COM does not spin");
		CheckNear(body.velocity, Vector2D(3.0f, -1.0f) * (1.0f / body.mass), 0.0001f, "rotated compound: impulse at COM");
		world.SetVelocity(body.id, .Zero);

		Vector2D force = .(2.0f, 5.0f);
		Vector2D point = com + .(0.7f, -0.3f);
		world.ApplyForceAtPoint(body.id, force, point);
		reference.ApplyForce(other.id, force);
		reference.ApplyTorque(other.id, Vector2D.Cross(point - com, force));
		world.Step(Dt);
		reference.Step(Dt);
		CheckNear(body.velocity, other.velocity, 0.00001f, "point force equals force: linear");
		CheckNear(body.position, other.position, 0.00001f, "point force equals force: pose");
		Check(Math.Abs(body.angularVelocity) > 0.001f && Math.Abs(body.angularVelocity - other.angularVelocity) < 0.00001f,
			"point force equals force plus torque: angular");
	}

	// Total momentum and angular momentum about the world origin. Any solver lever not taken
	// from the COM applies a net couple and breaks the second.
	private static void Momentum(Rigidbody a, Rigidbody b, out Vector2D linear, out float angular)
	{
		linear = .Zero;
		angular = 0.0f;
		Rigidbody[2] bodies = .(a, b);
		for (Rigidbody body in bodies)
		{
			Vector2D p = body.velocity * body.mass;
			linear += p;
			float central = body.inertia - body.mass * body.centerOfMass.LengthSquared;
			angular += Vector2D.Cross(Com(body), p) + central * body.angularVelocity;
		}
	}

	private static void TestMomentum()
	{
		String[6] names = .("revolute", "weld", "distance", "prismatic", "wheel", "contact");
		for (int kind < names.Count)
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			Rigidbody a = RotatedCompound(world, .Zero, 0.0f);
			// The contact case drives b into a; the joint cases start clear of it.
			Rigidbody b = RotatedCompound(world, kind == 5 ? .(3.0f, 0.4f) : .(6.0f, 0.4f), kind == 5 ? 0.3f : 0.0f);
			Vector2D anchor = .(4.0f, 1.0f);
			switch (kind)
			{
			case 0: world.AddRevoluteJoint(a.id, b.id, anchor);
			case 1: world.AddWeldJoint(a.id, b.id, anchor);
			case 2: world.AddDistanceJoint(a.id, b.id, .(2.5f, 1.0f), .(7.0f, 2.0f));
			case 3: world.AddPrismaticJoint(a.id, b.id, anchor, .(1.0f, 0.0f));
			case 4: world.AddWheelJoint(a.id, b.id, anchor, .(0.0f, 1.0f));
			default:
			}
			world.SetVelocity(a.id, .(kind == 5 ? 2.0f : 0.0f, 1.0f));
			world.SetVelocity(b.id, .(kind == 5 ? -2.0f : 0.5f, -1.0f));
			world.SetAngularVelocity(a.id, 0.5f);

			Vector2D linear, endLinear;
			float angular, endAngular;
			Momentum(a, b, out linear, out angular);
			float spin = b.angularVelocity;
			for (int i < 60)
				world.Step(Dt);
			Momentum(a, b, out endLinear, out endAngular);
			Check(Math.Abs(b.angularVelocity - spin) > 0.01f, scope $"{names[kind]}: constraint acted");
			CheckNear(endLinear, linear, 0.01f, scope $"{names[kind]}: linear momentum");
			Check(Math.Abs(endAngular - angular) < 0.02f * Math.Max(1.0f, Math.Abs(angular)),
				scope $"{names[kind]}: angular momentum ({angular} -> {endAngular})");
		}
	}

	private static void TestParity()
	{
		PhysicsWorld single = scope .(0);
		PhysicsWorld quad = scope .(4);
		BuildPile(single);
		BuildPile(quad);
		int mismatches = 0;
		for (int tick < 300)
		{
			single.Step(Dt);
			quad.Step(Dt);
			if (single.ComputeStateHash() != quad.ComputeStateHash())
				mismatches++;
		}
		Check(mismatches == 0, scope $"offset bodies: ST/MT parity ({mismatches} mismatched ticks)");
	}

	private static void BuildPile(PhysicsWorld world)
	{
		world.AddBody(.(0.0f, -1.0f), isStatic: true).AddBoxShape(80.0f, 2.0f);
		BodyId previous = default;
		for (int i < 64)
		{
			Rigidbody body = RotatedCompound(world, .((i % 8) * 2.5f - 10.0f, (i / 8) * 2.5f + 1.0f), (i % 5) * 0.4f);
			if (i % 8 != 0)
				world.AddRevoluteJoint(previous, body.id, body.position, true);
			previous = body.id;
		}
	}

	// Edits keep the origin pose and the stored velocities, even as the COM moves.
	private static void TestMassEdits()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		Rigidbody body = NoDrag(world, world.AddBody(.(5.0f, 5.0f), computeMassFromDensity: true));
		body.AddBoxShape(1.0f, 1.0f);
		ShapeId far = body.AddBoxShape(1.0f, 1.0f, offset: .(2.0f, 0.0f));
		world.SetRotation(body.id, 0.7f);
		world.SetVelocity(body.id, .(1.0f, 2.0f));
		world.SetAngularVelocity(body.id, 3.0f);

		world.SetShapeDensity(far, 3.0f);
		Check(Math.Abs(body.centerOfMass.x - 1.5f) < 0.0001f, "density moves the COM");
		CheckNear(body.position, .(5.0f, 5.0f), 0.0f, "density edit keeps the origin");
		Check(body.rotation == 0.7f && body.angularVelocity == 3.0f, "density edit keeps rotation and spin");
		CheckNear(body.velocity, .(1.0f, 2.0f), 0.0f, "density edit keeps COM velocity");

		world.SetCentreOfMass(body.id, .(0.0f, 1.0f));
		CheckNear(body.position, .(5.0f, 5.0f), 0.0f, "COM override keeps the origin");
		CheckNear(body.velocity, .(1.0f, 2.0f), 0.0f, "COM override keeps COM velocity");
		Vector2D start = Com(body);
		for (int i = 0; i < 30; i++)
			world.Step(Dt);
		CheckNear(Com(body), start + Vector2D(0.5f, 1.0f), 0.001f, "override COM flies straight");
	}

	private static void TestDrivenAndFrozen()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;

		Rigidbody kinematic = NoDrag(world, world.AddBody(.Zero));
		kinematic.AddCircleShape(0.5f, offset: .(2.0f, 0.0f));
		world.SetMotion(kinematic.id, .Kinematic);
		world.SetAngularVelocity(kinematic.id, 2.0f);
		for (int i = 0; i < 30; i++)
			world.Step(Dt);
		CheckNear(kinematic.position, .Zero, 0.0f, "kinematic turns about its origin");
		world.SetKinematicTarget(kinematic.id, .(10.0f, 1.0f), 2.0f);
		world.Step(Dt);
		CheckNear(kinematic.position, .(10.0f, 1.0f), 0.0f, "kinematic target is an origin pose");

		Rigidbody driven = NoDrag(world, world.AddBody(.(0.0f, 20.0f)));
		driven.AddCircleShape(0.5f, offset: .(2.0f, 0.0f));
		world.SetStepTarget(driven.id, .(1.0f, 21.0f), 1.5f);
		world.Step(Dt);
		CheckNear(driven.position, .(1.0f, 21.0f), 0.0f, "step target is an origin pose");
		// COM goes from (2,20) to (1,21) + R(1.5)(2,0).
		CheckNear(driven.velocity, (Vector2D(1.0f, 21.0f) + Vector2D(2.0f, 0.0f).Rotate(1.5f) - .(2.0f, 20.0f)) * 60.0f, 0.01f, "step target leaves COM velocity");

		Rigidbody frozen = NoDrag(world, world.AddBody(.(0.0f, 40.0f), freezeRotation: true));
		frozen.AddCircleShape(0.5f, offset: .(2.0f, 0.0f));
		world.ApplyImpulseAtPoint(frozen.id, .(0.0f, 1.0f), .(0.0f, 40.0f));
		for (int i = 0; i < 60; i++)
			world.Step(Dt);
		CheckNear(frozen.position, .(0.0f, 41.0f), 0.001f, "frozen offset body only translates");
		Check(frozen.rotation == 0.0f, "frozen rotation");
	}

	private static void TestContactAndJoint()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		world.gravity = .(0.0f, -10.0f);

		Rigidbody floor = world.AddBody(.(0.0f, -1.0f), isStatic: true);
		floor.AddBoxShape(40.0f, 2.0f);

		// A collider far from its origin must settle exactly like a centred twin.
		Rigidbody crate = world.AddBody(.(-3.0f, 0.5f), computeMassFromDensity: true);
		crate.AddBoxShape(1.0f, 1.0f, offset: .(3.0f, 0.0f));
		Rigidbody control = world.AddBody(.(8.0f, 0.5f), computeMassFromDensity: true);
		control.AddBoxShape(1.0f, 1.0f);
		for (int i = 0; i < 240; i++)
			world.Step(Dt);
		CheckNear(Com(crate), control.position - .(8.0f, 0.0f), 0.001f, "offset box settles like the centred one");
		Check(Math.Abs(crate.rotation) < 0.01f, scope $"offset box stays flat ({crate.rotation})");

		// Pendulum pinned at its body origin: the offset collider swings below the pin.
		Rigidbody bob = NoDrag(world, world.AddBody(.(10.0f, 10.0f), computeMassFromDensity: true));
		bob.AddCircleShape(0.25f, offset: .(1.0f, 0.0f));
		world.AddRevoluteJoint(bob.id, .(10.0f, 10.0f));
		float lowest = float.MaxValue;
		float worst = 0.0f;
		for (int i = 0; i < 120; i++)
		{
			world.Step(Dt);
			lowest = Math.Min(lowest, Com(bob).y);
			worst = Math.Max(worst, (bob.position - Vector2D(10.0f, 10.0f)).Length);
		}
		Check(lowest < 9.05f, scope $"pendulum reaches the bottom ({lowest})");
		Check(worst < 0.01f, scope $"pin holds ({worst})");
	}
}
