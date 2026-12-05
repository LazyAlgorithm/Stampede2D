using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Example;

// Headless checks for the P7b Weld (fixed), Friction and Box2D-style Motor
// joints. Run with `Example --test-joint-weld-friction-motor`; no window is
// created.
//
// Covers the rigid weld's pose hold under gravity load and impulse impact, the
// soft weld's deflection and recovery (linear and angular), the friction
// joint's slide/spin arrest with per-axis force/torque caps, the motor joint's
// relative-pose drive with correctionFactor and capped force/torque, the queued
// creation/target/limit setter paths, and snapshot + 0-vs-N parity.
public static class JointWeldFrictionMotorTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestWeldRigidUnderImpactAndLoad();
		TestSoftWeldDeflectsAndRecovers();
		TestWeldHighMassRatio();
		TestAnchoredWeldReactions();
		TestWeldMovingAnchorAndEdits();
		TestFrictionStopsSlideAndSpin();
		TestMotorDrivesToPoseAndCaps();
		TestQueuedCreationAndSetters();
		TestSnapshotAndWorkerParity();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// A weld between a static anchor and an offset dynamic body must hold the
	// body's pose against its own gravity torque (load) and stay essentially
	// coincident through a large linear and angular impulse (impact).
	private static void TestWeldRigidUnderImpactAndLoad()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody anchor = world.AddBody(.(0.0f, 4.0f), 1.0f, true, 0.0f);
		anchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody body = world.AddBody(.(1.2f, 4.0f), 2.0f, false, 1.0f);
		body.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);

		JointId weld = world.AddWeldJoint(anchor.id, body.id, .(1.0f, 4.0f));
		Check(weld.IsValid, "weld joint creates a valid JointId");
		Check(world.GetJointCount() == 1, "active weld joint count is one");

		WeldJoint poolJoint;
		Check(world.TryGetWeldJoint(weld, out poolJoint)
			&& poolJoint.stiffness == 0.0f
			&& Math.Abs(poolJoint.referenceAngle) < 0.0001f,
			"the weld pool starts rigid with the captured reference angle");

		float maxSeparation = 0.0f;
		float maxAngleError = 0.0f;
		bool finite = true;
		for (int tick = 0; tick < 180; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			maxSeparation = Math.Max(maxSeparation, AnchorSeparation(world, weld));
			maxAngleError = Math.Max(maxAngleError, Math.Abs(body.rotation));
			if (body.position.x.IsNaN || body.position.y.IsNaN)
				finite = false;
		}

		Check(finite, "the welded pair stays finite under load");
		Check(Math.Abs(body.position.x - 1.2f) < 0.03f && Math.Abs(body.position.y - 4.0f) < 0.03f,
			scope $"the weld holds the body against its gravity torque (pos {body.position.x}, {body.position.y})");
		Check(maxSeparation < 0.03f,
			scope $"the weld anchors stay coincident under load (max separation {maxSeparation} m)");
		Check(maxAngleError < 0.03f,
			scope $"the weld holds the relative angle under load (max angle {maxAngleError} rad)");

		world.ApplyImpulse(body.id, .(0.0f, -60.0f));
		world.ApplyAngularImpulse(body.id, 30.0f);
		float impactMaxSeparation = 0.0f;
		float impactMaxAngle = 0.0f;
		for (int tick = 0; tick < 120; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			impactMaxSeparation = Math.Max(impactMaxSeparation, AnchorSeparation(world, weld));
			impactMaxAngle = Math.Max(impactMaxAngle, Math.Abs(body.rotation));
		}

		Check(impactMaxSeparation < 0.05f,
			scope $"a welded pair stays rigid under impact (max separation {impactMaxSeparation} m)");
		Check(impactMaxAngle < 0.06f,
			scope $"the impact cannot rotate the welded pair (max angle {impactMaxAngle} rad)");
		Check(Math.Abs(body.position.x - 1.2f) < 0.03f && Math.Abs(body.position.y - 4.0f) < 0.03f,
			scope $"the impact does not displace the welded body (pos {body.position.x}, {body.position.y})");
	}

	// A heavy link carrying a 100x lighter one off a static anchor must end up
	// coincident and still. The frozen baseline tests exercise the reverse load.
	private static void TestWeldHighMassRatio()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody anchor = world.AddBody(.(0.0f, 4.0f), 1.0f, true, 0.0f);
		anchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody inner = world.AddBody(.(0.5f, 4.0f), 10.0f, false, 1.0f);
		inner.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);
		Rigidbody outer = world.AddBody(.(1.0f, 4.0f), 0.1f, false, 1.0f);
		outer.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);
		JointId first = world.AddWeldJoint(anchor.id, inner.id, .(0.25f, 4.0f));
		JointId second = world.AddWeldJoint(inner.id, outer.id, .(0.75f, 4.0f));

		float peak = 0.0f;
		for (int tick = 0; tick < 600; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			peak = Math.Max(peak, Math.Max(AnchorSeparation(world, first), AnchorSeparation(world, second)));
		}
		Vector2D rest = outer.position;
		float jitter = 0.0f;
		for (int tick = 0; tick < 120; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			jitter = Math.Max(jitter, (outer.position - rest).Length);
		}
		float separation = Math.Max(AnchorSeparation(world, first), AnchorSeparation(world, second));
		Console.WriteLine(scope $"weld 1:100 peak {peak} m, final {separation} m, jitter {jitter} m, angle {outer.rotation} rad");
		Check(separation < 0.003f && jitter < 0.0005f, "a high mass ratio weld chain settles accurately without jitter");
	}

	private static void TestAnchoredWeldReactions()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;
		Rigidbody inner = world.AddBody(.(0.5f, 4.0f), 0.1f);
		Rigidbody outer = world.AddBody(.(1.0f, 4.0f), 10.0f);
		inner.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);
		outer.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);
		inner.SetMassProperties(0.1f, .(0.05f, 0.03f), 0.003f);
		outer.SetMassProperties(10.0f, .(0.07f, -0.04f), 0.25f);
		JointId leaf = world.AddWeldJoint(outer.id, inner.id, .(0.75f, 4.0f));
		JointId root = world.AddWeldJoint(inner.id, .(0.25f, 4.0f));

		// At rest, the joint pairs carry their downstream weights and moments
		// about their own anchors. Both COMs are offset from their body origins.
		world.Step(PhysicsSettings.DeltaTime);
		float g = Math.Abs(world.gravity.y);
		Check(world.TryGetJointReaction(leaf, let leafForce, let leafTorque)
			&& Math.Abs(leafForce - 10.0f * g) < 0.01f && Math.Abs(leafTorque - 3.2f * g) < 0.01f,
			"the reversed leaf weld reports its weight and moment about the anchor");
		Check(world.TryGetJointReaction(root, let rootForce, let rootTorque)
			&& Math.Abs(rootForce - 10.1f * g) < 0.01f && Math.Abs(rootTorque - 8.23f * g) < 0.01f,
			"the fixed world weld reports both downstream weights and moments");

		world.SetJointBreakThresholds(root, force: 20.0f * g, torque: 8.0f * g);
		world.Step(PhysicsSettings.DeltaTime);
		Check(world.TryGetJointBreakEvent(0, let broken) && world.GetJointBreakEventCount() == 1
			&& broken.joint == root, "the root breaks on its combined angular reaction");
		world.Step(PhysicsSettings.DeltaTime);
		Check(!world.IsJointValid(root) && world.IsJointValid(leaf), "the paired welds retain independent lifetimes");
	}

	private static void TestWeldMovingAnchorAndEdits()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;
		world.gravity = .Zero;
		SolverSettings settings = .();
		settings.subSteps = 4;
		Check(world.SetSolverSettings(settings), "the moving anchor fixture accepts four substeps");
		Rigidbody pivot = world.AddBody(.(0.0f, 4.0f), isStatic: true);
		Rigidbody inner = world.AddBody(.(0.5f, 4.0f), 0.1f);
		Rigidbody outer = world.AddBody(.(1.0f, 4.0f), 10.0f);
		pivot.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		inner.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);
		outer.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);
		JointId root = world.AddWeldJoint(inner.id, pivot.id, .(0.25f, 4.0f));
		JointId leaf = world.AddWeldJoint(inner.id, outer.id, .(0.75f, 4.0f));

		for (int tick = 0; tick < 120; tick++)
			world.Step(PhysicsSettings.DeltaTime);
		Check(inner.IsSleeping && outer.IsSleeping, "the anchored weld links sleep together");

		pivot.motion = .Kinematic;
		pivot.SetKinematicTarget(.(1.0f, 4.6f), 0.5f, 60);
		world.Step(PhysicsSettings.DeltaTime);
		Check(!inner.IsSleeping && !outer.IsSleeping, "a moving weld anchor wakes both sleeping links");
		float peakGap = 0.0f;
		float peakAngle = 0.0f;
		for (int tick = 0; tick < 59; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			peakGap = Math.Max(peakGap, Math.Max(AnchorSeparation(world, root), AnchorSeparation(world, leaf)));
			peakAngle = Math.Max(peakAngle, Math.Abs(outer.rotation - pivot.rotation));
		}
		Check(peakGap < 0.003f && peakAngle < 0.003f, "both links follow a translating and rotating anchor");

		inner.motion = .Kinematic;
		world.Step(PhysicsSettings.DeltaTime);
		inner.motion = .Dynamic;
		inner.SetMassProperties(0.2f, .(-0.04f, 0.02f), 0.004f);
		world.SetJointWeldSoftness(leaf, 40.0f, 6.0f);
		world.ApplyImpulse(outer.id, .(0.0f, -2.0f));
		for (int tick = 0; tick < 12; tick++)
			world.Step(PhysicsSettings.DeltaTime);
		Check(AnchorSeparation(world, leaf) > 0.003f, "editing a paired weld to soft allows deflection");
		world.SetJointWeldSoftness(leaf, 0.0f, 0.0f);
		for (int tick = 0; tick < 30; tick++)
			world.Step(PhysicsSettings.DeltaTime);
		Check(AnchorSeparation(world, root) < 0.003f && AnchorSeparation(world, leaf) < 0.003f
			&& Math.Abs(outer.rotation - pivot.rotation) < 0.003f,
			"the rigid span recovers after a motion change and live mass and softness edits");
	}

	// A soft weld sags under gravity, then returns to its sag after an extra
	// displacement and after a rotation kick. A rigid weld of the same geometry
	// stays put, which proves the softness is actually active.
	private static void TestSoftWeldDeflectsAndRecovers()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody anchor = world.AddBody(.(0.0f, 4.0f), 1.0f, true, 0.0f);
		anchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody body = world.AddBody(.(0.0f, 3.0f), 1.0f, false, 1.0f);
		body.SetBoxShape(0.2f, 0.1f, 0.0f, 0.5f);

		Rigidbody rigidAnchor = world.AddBody(.(4.0f, 4.0f), 1.0f, true, 0.0f);
		rigidAnchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody rigidBody = world.AddBody(.(4.0f, 3.0f), 1.0f, false, 1.0f);
		rigidBody.SetBoxShape(0.2f, 0.1f, 0.0f, 0.5f);

		JointId weld = world.AddWeldJoint(anchor.id, body.id, .(0.0f, 4.0f));
		JointId rigidWeld = world.AddWeldJoint(rigidAnchor.id, rigidBody.id, .(4.0f, 4.0f));
		world.SetJointWeldSoftness(weld, 40.0f, 6.0f);

		WeldJoint poolJoint;
		world.Step(PhysicsSettings.DeltaTime);
		Check(world.TryGetWeldJoint(weld, out poolJoint)
			&& Math.Abs(poolJoint.stiffness - 40.0f) < 0.0001f
			&& Math.Abs(poolJoint.damping - 6.0f) < 0.0001f,
			"SetJointWeldSoftness stores the soft-weld tune");

		float minY = float.MaxValue;
		for (int tick = 0; tick < 360; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			minY = Math.Min(minY, body.position.y);
		}

		float settledY = body.position.y;
		float expectedSag = 9.81f / 40.0f;
		Check(minY < 3.0f - 0.08f,
			scope $"the soft weld deflects under gravity (min y {minY})");
		Check(Math.Abs(settledY - (3.0f - expectedSag)) < 0.05f,
			scope $"the soft weld settles at its static sag (y {settledY}, expected {3.0f - expectedSag})");
		Check(Math.Abs(body.rotation) < 0.02f,
			scope $"the soft weld holds the relative angle while sagging (rotation {body.rotation})");
		Check(rigidBody.position.y > 3.0f - 0.03f,
			scope $"the rigid weld does not sag (y {rigidBody.position.y})");
		Check(rigidWeld.IsValid, "the rigid comparison weld stays valid");

		world.SetPosition(body.id, .(0.0f, 2.6f));
		world.SetVelocity(body.id, .Zero);
		world.SetAngularVelocity(body.id, 0.0f);
		for (int tick = 0; tick < 360; tick++)
			world.Step(PhysicsSettings.DeltaTime);
		float recoveredY = body.position.y;
		Check(Math.Abs(recoveredY - settledY) < 0.05f,
			scope $"the soft weld recovers from an extra deflection (y {recoveredY} vs {settledY})");

		world.SetRotation(body.id, 0.2f);
		world.SetVelocity(body.id, .Zero);
		world.SetAngularVelocity(body.id, 0.0f);
		for (int tick = 0; tick < 360; tick++)
			world.Step(PhysicsSettings.DeltaTime);
		Check(Math.Abs(body.rotation) < 0.02f,
			scope $"the soft weld recovers from an angular kick (rotation {body.rotation})");
		Check(Math.Abs(body.position.y - settledY) < 0.08f,
			scope $"the angular recovery returns to the linear sag (y {body.position.y})");
	}

	// A friction joint damps a sliding, spinning body to rest within its
	// maxForce * dt / maxTorque * dt caps and keeps it stopped.
	private static void TestFrictionStopsSlideAndSpin()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody anchor = world.AddBody(.(0.0f, 3.0f), 1.0f, true, 0.0f);
		anchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody body = world.AddBody(.(0.0f, 3.0f), 1.0f, false, 0.0f);
		body.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);

		JointId friction = world.AddFrictionJoint(anchor.id, body.id, .(0.0f, 3.0f), 20.0f, 5.0f);
		Check(friction.IsValid, "friction joint creates a valid JointId");
		Check(world.GetJointCount() == 1, "active friction joint count is one");

		FrictionJoint poolJoint;
		Check(world.TryGetFrictionJoint(friction, out poolJoint)
			&& Math.Abs(poolJoint.maxForce - 20.0f) < 0.0001f
			&& Math.Abs(poolJoint.maxTorque - 5.0f) < 0.0001f,
			"the friction pool carries the force/torque caps");

		world.SetVelocity(body.id, .(6.0f, 0.0f));
		world.SetAngularVelocity(body.id, 10.0f);

		float linearCap = 20.0f * PhysicsSettings.DeltaTime;
		float angularCap = 5.0f * PhysicsSettings.DeltaTime;
		float maxLinearImpulse = 0.0f;
		float maxAngularImpulse = 0.0f;
		bool linearCapped = true;
		bool angularCapped = true;
		bool finite = true;
		for (int tick = 0; tick < 180; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);

			FrictionJoint current;
			if (world.TryGetFrictionJoint(friction, out current))
			{
				float linear = Math.Max(Math.Abs(current.linearImpulse.x), Math.Abs(current.linearImpulse.y));
				maxLinearImpulse = Math.Max(maxLinearImpulse, linear);
				maxAngularImpulse = Math.Max(maxAngularImpulse, Math.Abs(current.angularImpulse));
				if (linear > linearCap + 0.00001f)
					linearCapped = false;
				if (Math.Abs(current.angularImpulse) > angularCap + 0.00001f)
					angularCapped = false;
			}

			if (body.position.x.IsNaN || body.position.y.IsNaN)
				finite = false;
		}

		Check(finite, "the friction body stays finite");
		Check(linearCapped, scope $"each friction linear row respects maxForce * dt (max {maxLinearImpulse}, cap {linearCap})");
		Check(angularCapped, scope $"the friction angular row respects maxTorque * dt (max {maxAngularImpulse}, cap {angularCap})");
		Check(maxLinearImpulse > linearCap * 0.99f,
			scope $"the linear cap is actually active while stopping (max {maxLinearImpulse})");
		Check(maxAngularImpulse > angularCap * 0.99f,
			scope $"the torque cap is actually active while stopping (max {maxAngularImpulse})");
		Check(Math.Abs(body.velocity.x) < 0.02f && Math.Abs(body.velocity.y) < 0.02f,
			scope $"friction stops the sliding body (velocity {body.velocity.x})");
		Check(Math.Abs(body.angularVelocity) < 0.02f,
			scope $"friction prevents the body from spinning (angular velocity {body.angularVelocity})");
		Check(body.position.x > 0.05f && body.position.x < 1.0f,
			scope $"the body slides only while the cap allows it (x {body.position.x})");

		float speed;
		Check(world.GetJointSpeed(friction, out speed) && Math.Abs(speed) < 0.02f,
			scope $"the relative angular speed is zero (speed {speed})");

		float stoppedX = body.position.x;
		for (int tick = 0; tick < 180; tick++)
			world.Step(PhysicsSettings.DeltaTime);
		Check(Math.Abs(body.position.x - stoppedX) < 0.01f,
			scope $"the stopped body does not drift (x {body.position.x} vs {stoppedX})");
	}

	// The motor drives a body to a relative position/angle, and with small
	// force/torque caps it approaches slowly while every row stays inside its
	// per-tick impulse budget. Raising the caps lets it finish the move.
	private static void TestMotorDrivesToPoseAndCaps()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody anchor = world.AddBody(.(0.0f, 3.0f), 1.0f, true, 0.0f);
		anchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody body = world.AddBody(.(2.0f, 3.0f), 1.0f, false, 1.0f);
		body.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);

		MotorJointDef def = MotorJointDef.Default();
		def.bodyA = anchor.id;
		def.bodyB = body.id;
		def.linearOffset = .(1.5f, 0.0f);
		def.angularOffset = 0.5f;
		def.correctionFactor = 0.3f;
		def.maxForce = 5000.0f;
		def.maxTorque = 500.0f;
		JointId motor = world.AddMotorJoint(def);
		Check(motor.IsValid, "motor joint creates a valid JointId");
		Check(world.GetJointCount() == 1, "active motor joint count is one");

		MotorJoint poolJoint;
		Check(world.TryGetMotorJoint(motor, out poolJoint)
			&& Math.Abs(poolJoint.linearOffset.x - 1.5f) < 0.0001f
			&& Math.Abs(poolJoint.angularOffset - 0.5f) < 0.0001f
			&& Math.Abs(poolJoint.correctionFactor - 0.3f) < 0.0001f,
			"the motor pool carries the target pose and correction factor");

		for (int tick = 0; tick < 240; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		Check(Math.Abs(body.position.x - 1.5f) < 0.02f && Math.Abs(body.position.y - 3.0f) < 0.02f,
			scope $"the motor drives the body to its linear offset (pos {body.position.x}, {body.position.y})");
		Check(Math.Abs(body.rotation - 0.5f) < 0.02f,
			scope $"the motor drives the body to its angular offset (rotation {body.rotation})");

		float speed;
		Check(world.GetJointSpeed(motor, out speed) && Math.Abs(speed) < 0.02f,
			scope $"the motor settles at its target with no residual spin (speed {speed})");

		float force;
		float torque;
		Check(world.TryGetJointReaction(motor, out force, out torque) && torque <= 500.0f + 0.0001f,
			scope $"the motor reaction torque stays under maxTorque (torque {torque})");

		// Capped motor: the same drive with tiny caps moves far too slowly, and
		// no row's accumulated impulse ever exceeds its per-tick budget.
		PhysicsWorld cappedWorld = scope .(0);
		cappedWorld.useWorldBounds = false;

		Rigidbody cappedAnchor = cappedWorld.AddBody(.(0.0f, 3.0f), 1.0f, true, 0.0f);
		cappedAnchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody cappedBody = cappedWorld.AddBody(.(1.0f, 3.0f), 1.0f, false, 0.0f);
		cappedBody.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);
		// Isolate the torque cap: no rotational drag to help settle the angle.
		cappedBody.angularDamping = 0.0f;

		MotorJointDef cappedDef = MotorJointDef.Default();
		cappedDef.bodyA = cappedAnchor.id;
		cappedDef.bodyB = cappedBody.id;
		cappedDef.linearOffset = .(3.0f, 0.0f);
		cappedDef.angularOffset = 1.0f;
		cappedDef.correctionFactor = 0.5f;
		cappedDef.maxForce = 0.5f;
		cappedDef.maxTorque = 0.2f;
		JointId cappedMotor = cappedWorld.AddMotorJoint(cappedDef);

		float linearCap = 0.5f * PhysicsSettings.DeltaTime;
		float angularCap = 0.2f * PhysicsSettings.DeltaTime;
		bool linearCapped = true;
		bool angularCapped = true;
		for (int tick = 0; tick < 60; tick++)
		{
			cappedWorld.Step(PhysicsSettings.DeltaTime);

			MotorJoint current;
			if (cappedWorld.TryGetMotorJoint(cappedMotor, out current))
			{
				if (Math.Abs(current.linearImpulse.x) > linearCap + 0.00001f
					|| Math.Abs(current.linearImpulse.y) > linearCap + 0.00001f)
					linearCapped = false;
				if (Math.Abs(current.angularImpulse) > angularCap + 0.00001f)
					angularCapped = false;
			}
		}

		float cappedTravel = cappedBody.position.x - 1.0f;
		float cappedAngleError = Math.Abs(cappedBody.rotation - 1.0f);
		Check(linearCapped, "each motor linear row respects maxForce * dt");
		Check(angularCapped, "the motor angular row respects maxTorque * dt");
		Check(cappedTravel < 0.6f,
			scope $"a force-capped motor cannot reach a far target in 60 ticks ({cappedTravel} m)");
		Check(cappedAngleError > 0.2f,
			scope $"a torque-capped motor cannot reach a far angle in 60 ticks (error {cappedAngleError} rad)");

		// Reset the pose, raise the caps and verify the same joint finishes.
		cappedWorld.SetPosition(cappedBody.id, .(1.0f, 3.0f));
		cappedWorld.SetRotation(cappedBody.id, 0.0f);
		cappedWorld.SetVelocity(cappedBody.id, .Zero);
		cappedWorld.SetAngularVelocity(cappedBody.id, 0.0f);
		cappedWorld.SetMotorJointLimits(cappedMotor, 5000.0f, 500.0f);
		for (int tick = 0; tick < 300; tick++)
			cappedWorld.Step(PhysicsSettings.DeltaTime);

		Check(Math.Abs(cappedBody.position.x - 3.0f) < 0.02f && Math.Abs(cappedBody.position.y - 3.0f) < 0.02f,
			scope $"raising the motor caps lets it reach the target (pos {cappedBody.position.x}, {cappedBody.position.y})");
		Check(Math.Abs(cappedBody.rotation - 1.0f) < 0.02f,
			scope $"raising the torque cap lets it reach the target angle (rotation {cappedBody.rotation})");

		cappedWorld.SetMotorJointTarget(cappedMotor, .(0.5f, 0.0f), 0.2f, 0.3f);
		for (int tick = 0; tick < 300; tick++)
			cappedWorld.Step(PhysicsSettings.DeltaTime);
		Check(Math.Abs(cappedBody.position.x - 0.5f) < 0.02f,
			scope $"a re-targeted motor drives to the new linear offset (pos {cappedBody.position.x})");
		Check(Math.Abs(cappedBody.rotation - 0.2f) < 0.02f,
			scope $"a re-targeted motor drives to the new angular offset (rotation {cappedBody.rotation})");
	}

	// Pre-assigned ids plus queued Create commands reproduce the joints a
	// lockstep peer would build, and the queued weld/friction/motor setters
	// reach the new pools.
	private static void TestQueuedCreationAndSetters()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody anchor = world.AddBody(.(0.0f, 3.0f), 1.0f, true, 0.0f);
		anchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody welded = world.AddBody(.(1.5f, 3.0f), 1.0f, false, 1.0f);
		welded.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);
		Rigidbody dragged = world.AddBody(.(4.0f, 3.0f), 1.0f, false, 0.0f);
		dragged.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);
		Rigidbody driven = world.AddBody(.(7.0f, 3.0f), 1.0f, false, 1.0f);
		driven.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);

		WeldJointDef weldDef = WeldJointDef.Default();
		weldDef.bodyA = anchor.id;
		weldDef.bodyB = welded.id;
		weldDef.localAnchorA = .(1.0f, 0.0f);
		weldDef.localAnchorB = .(-0.5f, 0.0f);
		weldDef.stiffness = 25.0f;
		weldDef.damping = 3.0f;
		JointId weldId = world.ReserveJointSlot();
		world.QueueCommand(PhysicsCommand.CreateWeldJoint(weldDef, weldId, world.TickCount, 1));

		FrictionJointDef frictionDef = FrictionJointDef.Default();
		frictionDef.bodyA = dragged.id;
		frictionDef.bodyB = BodyId.Invalid;
		frictionDef.worldAnchorB = .(4.0f, 3.0f);
		frictionDef.maxForce = 12.0f;
		frictionDef.maxTorque = 2.0f;
		JointId frictionId = world.ReserveJointSlot();
		world.QueueCommand(PhysicsCommand.CreateFrictionJoint(frictionDef, frictionId, world.TickCount, 2));

		MotorJointDef motorDef = MotorJointDef.Default();
		motorDef.bodyA = anchor.id;
		motorDef.bodyB = driven.id;
		motorDef.linearOffset = .(7.0f, -0.5f);
		motorDef.angularOffset = 0.4f;
		motorDef.maxForce = 400.0f;
		motorDef.maxTorque = 80.0f;
		JointId motorId = world.ReserveJointSlot();
		world.QueueCommand(PhysicsCommand.CreateMotorJoint(motorDef, motorId, world.TickCount, 3));

		world.Step(PhysicsSettings.DeltaTime);
		Check(world.IsJointValid(weldId), "queued CreateWeldJoint creates the joint");
		Check(world.IsJointValid(frictionId), "queued CreateFrictionJoint creates the joint");
		Check(world.IsJointValid(motorId), "queued CreateMotorJoint creates the joint");
		Check(world.GetJointCount() == 3, "all three queued auxiliary joints are active");

		WeldJoint weld;
		FrictionJoint friction;
		MotorJoint motor;
		Check(world.TryGetWeldJoint(weldId, out weld)
			&& Math.Abs(weld.stiffness - 25.0f) < 0.0001f
			&& Math.Abs(weld.damping - 3.0f) < 0.0001f,
			"the queued weld joint carries its softness");
		Check(world.TryGetFrictionJoint(frictionId, out friction)
			&& Math.Abs(friction.maxForce - 12.0f) < 0.0001f
			&& Math.Abs(friction.maxTorque - 2.0f) < 0.0001f,
			"the queued friction joint carries its caps");
		Check(world.TryGetMotorJoint(motorId, out motor)
			&& Math.Abs(motor.linearOffset.x - 7.0f) < 0.0001f
			&& Math.Abs(motor.linearOffset.y + 0.5f) < 0.0001f
			&& Math.Abs(motor.angularOffset - 0.4f) < 0.0001f,
			"the queued motor joint carries its target pose");

		Vector2D anchorA;
		Vector2D anchorB;
		// The queued weld is soft (25/3), so one processed tick may leave a tiny
		// elastic separation at its anchors.
		Check(world.TryGetJointWorldAnchors(weldId, out anchorA, out anchorB)
			&& (anchorB - anchorA).Length < 0.02f,
			"world-anchor accessors cover the weld joint");
		Check(world.TryGetJointWorldAnchors(frictionId, out anchorA, out anchorB)
			&& (anchorB - anchorA).Length < 0.001f,
			"world-anchor accessors cover the friction joint");

		world.SetJointWeldSoftness(weldId, 60.0f, 8.0f);
		world.SetJointFrictionLimits(frictionId, 5.0f, 1.0f);
		world.SetMotorJointTarget(motorId, .(0.5f, 0.0f), 0.2f, 0.6f);
		world.SetMotorJointLimits(motorId, 8.0f, 3.0f);
		world.Step(PhysicsSettings.DeltaTime);

		world.TryGetWeldJoint(weldId, out weld);
		world.TryGetFrictionJoint(frictionId, out friction);
		world.TryGetMotorJoint(motorId, out motor);
		Check(Math.Abs(weld.stiffness - 60.0f) < 0.0001f && Math.Abs(weld.damping - 8.0f) < 0.0001f,
			"SetJointWeldSoftness updates a weld through the queue");
		Check(Math.Abs(friction.maxForce - 5.0f) < 0.0001f && Math.Abs(friction.maxTorque - 1.0f) < 0.0001f,
			"SetJointFrictionLimits updates a friction joint through the queue");
		Check(Math.Abs(motor.linearOffset.x - 0.5f) < 0.0001f
			&& Math.Abs(motor.angularOffset - 0.2f) < 0.0001f
			&& Math.Abs(motor.correctionFactor - 0.6f) < 0.0001f,
			"SetMotorJointTarget updates a motor joint through the queue");
		Check(Math.Abs(motor.maxForce - 8.0f) < 0.0001f && Math.Abs(motor.maxTorque - 3.0f) < 0.0001f,
			"SetMotorJointLimits updates a motor joint through the queue");
	}

	// Snapshot -> run -> restore -> resimulate reproduces the uninterrupted state
	// bit for bit, and 0-worker vs 4-worker runs agree on every tick.
	private static void TestSnapshotAndWorkerParity()
	{
		const int tickCount = 60;

		PhysicsWorld reference = scope .(4);
		BuildMixedScene(reference);
		for (int tick = 0; tick < tickCount * 3; tick++)
			reference.Step(PhysicsSettings.DeltaTime);

		PhysicsWorld tested = scope .(4);
		BuildMixedScene(tested);
		for (int tick = 0; tick < tickCount; tick++)
			tested.Step(PhysicsSettings.DeltaTime);
		tested.SaveSnapshot();
		for (int tick = 0; tick < tickCount; tick++)
			tested.Step(PhysicsSettings.DeltaTime);
		bool restored = tested.RestoreSnapshot();
		Check(restored, "weld/friction/motor snapshot restores successfully");
		for (int tick = 0; tick < tickCount * 2; tick++)
			tested.Step(PhysicsSettings.DeltaTime);

		Check(tested.TickCount == reference.TickCount,
			scope $"tick count round-trips ({tested.TickCount} vs {reference.TickCount})");
		Check(tested.ComputeStateHash() == reference.ComputeStateHash(),
			"restored weld/friction/motor world resimulates to the uninterrupted state hash");

		PhysicsWorld single = scope .(0);
		PhysicsWorld quad = scope .(4);
		BuildMixedScene(single);
		BuildMixedScene(quad);

		bool identical = true;
		int firstDivergence = -1;
		for (int tick = 0; tick < 300; tick++)
		{
			single.Step(PhysicsSettings.DeltaTime);
			quad.Step(PhysicsSettings.DeltaTime);
			if (single.ComputeStateHash() != quad.ComputeStateHash())
			{
				identical = false;
				if (firstDivergence < 0)
					firstDivergence = tick;
			}
		}

		Check(quad.ValidateConstraintColoring(), "the combined weld span colors its leaf constraints");
		Check(identical, scope $"0-vs-4 worker weld/friction/motor hash parity for 300 ticks (first divergence {firstDivergence})");
		Check(single.GetJointCount() == quad.GetJointCount(), "both worker modes keep the same joint count");
	}

	// Deterministic mixed scene: a rigid weld span, a soft weld, a friction-damped
	// slider and a motor-driven body, all with live rows.
	private static void BuildMixedScene(PhysicsWorld world)
	{
		world.useWorldBounds = false;

		Rigidbody weldAnchor = world.AddBody(.(0.0f, 4.0f), 1.0f, true, 0.0f);
		weldAnchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody welded = world.AddBody(.(1.0f, 4.0f), 1.5f, false, 1.0f);
		welded.SetBoxShape(0.3f, 0.2f, 0.0f, 0.5f);
		world.AddWeldJoint(weldAnchor.id, welded.id, .(0.5f, 4.0f));
		Rigidbody weldedLeaf = world.AddBody(.(1.6f, 4.0f), 150.0f);
		weldedLeaf.SetBoxShape(0.3f, 0.2f, 0.0f, 0.5f);
		world.AddWeldJoint(welded.id, weldedLeaf.id, .(1.3f, 4.0f));
		world.AddFrictionJoint(weldAnchor.id, weldedLeaf.id, .(1.6f, 4.0f), 15.0f, 4.0f);
		world.ApplyImpulse(weldedLeaf.id, .(20.0f, -100.0f));

		Rigidbody softAnchor = world.AddBody(.(4.0f, 4.0f), 1.0f, true, 0.0f);
		softAnchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody soft = world.AddBody(.(4.0f, 3.0f), 1.0f, false, 1.0f);
		soft.SetBoxShape(0.2f, 0.1f, 0.0f, 0.5f);
		JointId softWeld = world.AddWeldJoint(softAnchor.id, soft.id, .(4.0f, 4.0f));
		world.SetJointWeldSoftness(softWeld, 40.0f, 6.0f);

		Rigidbody frictionAnchor = world.AddBody(.(8.0f, 4.0f), 1.0f, true, 0.0f);
		frictionAnchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody slider = world.AddBody(.(8.0f, 4.0f), 1.0f, false, 0.0f);
		slider.SetBoxShape(0.3f, 0.2f, 0.0f, 0.5f);
		world.SetVelocity(slider.id, .(4.0f, 0.0f));
		world.SetAngularVelocity(slider.id, 6.0f);
		world.AddFrictionJoint(frictionAnchor.id, slider.id, .(8.0f, 4.0f), 15.0f, 4.0f);

		Rigidbody motorAnchor = world.AddBody(.(12.0f, 4.0f), 1.0f, true, 0.0f);
		motorAnchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody motorBody = world.AddBody(.(13.0f, 4.0f), 1.0f, false, 1.0f);
		motorBody.SetBoxShape(0.3f, 0.2f, 0.0f, 0.5f);
		world.AddMotorJoint(motorAnchor.id, motorBody.id, .(0.5f, 0.0f), 0.3f, 800.0f, 100.0f);

		Rigidbody faller = world.AddBody(.(16.0f, 4.0f), 1.0f, false, 1.0f);
		faller.SetCircleShape(0.2f, 0.3f, 0.6f);
	}

	private static float AnchorSeparation(PhysicsWorld world, JointId joint)
	{
		Vector2D anchorA;
		Vector2D anchorB;
		if (!world.TryGetJointWorldAnchors(joint, out anchorA, out anchorB))
			return float.MaxValue;
		return (anchorB - anchorA).Length;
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
}
