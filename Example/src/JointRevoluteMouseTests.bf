using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Example;

// Headless checks for the P6b Revolute and Mouse joints. Run with
// `Example --test-joint-revolute-mouse`; no window is created.
//
// Covers a pinned pendulum, motor speed/torque capping, both angle limits, mouse
// drag tracking and release, queued setters waking both bodies, steady-state
// limit/motor stability, and snapshot + 0-vs-4-worker rollback parity.
public static class JointRevoluteMouseTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestPinnedPendulum();
		TestMotorSpeedAndTorqueCap();
		TestAngleLimits();
		TestMouseDragAndRelease();
		TestQueuedSettersWakeBodies();
		TestLimitMotorSteadyState();
		TestSnapshotAndWorkerParity();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// A body pinned to a fixed world point swings under gravity but its anchor
	// never separates from the fixed point.
	private static void TestPinnedPendulum()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		nVector2 anchor = .(0.0f, 10.0f);
		Rigidbody body = world.AddBody(.(1.5f, 10.0f), 1.0f);
		body.SetCircleShape(0.2f, 0.0f, 0.5f);

		JointId joint = world.AddRevoluteJoint(body.id, anchor);
		Check(joint.IsValid, "world-anchored revolute joint creates a valid JointId");
		Check(world.IsJointValid(joint), "the new revolute joint is valid in storage");
		Check(world.GetJointCount() == 1, "active revolute joint count is one");

		float maxAnchorError = 0.0f;
		float minY = float.MaxValue;
		float maxAngleMagnitude = 0.0f;
		for (int tick = 0; tick < 400; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);

			nVector2 anchorA;
			nVector2 anchorB;
			world.TryGetJointWorldAnchors(joint, out anchorA, out anchorB);
			maxAnchorError = Math.Max(maxAnchorError, (anchorA - anchorB).Length);

			minY = Math.Min(minY, body.position.y);

			float angle;
			world.GetJointAngle(joint, out angle);
			maxAngleMagnitude = Math.Max(maxAngleMagnitude, Math.Abs(angle));
		}

		Check(maxAnchorError < 0.02f, scope $"pinned pendulum keeps its anchor fixed (max error {maxAnchorError})");
		Check(minY < 9.0f, scope $"the pendulum swings below the anchor under gravity (min y {minY})");
		Check(maxAngleMagnitude > 0.5f, scope $"the pendulum rotates around the pin (max |angle| {maxAngleMagnitude})");

		float centerDistance = (body.position - anchor).Length;
		Check(Math.Abs(centerDistance - 1.5f) < 0.02f,
			scope $"the body center keeps its pin radius (distance {centerDistance})");
	}

	// A motor drives the relative angle to its target speed; the published
	// reaction torque never exceeds maxMotorTorque.
	private static void TestMotorSpeedAndTorqueCap()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, 1.0f);
		body.SetCircleShape(0.2f, 0.2f, 0.5f);

		RevoluteJointDef def = RevoluteJointDef.Default();
		def.bodyA = body.id;
		def.bodyB = BodyId.Invalid;
		def.localAnchorA = .Zero;
		def.worldAnchorB = .Zero;
		def.enableMotor = true;
		def.motorSpeed = 5.0f;
		def.maxMotorTorque = 2.0f;
		JointId joint = world.AddRevoluteJoint(def);
		Check(joint.IsValid, "motorized revolute joint creates a valid JointId");

		float maxTorque = 0.0f;
		float maxSpeed = 0.0f;
		float finalSpeed = 0.0f;
		for (int tick = 0; tick < 300; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);

			float force;
			float torque;
			world.TryGetJointReaction(joint, out force, out torque);
			maxTorque = Math.Max(maxTorque, torque);

			float speed;
			world.GetJointSpeed(joint, out speed);
			maxSpeed = Math.Max(maxSpeed, Math.Abs(speed));
			finalSpeed = speed;
		}

		Check(Math.Abs(finalSpeed - 5.0f) < 0.05f, scope $"motor reaches its target speed ({finalSpeed})");
		Check(maxTorque <= 2.0001f, scope $"motor reaction torque never exceeds the cap (max {maxTorque} N m)");
		Check(maxSpeed < 5.1f, scope $"motor does not overshoot the target speed (max {maxSpeed})");
	}

	// Angle limits stop the body at both bounds without crossing them.
	private static void TestAngleLimits()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, 1.0f, false, 0.0f);
		body.SetCircleShape(0.2f, 0.2f, 0.5f);

		RevoluteJointDef def = RevoluteJointDef.Default();
		def.bodyA = body.id;
		def.bodyB = BodyId.Invalid;
		def.localAnchorA = .Zero;
		def.worldAnchorB = .Zero;
		def.enableLimit = true;
		def.lowerAngle = -0.5f;
		def.upperAngle = 0.5f;
		JointId joint = world.AddRevoluteJoint(def);
		Check(joint.IsValid, "limited revolute joint creates a valid JointId");

		world.SetAngularVelocity(body.id, 4.0f);
		float maxAngle = -float.MaxValue;
		bool reachedUpper = false;
		for (int tick = 0; tick < 240; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			float angle;
			world.GetJointAngle(joint, out angle);
			maxAngle = Math.Max(maxAngle, angle);
			if (angle > 0.45f)
				reachedUpper = true;
		}

		Check(reachedUpper, "the upward swing reaches the upper limit");
		// Allowing one tick of travel (4 rad/s * 1/60 s) plus angular slop.
		Check(maxAngle <= 0.55f, scope $"the upper limit stops the swing (max angle {maxAngle})");

		float finalUpperAngle;
		world.GetJointAngle(joint, out finalUpperAngle);
		float finalUpperSpeed;
		world.GetJointSpeed(joint, out finalUpperSpeed);
		Check(Math.Abs(finalUpperAngle - 0.5f) < 0.05f, scope $"the body settles at the upper bound ({finalUpperAngle})");
		Check(Math.Abs(finalUpperSpeed) < 0.05f, scope $"the body settles at the upper limit (speed {finalUpperSpeed})");

		world.SetAngularVelocity(body.id, -4.0f);
		float minAngle = float.MaxValue;
		bool reachedLower = false;
		for (int tick = 0; tick < 240; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			float angle;
			world.GetJointAngle(joint, out angle);
			minAngle = Math.Min(minAngle, angle);
			if (angle < -0.45f)
				reachedLower = true;
		}

		Check(reachedLower, "the downward swing reaches the lower limit");
		Check(minAngle >= -0.55f, scope $"the lower limit stops the swing (min angle {minAngle})");

		float finalLowerAngle;
		world.GetJointAngle(joint, out finalLowerAngle);
		Check(Math.Abs(finalLowerAngle + 0.5f) < 0.05f, scope $"the body settles at the lower bound ({finalLowerAngle})");
	}

	// A mouse joint pulls the body to its target, follows a queued target move,
	// and releases the body cleanly when destroyed.
	private static void TestMouseDragAndRelease()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, 1.0f);
		body.SetCircleShape(0.2f, 0.2f, 0.5f);

		nVector2 target = .(5.0f, 3.0f);
		JointId joint = world.AddMouseJoint(body.id, target);
		Check(joint.IsValid, "mouse joint creates a valid JointId");
		Check(world.GetJointCount() == 1, "active mouse joint count is one");

		for (int tick = 0; tick < 300; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		float firstDistance = (body.position - target).Length;
		Check(firstDistance < 0.08f, scope $"mouse drag holds the body at its target (distance {firstDistance})");

		nVector2 movedTarget = .(-3.0f, 4.0f);
		world.SetJointTarget(joint, movedTarget);
		for (int tick = 0; tick < 300; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		float movedDistance = (body.position - movedTarget).Length;
		Check(movedDistance < 0.08f, scope $"SetTarget drags the body to the new target (distance {movedDistance})");

		nVector2 releasePosition = body.position;
		world.DestroyJoint(joint);
		world.Step(PhysicsSettings.DeltaTime);
		Check(!world.IsJointValid(joint), "queued DestroyJoint removes the mouse joint");

		for (int tick = 0; tick < 60; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		float fallDistance = releasePosition.y - body.position.y;
		Check(fallDistance > 0.5f, scope $"the released body falls freely under gravity (fell {fallDistance} m)");
	}

	// Motor/limit/target setters wake both connected bodies (and the mouse body).
	private static void TestQueuedSettersWakeBodies()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody bodyA = world.AddBody(.Zero, 1.0f, false, 0.0f);
		bodyA.SetCircleShape(0.2f, 0.2f, 0.5f);
		Rigidbody bodyB = world.AddBody(.(1.0f, 0.0f), 1.0f, false, 0.0f);
		bodyB.SetCircleShape(0.2f, 0.2f, 0.5f);

		JointId hinge = world.AddRevoluteJoint(bodyA.id, bodyB.id, .(0.5f, 0.0f));

		Rigidbody mouseBody = world.AddBody(.(3.0f, 0.0f), 1.0f, false, 0.0f);
		mouseBody.SetCircleShape(0.2f, 0.2f, 0.5f);
		JointId drag = world.AddMouseJoint(mouseBody.id, .(3.0f, 0.0f));
		world.SetJointEnabled(drag, false);

		for (int tick = 0; tick < 600; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		Check(world.IsBodySleeping(bodyA.id), "hinge body A falls asleep");
		Check(world.IsBodySleeping(bodyB.id), "hinge body B falls asleep");
		Check(world.IsBodySleeping(mouseBody.id), "the disabled mouse body falls asleep");

		world.SetJointMotor(hinge, true, 1.0f, 1.0f);
		world.Step(PhysicsSettings.DeltaTime);
		Check(!world.IsBodySleeping(bodyA.id), "SetMotorSpeed wakes hinge body A");
		Check(!world.IsBodySleeping(bodyB.id), "SetMotorSpeed wakes hinge body B");

		world.SetJointMotor(hinge, false, 0.0f, 0.0f);
		world.SetAngularVelocity(bodyA.id, 0.0f);
		world.SetAngularVelocity(bodyB.id, 0.0f);
		for (int tick = 0; tick < 600; tick++)
			world.Step(PhysicsSettings.DeltaTime);
		Check(world.IsBodySleeping(bodyA.id) && world.IsBodySleeping(bodyB.id),
			"the hinge pair sleeps again once the motor is off");

		world.SetJointLimits(hinge, true, -0.5f, 0.5f);
		world.Step(PhysicsSettings.DeltaTime);
		Check(!world.IsBodySleeping(bodyA.id), "SetLimits wakes hinge body A");
		Check(!world.IsBodySleeping(bodyB.id), "SetLimits wakes hinge body B");

		world.SetJointTarget(drag, .(4.0f, 1.0f));
		world.Step(PhysicsSettings.DeltaTime);
		Check(!world.IsBodySleeping(mouseBody.id), "SetTarget wakes the mouse body");
	}

	// A motor pushing into an active limit must reach a quiet steady state: no
	// growing oscillation or alternating limit/motor jitter after 600 ticks.
	private static void TestLimitMotorSteadyState()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, 1.0f, false, 0.0f);
		body.SetCircleShape(0.2f, 0.2f, 0.5f);

		RevoluteJointDef def = RevoluteJointDef.Default();
		def.bodyA = body.id;
		def.bodyB = BodyId.Invalid;
		def.localAnchorA = .Zero;
		def.worldAnchorB = .Zero;
		def.enableLimit = true;
		def.lowerAngle = -0.4f;
		def.upperAngle = 0.4f;
		def.enableMotor = true;
		def.motorSpeed = 6.0f;
		def.maxMotorTorque = 3.0f;
		JointId joint = world.AddRevoluteJoint(def);

		float minAngle = float.MaxValue;
		float maxAngle = -float.MaxValue;
		for (int tick = 0; tick < 600; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			if (tick >= 400)
			{
				float angle;
				world.GetJointAngle(joint, out angle);
				minAngle = Math.Min(minAngle, angle);
				maxAngle = Math.Max(maxAngle, angle);
			}
		}

		float finalSpeed;
		world.GetJointSpeed(joint, out finalSpeed);
		float spread = maxAngle - minAngle;

		Check(maxAngle <= 0.42f, scope $"the motor stays inside the upper limit (max {maxAngle})");
		Check(spread < 0.01f, scope $"limit/motor settle without jitter (angle spread {spread})");
		Check(Math.Abs(finalSpeed) < 0.05f, scope $"the limited motor holds a steady angle (speed {finalSpeed})");
		Check(world.IsJointValid(joint), "the steady limit/motor joint remains valid");
	}

	// Snapshot -> run -> restore -> resimulate reproduces the uninterrupted state
	// bit for bit, and 0-worker vs 4-worker runs agree on every tick.
	private static void TestSnapshotAndWorkerParity()
	{
		const int tickCount = 60;

		PhysicsWorld reference = scope .(4);
		BuildRevoluteMouseScene(reference);
		for (int tick = 0; tick < tickCount * 3; tick++)
			reference.Step(PhysicsSettings.DeltaTime);

		PhysicsWorld tested = scope .(4);
		BuildRevoluteMouseScene(tested);
		for (int tick = 0; tick < tickCount; tick++)
			tested.Step(PhysicsSettings.DeltaTime);
		tested.SaveSnapshot();
		for (int tick = 0; tick < tickCount; tick++)
			tested.Step(PhysicsSettings.DeltaTime);
		bool restored = tested.RestoreSnapshot();
		Check(restored, "revolute/mouse snapshot restores successfully");
		for (int tick = 0; tick < tickCount * 2; tick++)
			tested.Step(PhysicsSettings.DeltaTime);

		Check(tested.TickCount == reference.TickCount,
			scope $"tick count round-trips ({tested.TickCount} vs {reference.TickCount})");
		Check(tested.ComputeStateHash() == reference.ComputeStateHash(),
			"restored revolute/mouse world resimulates to the uninterrupted state hash");

		PhysicsWorld single = scope .(0);
		PhysicsWorld quad = scope .(4);
		BuildRevoluteMouseScene(single);
		BuildRevoluteMouseScene(quad);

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

		Check(identical, scope $"0-vs-4 worker revolute/mouse hash parity for 300 ticks (first divergence {firstDivergence})");
		Check(single.GetJointCount() == quad.GetJointCount(), "both worker modes keep the same joint count");
	}

	// Deterministic mixed joint scene: a pinned pendulum, a motorized limited
	// hinge, a dragged body, and a distance chain for cross-type coverage.
	private static void BuildRevoluteMouseScene(PhysicsWorld world)
	{
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.Zero, 1.0f, true, 0.0f);
		floor.SetBoxShape(20.0f, 0.5f, 0.0f, 0.7f);

		Rigidbody pendulum = world.AddBody(.(3.0f, 6.0f), 1.0f);
		pendulum.SetCircleShape(0.2f, 0.1f, 0.5f);
		world.AddRevoluteJoint(pendulum.id, .(3.0f, 7.0f));

		Rigidbody hub = world.AddBody(.(6.0f, 5.0f), 1.0f);
		hub.SetCircleShape(0.3f, 0.1f, 0.5f);
		RevoluteJointDef def = RevoluteJointDef.Default();
		def.bodyA = hub.id;
		def.bodyB = BodyId.Invalid;
		def.localAnchorA = .Zero;
		def.worldAnchorB = hub.position;
		def.enableLimit = true;
		def.lowerAngle = -0.6f;
		def.upperAngle = 0.6f;
		def.enableMotor = true;
		def.motorSpeed = 2.0f;
		def.maxMotorTorque = 1.5f;
		world.AddRevoluteJoint(def);

		Rigidbody dragged = world.AddBody(.(9.0f, 3.0f), 1.0f);
		dragged.SetCircleShape(0.25f, 0.1f, 0.5f);
		world.AddMouseJoint(dragged.id, .(10.0f, 4.0f), 1000.0f, 5.0f, 0.7f);

		Rigidbody chain = world.AddBody(.(12.0f, 5.0f), 1.0f);
		chain.SetBoxShape(0.4f, 0.2f, 0.1f, 0.5f);
		world.AddDistanceJoint(chain.id, .(12.0f, 7.0f), 2.0f);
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
