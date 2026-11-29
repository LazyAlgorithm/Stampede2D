using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Example;

// Headless checks for the P7a Prismatic (slider) and Wheel joints. Run with
// `Example --test-joint-prismatic-wheel`; no window is created.
//
// Covers the slider axis lock and rotation hold, both translation limits,
// motor drive with the maxMotorForce * dt cap, wheel suspension compression and
// rebound, motor-driven rolling without off-axis drift, the queued
// creation/motor/limit/suspension setter paths, and snapshot + 0-vs-N parity.
public static class JointPrismaticWheelTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestPrismaticAxisLock();
		TestPrismaticTranslationLimits();
		TestPrismaticMotorForceCap();
		TestWheelSuspensionCompression();
		TestWheelMotorRolling();
		TestSuspensionFollowsTerrain();
		TestQueuedCreationAndSetters();
		TestSnapshotAndWorkerParity();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// The slider may only travel along its axis: a sideways velocity and an
	// angular velocity are both absorbed by the perpendicular and angular rows.
	private static void TestPrismaticAxisLock()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody anchor = world.AddBody(.(0.0f, 3.0f), 1.0f, true, 0.0f);
		anchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody slider = world.AddBody(.(0.0f, 3.0f), 1.0f, false, 1.0f);
		slider.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);

		JointId joint = world.AddPrismaticJoint(anchor.id, slider.id, .(0.0f, 3.0f), .(1.0f, 0.0f));
		Check(joint.IsValid, "prismatic joint creates a valid JointId");
		Check(world.GetJointCount() == 1, "active prismatic joint count is one");

		PrismaticJoint poolJoint;
		Check(world.TryGetPrismaticJoint(joint, out poolJoint)
			&& Math.Abs(poolJoint.localAxisA.x - 1.0f) < 0.0001f
			&& Math.Abs(poolJoint.localAxisA.y) < 0.0001f,
			"the prismatic pool carries the normalized local axis");

		world.SetVelocity(slider.id, .(4.0f, 3.0f));
		world.SetAngularVelocity(slider.id, 5.0f);

		bool finite = true;
		for (int tick = 0; tick < 180; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			if (slider.position.x.IsNaN || slider.position.y.IsNaN)
				finite = false;
		}

		float translation;
		float speed;
		bool translationReadable = world.GetJointTranslation(joint, out translation);
		bool speedReadable = world.GetJointSpeed(joint, out speed);

		Check(finite, "the slider stays finite while locked to its axis");
		Check(Math.Abs(slider.position.y - 3.0f) < 0.02f,
			scope $"the slider never leaves its axis (y {slider.position.y})");
		Check(Math.Abs(slider.rotation) < 0.02f,
			scope $"the slider cannot rotate relative to the anchor (rotation {slider.rotation})");
		Check(Math.Abs(slider.angularVelocity) < 0.02f,
			scope $"the angular row kills sideways spin (angular velocity {slider.angularVelocity})");
		Check(slider.position.x > 1.0f, scope $"the slider travels along the axis (x {slider.position.x})");
		Check(translationReadable && Math.Abs(translation - slider.position.x) < 0.001f,
			scope $"GetJointTranslation reports the travel along the axis ({translation})");
		Check(speedReadable && Math.Abs(speed - 4.0f) < 0.05f,
			scope $"GetJointSpeed reports the axial speed ({speed} m/s)");
	}

	// Hard translation limits stop the slider at both bounds and hold it there
	// without drifting over repeated reversals.
	private static void TestPrismaticTranslationLimits()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody anchor = world.AddBody(.(0.0f, 3.0f), 1.0f, true, 0.0f);
		anchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody slider = world.AddBody(.(0.0f, 3.0f), 1.0f, false, 1.0f);
		slider.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);

		JointId joint = world.AddPrismaticJoint(anchor.id, slider.id, .(0.0f, 3.0f), .(1.0f, 0.0f));
		world.SetJointLimits(joint, true, -1.0f, 1.0f);

		bool upperOk = true;
		bool lowerOk = true;
		bool settled = true;
		for (int cycle = 0; cycle < 3; cycle++)
		{
			world.SetVelocity(slider.id, .(6.0f, 0.0f));
			float maxTranslation = -float.MaxValue;
			for (int tick = 0; tick < 300; tick++)
			{
				world.Step(PhysicsSettings.DeltaTime);
				float translation;
				world.GetJointTranslation(joint, out translation);
				maxTranslation = Math.Max(maxTranslation, translation);
			}

			float upperTranslation;
			float upperSpeed;
			world.GetJointTranslation(joint, out upperTranslation);
			world.GetJointSpeed(joint, out upperSpeed);
			if (maxTranslation > 1.02f || Math.Abs(upperTranslation - 1.0f) > 0.03f)
				upperOk = false;
			if (Math.Abs(upperSpeed) > 0.05f)
				settled = false;

			world.SetVelocity(slider.id, .(-6.0f, 0.0f));
			float minTranslation = float.MaxValue;
			for (int tick = 0; tick < 300; tick++)
			{
				world.Step(PhysicsSettings.DeltaTime);
				float translation;
				world.GetJointTranslation(joint, out translation);
				minTranslation = Math.Min(minTranslation, translation);
			}

			float lowerTranslation;
			float lowerSpeed;
			world.GetJointTranslation(joint, out lowerTranslation);
			world.GetJointSpeed(joint, out lowerSpeed);
			if (minTranslation < -1.02f || Math.Abs(lowerTranslation + 1.0f) > 0.03f)
				lowerOk = false;
			if (Math.Abs(lowerSpeed) > 0.05f)
				settled = false;
		}

		Check(upperOk, "the prismatic upper limit stops every forward run at +1 m");
		Check(lowerOk, "the prismatic lower limit stops every backward run at -1 m");
		Check(settled, "the slider has no residual axial speed when it reaches a bound");
	}

	// The motor drives the slider to its target speed when the force cap allows
	// it, and while capped the per-tick motor impulse never exceeds
	// maxMotorForce * dt. Gravity is perpendicular to the axis so the motor
	// impulse is not polluted by the weight support.
	private static void TestPrismaticMotorForceCap()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody anchor = world.AddBody(.(0.0f, 3.0f), 1.0f, true, 0.0f);
		anchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody slider = world.AddBody(.(0.0f, 3.0f), 10.0f, false, 1.0f);
		slider.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);

		PrismaticJointDef def = PrismaticJointDef.Default();
		def.bodyA = anchor.id;
		def.bodyB = slider.id;
		def.localAxisA = .(1.0f, 0.0f);
		def.enableMotor = true;
		def.motorSpeed = 3.0f;
		def.maxMotorForce = 0.5f;
		JointId joint = world.AddPrismaticJoint(def);
		Check(joint.IsValid, "motorized prismatic joint creates a valid JointId");

		float cap = 0.5f * PhysicsSettings.DeltaTime;
		float maxMotorImpulse = 0.0f;
		for (int tick = 0; tick < 60; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			PrismaticJoint current;
			if (world.TryGetPrismaticJoint(joint, out current))
				maxMotorImpulse = Math.Max(maxMotorImpulse, Math.Abs(current.motorImpulse));
		}

		float cappedSpeed;
		world.GetJointSpeed(joint, out cappedSpeed);
		Check(maxMotorImpulse <= cap + 0.00001f,
			scope $"the prismatic motor impulse is capped by maxMotorForce * dt (max {maxMotorImpulse}, cap {cap})");
		Check(maxMotorImpulse > cap * 0.9f,
			scope $"the capped motor still pushes at its force limit (impulse {maxMotorImpulse})");
		Check(cappedSpeed < 1.0f,
			scope $"a force-capped motor cannot reach its target speed (speed {cappedSpeed} m/s)");

		world.SetJointMotor(joint, true, 3.0f, 1000.0f);
		for (int tick = 0; tick < 180; tick++)
			world.Step(PhysicsSettings.DeltaTime);
		float freeSpeed;
		world.GetJointSpeed(joint, out freeSpeed);
		float freeTranslation;
		world.GetJointTranslation(joint, out freeTranslation);
		Check(Math.Abs(freeSpeed - 3.0f) < 0.05f,
			scope $"an uncapped prismatic motor reaches its target speed ({freeSpeed} m/s)");
		Check(freeTranslation > 2.0f,
			scope $"the motorized slider travels along the axis (translation {freeTranslation} m)");
	}

	// A wheel hanging from a static chassis compresses its suspension under
	// gravity, rebounds past rest after an upward kick, and settles back without
	// leaving its axle sideways.
	private static void TestWheelSuspensionCompression()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody chassis = world.AddBody(.(0.0f, 3.0f), 1.0f, true, 0.0f);
		chassis.SetBoxShape(0.3f, 0.2f, 0.0f, 0.5f);
		Rigidbody wheel = world.AddBody(.(0.0f, 2.0f), 1.0f, false, 1.0f);
		wheel.SetCircleShape(0.25f, 0.2f, 0.5f);

		JointId joint = world.AddWheelJoint(chassis.id, wheel.id, .(0.0f, 2.0f), .(0.0f, 1.0f));
		Check(joint.IsValid, "wheel joint creates a valid JointId");
		Check(world.GetJointCount() == 1, "active wheel joint count is one");

		WheelJoint poolJoint;
		Check(world.TryGetWheelJoint(joint, out poolJoint), "the wheel pool is readable");

		world.SetJointSuspension(joint, 2.0f, 0.3f);
		world.Step(PhysicsSettings.DeltaTime);
		world.TryGetWheelJoint(joint, out poolJoint);
		Check(Math.Abs(poolJoint.frequency - 2.0f) < 0.0001f && Math.Abs(poolJoint.dampingRatio - 0.3f) < 0.0001f,
			"SetJointSuspension stores the suspension tune");

		float minTranslation = float.MaxValue;
		for (int tick = 0; tick < 480; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			float translation;
			world.GetJointTranslation(joint, out translation);
			minTranslation = Math.Min(minTranslation, translation);
		}

		float settledTranslation;
		float settledSpeed;
		world.GetJointTranslation(joint, out settledTranslation);
		world.GetJointSpeed(joint, out settledSpeed);
		Check(minTranslation < -0.03f,
			scope $"gravity compresses the suspension (min translation {minTranslation} m)");
		Check(settledTranslation < -0.01f && settledTranslation > -0.12f,
			scope $"the suspension settles into a small sag ({settledTranslation} m)");
		Check(Math.Abs(settledSpeed) < 0.02f,
			scope $"the suspension comes to rest ({settledSpeed} m/s)");
		Check(Math.Abs(wheel.position.x) < 0.005f,
			scope $"the wheel never drifts off its axle (x {wheel.position.x})");

		world.SetVelocity(wheel.id, .(0.0f, 4.0f));
		float maxRebound = -float.MaxValue;
		for (int tick = 0; tick < 120; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			float translation;
			world.GetJointTranslation(joint, out translation);
			maxRebound = Math.Max(maxRebound, translation);
		}

		Check(maxRebound > 0.05f,
			scope $"the suspension rebounds past its rest length ({maxRebound} m)");

		for (int tick = 0; tick < 360; tick++)
			world.Step(PhysicsSettings.DeltaTime);
		float finalTranslation;
		world.GetJointTranslation(joint, out finalTranslation);
		Check(Math.Abs(finalTranslation - settledTranslation) < 0.03f,
			scope $"the damped suspension returns to its sag ({finalTranslation} vs {settledTranslation} m)");
		Check(Math.Abs(wheel.position.x) < 0.005f,
			scope $"the rebound stays on the axle (x {wheel.position.x})");
	}

	// A motorized wheel on a floor rolls its frozen-rotation chassis forward.
	// The perpendicular row keeps the wheel horizontally on its axle and the
	// motor torque stays under maxMotorTorque.
	private static void TestWheelMotorRolling()
	{
		PhysicsWorld world = scope .(2);
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), 1.0f, true, 0.0f);
		floor.SetBoxShape(80.0f, 1.0f, 0.0f, 0.8f);

		Rigidbody chassis = world.AddBody(.(0.0f, 1.1f), 3.0f, false, 1.0f, true);
		chassis.SetBoxShape(0.5f, 0.15f, 0.0f, 0.5f);

		Rigidbody wheel = world.AddBody(.(0.0f, 0.4f), 1.0f, false, 1.0f);
		wheel.SetCircleShape(0.4f, 0.2f, 0.9f);

		WheelJointDef def = WheelJointDef.Default();
		def.bodyA = chassis.id;
		def.bodyB = wheel.id;
		def.localAnchorA = .(0.0f, -0.7f);
		def.localAnchorB = .Zero;
		def.localAxisA = .(0.0f, 1.0f);
		def.frequency = 4.0f;
		def.dampingRatio = 0.7f;
		def.enableMotor = true;
		def.motorSpeed = -8.0f;
		def.maxMotorTorque = 20.0f;
		JointId joint = world.AddWheelJoint(def);
		Check(joint.IsValid, "motorized wheel joint creates a valid JointId");

		for (int tick = 0; tick < 120; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		float startX = chassis.position.x;
		float maxTorque = 0.0f;
		bool finite = true;
		for (int tick = 0; tick < 300; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);

			float force;
			float torque;
			world.TryGetJointReaction(joint, out force, out torque);
			maxTorque = Math.Max(maxTorque, torque);
			if (chassis.position.x.IsNaN || wheel.position.x.IsNaN || wheel.position.y.IsNaN)
				finite = false;
		}

		float travelled = chassis.position.x - startX;
		float axleDrift = Math.Abs(wheel.position.x - chassis.position.x);
		float relativeSpin = wheel.angularVelocity - chassis.angularVelocity;

		Check(finite, "the rolling wheel assembly stays finite");
		Check(travelled > 1.0f, scope $"the motorized wheel rolls the chassis forward ({travelled} m)");
		Check(axleDrift < 0.03f,
			scope $"the wheel stays locked to its axle horizontally (drift {axleDrift} m)");
		Check(Math.Abs(relativeSpin + 8.0f) < 0.3f,
			scope $"the motor drives the wheel to its target spin ({relativeSpin} rad/s)");
		Check(Math.Abs(wheel.position.y - 0.4f) < 0.06f,
			scope $"the wheel keeps its radius on the floor (y {wheel.position.y})");
		Check(maxTorque <= 20.0001f,
			scope $"the wheel motor torque never exceeds its cap (max {maxTorque} N m)");
	}

	// A free-rotation chassis on two suspending wheel joints must tilt to follow
	// the slope under it, with each wheel reaching the surface on its own, instead
	// of staying flat like a frozen-rotation body.
	private static void TestSuspensionFollowsTerrain()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody ramp = world.AddBody(.(0.0f, 0.0f), 1.0f, true, 0.0f);
		ramp.rotation = -0.18f;
		ramp.SetBoxShape(60.0f, 1.0f, 0.6f, 0.9f);

		Rigidbody chassis = world.AddBody(.(0.0f, 2.2f), 3.0f);
		chassis.AddBoxShape(1.8f, 0.42f, 0.15f, 0.6f);

		float[2] wheelOffsets = .(-0.65f, 0.65f);
		for (int wheelIndex = 0; wheelIndex < 2; wheelIndex++)
		{
			Vector2D wheelPosition = .(wheelOffsets[wheelIndex], 1.8f);
			Rigidbody wheel = world.AddBody(wheelPosition, 0.7f);
			wheel.SetCircleShape(0.34f, 0.05f, 0.95f);
			JointId wheelJoint = world.AddWheelJoint(chassis.id, wheel.id, wheelPosition, .(0.0f, 1.0f));
			world.SetJointSuspension(wheelJoint, 5.0f, 0.7f);
			world.SetJointMotor(wheelJoint, true, -5.5f, 45.0f);
		}

		for (int tick = 0; tick < 240; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		float tiltError = Math.Abs(chassis.rotation - ramp.rotation);
		Check(Math.Abs(chassis.rotation) > 0.1f && tiltError < 0.08f,
			scope $"the chassis tilts to follow the ramp (chassis {chassis.rotation}, ramp {ramp.rotation})");
	}

	// Pre-assigned ids plus queued Create commands reproduce the joints a
	// lockstep peer would build, and the queued motor/limit/suspension setters
	// reach both new pools.
	private static void TestQueuedCreationAndSetters()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody anchor = world.AddBody(.(0.0f, 3.0f), 1.0f, true, 0.0f);
		anchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody slider = world.AddBody(.(0.0f, 3.0f), 1.0f, false, 1.0f);
		slider.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);

		Rigidbody chassis = world.AddBody(.(6.0f, 3.0f), 1.0f, true, 0.0f);
		chassis.SetBoxShape(0.3f, 0.2f, 0.0f, 0.5f);
		Rigidbody wheel = world.AddBody(.(6.0f, 2.0f), 1.0f, false, 1.0f);
		wheel.SetCircleShape(0.25f, 0.2f, 0.5f);

		PrismaticJointDef prismaticDef = PrismaticJointDef.Default();
		prismaticDef.bodyA = anchor.id;
		prismaticDef.bodyB = slider.id;
		prismaticDef.localAxisA = .(1.0f, 0.0f);
		prismaticDef.enableLimit = true;
		prismaticDef.lowerTranslation = -0.5f;
		prismaticDef.upperTranslation = 0.5f;
		prismaticDef.enableMotor = true;
		prismaticDef.motorSpeed = 1.0f;
		prismaticDef.maxMotorForce = 5.0f;
		JointId prismaticId = world.ReserveJointSlot();
		world.QueueCommand(PhysicsCommand.CreatePrismaticJoint(prismaticDef, prismaticId, world.TickCount, 1));

		WheelJointDef wheelDef = WheelJointDef.Default();
		wheelDef.bodyA = chassis.id;
		wheelDef.bodyB = wheel.id;
		wheelDef.localAnchorA = .(0.0f, -1.0f);
		wheelDef.localAnchorB = .Zero;
		wheelDef.localAxisA = .(0.0f, 1.0f);
		wheelDef.frequency = 3.0f;
		wheelDef.dampingRatio = 0.5f;
		wheelDef.enableMotor = true;
		wheelDef.motorSpeed = -2.0f;
		wheelDef.maxMotorTorque = 4.0f;
		JointId wheelId = world.ReserveJointSlot();
		world.QueueCommand(PhysicsCommand.CreateWheelJoint(wheelDef, wheelId, world.TickCount, 2));

		world.Step(PhysicsSettings.DeltaTime);
		Check(world.IsJointValid(prismaticId), "queued CreatePrismaticJoint creates the joint");
		Check(world.IsJointValid(wheelId), "queued CreateWheelJoint creates the joint");
		Check(world.GetJointCount() == 2, "both queued sliding joints are active");

		PrismaticJoint prismatic;
		WheelJoint wheelJoint;
		Check(world.TryGetPrismaticJoint(prismaticId, out prismatic)
			&& Math.Abs(prismatic.lowerTranslation + 0.5f) < 0.0001f
			&& Math.Abs(prismatic.upperTranslation - 0.5f) < 0.0001f
			&& Math.Abs(prismatic.motorSpeed - 1.0f) < 0.0001f
			&& Math.Abs(prismatic.maxMotorForce - 5.0f) < 0.0001f,
			"the queued prismatic joint carries its limits and motor");
		Check(world.TryGetWheelJoint(wheelId, out wheelJoint)
			&& Math.Abs(wheelJoint.frequency - 3.0f) < 0.0001f
			&& Math.Abs(wheelJoint.dampingRatio - 0.5f) < 0.0001f
			&& Math.Abs(wheelJoint.motorSpeed + 2.0f) < 0.0001f
			&& Math.Abs(wheelJoint.maxMotorTorque - 4.0f) < 0.0001f,
			"the queued wheel joint carries its suspension and motor");

		Vector2D anchorA;
		Vector2D anchorB;
		Check(world.TryGetJointWorldAnchors(prismaticId, out anchorA, out anchorB)
			&& world.TryGetJointWorldAnchors(wheelId, out anchorA, out anchorB),
			"world-anchor accessors cover the prismatic and wheel joints");

		world.SetJointMotor(prismaticId, true, -2.0f, 7.0f);
		world.SetJointLimits(prismaticId, true, -0.3f, 0.3f);
		world.SetJointSuspension(wheelId, 1.5f, 0.4f);
		world.Step(PhysicsSettings.DeltaTime);

		world.TryGetPrismaticJoint(prismaticId, out prismatic);
		world.TryGetWheelJoint(wheelId, out wheelJoint);
		Check(Math.Abs(prismatic.motorSpeed + 2.0f) < 0.0001f && Math.Abs(prismatic.maxMotorForce - 7.0f) < 0.0001f,
			"SetJointMotor updates a prismatic joint through the queue");
		Check(Math.Abs(prismatic.lowerTranslation + 0.3f) < 0.0001f && Math.Abs(prismatic.upperTranslation - 0.3f) < 0.0001f,
			"SetJointLimits updates a prismatic joint through the queue");
		Check(Math.Abs(wheelJoint.frequency - 1.5f) < 0.0001f && Math.Abs(wheelJoint.dampingRatio - 0.4f) < 0.0001f,
			"SetJointSuspension updates a wheel joint through the queue");
	}

	// Snapshot -> run -> restore -> resimulate reproduces the uninterrupted state
	// bit for bit, and 0-worker vs 4-worker runs agree on every tick.
	private static void TestSnapshotAndWorkerParity()
	{
		const int tickCount = 60;

		PhysicsWorld reference = scope .(4);
		BuildSlidingScene(reference);
		for (int tick = 0; tick < tickCount * 3; tick++)
			reference.Step(PhysicsSettings.DeltaTime);

		PhysicsWorld tested = scope .(4);
		BuildSlidingScene(tested);
		for (int tick = 0; tick < tickCount; tick++)
			tested.Step(PhysicsSettings.DeltaTime);
		tested.SaveSnapshot();
		for (int tick = 0; tick < tickCount; tick++)
			tested.Step(PhysicsSettings.DeltaTime);
		bool restored = tested.RestoreSnapshot();
		Check(restored, "sliding-joint snapshot restores successfully");
		for (int tick = 0; tick < tickCount * 2; tick++)
			tested.Step(PhysicsSettings.DeltaTime);

		Check(tested.TickCount == reference.TickCount,
			scope $"tick count round-trips ({tested.TickCount} vs {reference.TickCount})");
		Check(tested.ComputeStateHash() == reference.ComputeStateHash(),
			"restored sliding-joint world resimulates to the uninterrupted state hash");

		PhysicsWorld single = scope .(0);
		PhysicsWorld quad = scope .(4);
		BuildSlidingScene(single);
		BuildSlidingScene(quad);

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

		Check(identical, scope $"0-vs-4 worker sliding-joint hash parity for 300 ticks (first divergence {firstDivergence})");
		Check(single.GetJointCount() == quad.GetJointCount(), "both worker modes keep the same joint count");
	}

	// Deterministic mixed scene: a limited+motorized slider and a motorized
	// suspended wheel, both driving live rows every tick.
	private static void BuildSlidingScene(PhysicsWorld world)
	{
		world.useWorldBounds = false;

		Rigidbody anchor = world.AddBody(.(0.0f, 4.0f), 1.0f, true, 0.0f);
		anchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody slider = world.AddBody(.(0.0f, 4.0f), 1.5f, false, 0.0f);
		slider.SetBoxShape(0.4f, 0.2f, 0.0f, 0.5f);
		JointId prismatic = world.AddPrismaticJoint(anchor.id, slider.id, .(0.0f, 4.0f), .(1.0f, 0.0f));
		world.SetJointLimits(prismatic, true, -1.0f, 1.0f);
		world.SetJointMotor(prismatic, true, 1.5f, 3.0f);

		Rigidbody chassis = world.AddBody(.(6.0f, 4.0f), 1.0f, true, 0.0f);
		chassis.SetBoxShape(0.3f, 0.2f, 0.0f, 0.5f);
		Rigidbody wheel = world.AddBody(.(6.0f, 3.0f), 1.0f, false, 0.4f);
		wheel.SetCircleShape(0.25f, 0.2f, 0.5f);
		JointId wheelJoint = world.AddWheelJoint(chassis.id, wheel.id, .(6.0f, 3.0f), .(0.0f, 1.0f));
		world.SetJointSuspension(wheelJoint, 2.0f, 0.5f);
		world.SetJointMotor(wheelJoint, true, -2.0f, 2.0f);

		Rigidbody faller = world.AddBody(.(12.0f, 4.0f), 1.0f, false, 1.0f);
		faller.SetCircleShape(0.2f, 0.3f, 0.6f);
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
