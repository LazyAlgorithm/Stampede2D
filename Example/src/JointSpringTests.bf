using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Example;

// Headless checks for the P6c angular-only auxiliary joints. Run with
// `Example --test-joint-springs`; no window is created.
//
// Covers the DampedRotarySpring oscillation frequency and damping, the existing
// linear Distance spring frequency for comparison, RotaryLimit clamping in both
// directions without drift, SimpleMotor speed/torque behavior, queued setters,
// zero-allocation steady state on a stack, and snapshot + 0-vs-4-worker parity.
public static class JointSpringTests
{
	private static int checks;
	private static int failures;

	const float Frequency = 2.0f;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestLinearSpringFrequency();
		TestRotarySpringFrequency();
		TestDampingSuppressesOvershoot();
		TestRotaryLimitBothDirections();
		TestSimpleMotorConstantSpeed();
		TestQueuedAuxCreationAndSetters();
		TestSoftRowsAllocationAndStackStability();
		TestSnapshotAndWorkerParity();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// A linear Spring joint must oscillate at the requested frequency: the
	// analytic period is 1 / frequency. Gravity is disabled per body so the
	// equilibrium is exactly the rest length.
	private static void TestLinearSpringFrequency()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		const float restLength = 2.0f;
		Rigidbody body = world.AddBody(.(0.0f, 1.0f), 1.0f, false, 0.0f);
		body.SetCircleShape(0.15f, 0.2f, 0.5f);
		JointId joint = world.AddSpringJoint(body.id, .(0.0f, 0.0f), restLength, Frequency, 0.0f);
		Check(joint.IsValid, "linear spring joint creates a valid JointId");

		List<float> displacement = scope .();
		float minLength = float.MaxValue;
		float maxLength = 0.0f;
		for (int tick = 0; tick < 420; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			float length = body.position.Length;
			displacement.Add(length - restLength);
			minLength = Math.Min(minLength, length);
			maxLength = Math.Max(maxLength, length);
		}

		float period = AverageUpwardPeriod(displacement);
		float expected = 1.0f / Frequency;
		Check(period > 0.0f, "linear spring produces repeated oscillations");
		Check(Math.Abs(period - expected) < expected * 0.12f,
			scope $"linear spring period matches the analytic 1/f ({period} s, expected {expected} s)");
		Check(maxLength > restLength + 0.6f,
			scope $"undamped linear spring overshoots well past rest (max length {maxLength})");
		Check(minLength < restLength - 0.8f,
			scope $"undamped linear spring compresses past rest again (min length {minLength})");
	}

	// A DampedRotarySpring must also oscillate at 1 / frequency around its rest
	// angle. The body starts rotated 0.5 rad past rest with zero angular velocity.
	private static void TestRotarySpringFrequency()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, 1.0f, false, 0.0f);
		body.SetCircleShape(0.2f, 0.2f, 0.5f);
		JointId joint = world.AddDampedRotarySpring(body.id, 0.0f, Frequency, 0.0f);
		Check(joint.IsValid, "damped rotary spring creates a valid JointId");
		Check(world.GetJointCount() == 1, "active rotary spring count is one");

		body.rotation = 0.5f;

		List<float> angleSamples = scope .();
		float minAngle = float.MaxValue;
		float maxAngle = -float.MaxValue;
		bool angleReadable = true;
		for (int tick = 0; tick < 420; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			float angle;
			if (!world.GetJointAngle(joint, out angle))
			{
				angleReadable = false;
				angle = 0.0f;
			}
			angleSamples.Add(angle);
			minAngle = Math.Min(minAngle, angle);
			maxAngle = Math.Max(maxAngle, angle);
		}

		float period = AverageUpwardPeriod(angleSamples);
		float expected = 1.0f / Frequency;
		Check(angleReadable, "GetJointAngle reports the rotary spring angle");
		Check(period > 0.0f, "rotary spring produces repeated oscillations");
		Check(Math.Abs(period - expected) < expected * 0.12f,
			scope $"rotary spring period matches the analytic 1/f ({period} s, expected {expected} s)");
		Check(maxAngle > 0.3f && minAngle < -0.3f,
			scope $"undamped rotary spring swings both ways past rest (range {minAngle}..{maxAngle})");
	}

	// A damping ratio near 1 removes the overshoot while a lightly damped spring
	// still crosses the rest angle. The linear spring behaves the same way.
	private static void TestDampingSuppressesOvershoot()
	{
		float lightRotaryMin = MeasureRotaryMinimum(0.1f);
		float criticalRotaryMin = MeasureRotaryMinimum(1.0f);
		Check(lightRotaryMin < -0.15f,
			scope $"a lightly damped rotary spring overshoots rest (min angle {lightRotaryMin})");
		Check(criticalRotaryMin > -0.06f,
			scope $"a critically damped rotary spring does not overshoot rest (min angle {criticalRotaryMin})");
		Check(criticalRotaryMin - lightRotaryMin > 0.2f,
			scope $"rotary damping clearly suppresses overshoot (critical {criticalRotaryMin} vs light {lightRotaryMin})");

		float undampedMax = MeasureLinearMaximum(0.0f);
		float dampedMax = MeasureLinearMaximum(0.7f);
		Check(undampedMax > 2.65f, scope $"an undamped linear spring reaches its full extension (max length {undampedMax})");
		Check(dampedMax < 2.5f, scope $"a damped linear spring loses energy (max length {dampedMax})");
		Check(undampedMax - dampedMax > 0.3f,
			scope $"linear damping suppresses overshoot (damped {dampedMax} vs undamped {undampedMax})");
	}

	// A RotaryLimit stops rotation at both bounds, settles without residual
	// speed, and does not drift over repeated reversals at the same bound.
	private static void TestRotaryLimitBothDirections()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, 1.0f, false, 0.0f);
		body.SetCircleShape(0.2f, 0.2f, 0.5f);
		// Isolate the limit: no rotational drag, so the swing reaches the bound.
		body.angularDamping = 0.0f;
		JointId joint = world.AddRotaryLimit(body.id, -0.5f, 0.5f);
		Check(joint.IsValid, "rotary limit creates a valid JointId");
		Check(world.GetJointCount() == 1, "active rotary limit count is one");

		bool upperOk = true;
		bool lowerOk = true;
		bool settled = true;
		for (int cycle = 0; cycle < 3; cycle++)
		{
			world.SetAngularVelocity(body.id, 6.0f);
			float maxAngle = -float.MaxValue;
			for (int tick = 0; tick < 300; tick++)
			{
				world.Step(PhysicsSettings.DeltaTime);
				float angle;
				world.GetJointAngle(joint, out angle);
				maxAngle = Math.Max(maxAngle, angle);
			}

			float angleUpper;
			float speedUpper;
			world.GetJointAngle(joint, out angleUpper);
			world.GetJointSpeed(joint, out speedUpper);
			if (maxAngle > 0.55f || Math.Abs(angleUpper - 0.5f) > 0.03f)
				upperOk = false;
			if (Math.Abs(speedUpper) > 0.05f)
				settled = false;

			world.SetAngularVelocity(body.id, -6.0f);
			float minAngle = float.MaxValue;
			for (int tick = 0; tick < 300; tick++)
			{
				world.Step(PhysicsSettings.DeltaTime);
				float angle;
				world.GetJointAngle(joint, out angle);
				minAngle = Math.Min(minAngle, angle);
			}

			float angleLower;
			float speedLower;
			world.GetJointAngle(joint, out angleLower);
			world.GetJointSpeed(joint, out speedLower);
			if (minAngle < -0.55f || Math.Abs(angleLower + 0.5f) > 0.03f)
				lowerOk = false;
			if (Math.Abs(speedLower) > 0.05f)
				settled = false;
		}

		Check(upperOk, "the rotary limit stops every upward swing at the upper bound");
		Check(lowerOk, "the rotary limit stops every downward swing at the lower bound");
		Check(settled, "the rotary limit body has no residual speed when it reaches a bound");

		float driftAngle;
		world.GetJointAngle(joint, out driftAngle);
		float driftStart = driftAngle;
		for (int tick = 0; tick < 300; tick++)
			world.Step(PhysicsSettings.DeltaTime);
		world.GetJointAngle(joint, out driftAngle);
		Check(Math.Abs(driftAngle - driftStart) < 0.02f,
			scope $"the rotary limit holds its bound without drift ({driftStart} -> {driftAngle})");
	}

	// A SimpleMotor holds a constant relative angular speed and never exceeds its
	// torque cap. Queued SetJointMotor commands re-target and disable it.
	private static void TestSimpleMotorConstantSpeed()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, 1.0f, false, 0.0f);
		body.SetCircleShape(0.2f, 0.2f, 0.5f);
		// Free spin, so a disabled motor coasts at its held speed.
		body.angularDamping = 0.0f;
		JointId joint = world.AddSimpleMotor(body.id, 3.0f, 2.0f);
		Check(joint.IsValid, "simple motor creates a valid JointId");

		float maxTorque = 0.0f;
		float minHeldSpeed = float.MaxValue;
		float maxHeldSpeed = -float.MaxValue;
		for (int tick = 0; tick < 180; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);

			float force;
			float torque;
			world.TryGetJointReaction(joint, out force, out torque);
			maxTorque = Math.Max(maxTorque, torque);

			if (tick >= 120)
			{
				float speed;
				world.GetJointSpeed(joint, out speed);
				minHeldSpeed = Math.Min(minHeldSpeed, speed);
				maxHeldSpeed = Math.Max(maxHeldSpeed, speed);
			}
		}

		Check(Math.Abs(minHeldSpeed - 3.0f) < 0.02f && Math.Abs(maxHeldSpeed - 3.0f) < 0.02f,
			scope $"the simple motor holds a constant relative speed ({minHeldSpeed}..{maxHeldSpeed} rad/s)");
		Check(maxTorque <= 2.0001f, scope $"the simple motor torque never exceeds its cap (max {maxTorque} N m)");

		// Disable the motor: it stops applying torque and the body coasts freely.
		world.SetJointMotor(joint, false, 0.0f, 0.0f);
		world.Step(PhysicsSettings.DeltaTime);
		float coastSpeed;
		world.GetJointSpeed(joint, out coastSpeed);
		Check(Math.Abs(coastSpeed - 3.0f) < 0.01f,
			scope $"a disabled simple motor applies no further torque (speed {coastSpeed})");

		// Re-target through the queued setter.
		world.SetJointMotor(joint, true, -2.0f, 4.0f);
		for (int tick = 0; tick < 180; tick++)
			world.Step(PhysicsSettings.DeltaTime);
		float finalSpeed;
		world.GetJointSpeed(joint, out finalSpeed);
		Check(Math.Abs(finalSpeed + 2.0f) < 0.02f,
			scope $"SetJointMotor re-targets the simple motor to -2 rad/s (speed {finalSpeed})");
	}

	// Pre-assigned ids plus queued Create commands reproduce the same joints a
	// lockstep peer would build, and the queued setter paths reach the new types.
	private static void TestQueuedAuxCreationAndSetters()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, 1.0f, false, 0.0f);
		body.SetCircleShape(0.2f, 0.2f, 0.5f);

		DampedRotarySpringDef springDef = DampedRotarySpringDef.Default();
		springDef.bodyA = body.id;
		springDef.bodyB = BodyId.Invalid;
		springDef.frequency = 3.0f;
		springDef.dampingRatio = 0.4f;
		JointId springId = world.ReserveJointSlot();
		world.QueueCommand(PhysicsCommand.CreateDampedRotarySpring(springDef, springId, world.TickCount, 1));

		RotaryLimitDef limitDef = RotaryLimitDef.Default();
		limitDef.bodyA = body.id;
		limitDef.bodyB = BodyId.Invalid;
		limitDef.lowerAngle = -0.4f;
		limitDef.upperAngle = 0.4f;
		JointId limitId = world.ReserveJointSlot();
		world.QueueCommand(PhysicsCommand.CreateRotaryLimit(limitDef, limitId, world.TickCount, 2));

		SimpleMotorDef motorDef = SimpleMotorDef.Default();
		motorDef.bodyA = body.id;
		motorDef.bodyB = BodyId.Invalid;
		motorDef.motorSpeed = 1.5f;
		motorDef.maxMotorTorque = 2.0f;
		JointId motorId = world.ReserveJointSlot();
		world.QueueCommand(PhysicsCommand.CreateSimpleMotor(motorDef, motorId, world.TickCount, 3));

		world.Step(PhysicsSettings.DeltaTime);
		Check(world.IsJointValid(springId), "queued CreateDampedRotarySpring creates the joint");
		Check(world.IsJointValid(limitId), "queued CreateRotaryLimit creates the joint");
		Check(world.IsJointValid(motorId), "queued CreateSimpleMotor creates the joint");
		Check(world.GetJointCount() == 3, "all three queued angular joints are active");

		AuxJoint spring;
		AuxJoint limit;
		AuxJoint motor;
		Check(world.TryGetAuxJoint(springId, out spring) && Math.Abs(spring.frequency - 3.0f) < 0.0001f,
			"the queued rotary spring carries its frequency");
		Check(world.TryGetAuxJoint(limitId, out limit) && Math.Abs(limit.lowerAngle + 0.4f) < 0.0001f && Math.Abs(limit.upperAngle - 0.4f) < 0.0001f,
			"the queued rotary limit carries its angle range");
		Check(world.TryGetAuxJoint(motorId, out motor) && Math.Abs(motor.motorSpeed - 1.5f) < 0.0001f,
			"the queued simple motor carries its target speed");

		world.SetJointLimits(limitId, true, -0.2f, 0.2f);
		world.Step(PhysicsSettings.DeltaTime);
		world.TryGetAuxJoint(limitId, out limit);
		Check(Math.Abs(limit.lowerAngle + 0.2f) < 0.0001f && Math.Abs(limit.upperAngle - 0.2f) < 0.0001f,
			"SetJointLimits updates a rotary limit through the queue");

		world.SetJointMotor(motorId, true, -1.0f, 3.0f);
		world.Step(PhysicsSettings.DeltaTime);
		world.TryGetAuxJoint(motorId, out motor);
		Check(Math.Abs(motor.motorSpeed + 1.0f) < 0.0001f && Math.Abs(motor.maxMotorTorque - 3.0f) < 0.0001f,
			"SetJointMotor updates a simple motor through the queue");
	}

	// Soft/auxiliary rows must not allocate once warm and must not disturb an
	// unrelated contact stack. The stack shares the world with three free
	// angular joint pairs so the measured Step() exercises every new row type.
	private static void TestSoftRowsAllocationAndStackStability()
	{
		PhysicsWorld world = scope .(4);
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.Zero, 1.0f, true, 0.0f);
		floor.SetBoxShape(16.0f, 1.0f, 0.0f, 0.6f);

		List<Rigidbody> stack = scope .();
		const float boxSize = 0.5f;
		for (int i = 0; i < 5; i++)
		{
			float y = 0.5f + boxSize * 0.5f + (float)i * boxSize;
			Rigidbody stackBody = world.AddBody(.(0.0f, y), 1.0f, false, 1.0f);
			stackBody.SetBoxShape(boxSize, boxSize, 0.0f, 0.6f);
			stack.Add(stackBody);
		}

		Rigidbody springA = world.AddBody(.(6.0f, 2.0f), 1.0f, false, 0.0f);
		springA.SetCircleShape(0.2f, 0.2f, 0.5f);
		Rigidbody springB = world.AddBody(.(7.0f, 2.0f), 1.0f, false, 0.0f);
		springB.SetCircleShape(0.2f, 0.2f, 0.5f);
		world.AddDampedRotarySpring(springA.id, springB.id, 0.0f, Frequency, 0.7f);

		Rigidbody limitA = world.AddBody(.(9.0f, 2.0f), 1.0f, false, 0.0f);
		limitA.SetCircleShape(0.2f, 0.2f, 0.5f);
		Rigidbody limitB = world.AddBody(.(10.0f, 2.0f), 1.0f, false, 0.0f);
		limitB.SetCircleShape(0.2f, 0.2f, 0.5f);
		world.AddRotaryLimit(limitA.id, limitB.id, -0.4f, 0.4f);

		Rigidbody motorA = world.AddBody(.(12.0f, 2.0f), 1.0f, false, 0.0f);
		motorA.SetCircleShape(0.2f, 0.2f, 0.5f);
		Rigidbody motorB = world.AddBody(.(13.0f, 2.0f), 1.0f, false, 0.0f);
		motorB.SetCircleShape(0.2f, 0.2f, 0.5f);
		world.AddSimpleMotor(motorA.id, motorB.id, 2.0f, 1.0f);

		int maxConstraints = 0;
		for (int tick = 0; tick < 180; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			maxConstraints = Math.Max(maxConstraints, world.GetSolverConstraintCount());
		}

		int capacity = world.GetReusableBufferCapacity();
		int grownTicks = 0;
		bool finite = true;
		for (int tick = 0; tick < 600; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			if (world.GetReusableBufferCapacity() != capacity)
				grownTicks++;
		}

		Check(capacity > 0, "reusable buffer capacity is tracked with auxiliary joints");
		Check(grownTicks == 0, scope $"soft rows never grow a reusable buffer across 600 ticks ({grownTicks} growth ticks)");
		Check(maxConstraints > 0,
			scope $"the measured steps still solve live contacts (max {maxConstraints} constraints)");

		for (int i = 0; i < stack.Count; i++)
		{
			Vector2D position = stack[i].position;
			if (position.x.IsNaN || position.y.IsNaN)
				finite = false;
			Check(world.IsBodySleeping(stack[i].id), scope $"stack box {i} still settles and sleeps next to soft rows");
		}

		Check(finite, "stack positions stay finite while auxiliary joints run");
		Check(Math.Abs(stack[stack.Count - 1].position.y - (0.5f + boxSize * 0.5f + 4.0f * boxSize)) < 0.1f,
			scope $"the stack keeps its height next to soft rows (top y {stack[stack.Count - 1].position.y})");
	}

	// Snapshot -> run -> restore -> resimulate reproduces the uninterrupted state
	// bit for bit, and 0-worker vs 4-worker runs agree on every tick.
	private static void TestSnapshotAndWorkerParity()
	{
		const int tickCount = 60;

		PhysicsWorld reference = scope .(4);
		BuildAuxScene(reference);
		for (int tick = 0; tick < tickCount * 3; tick++)
			reference.Step(PhysicsSettings.DeltaTime);

		PhysicsWorld tested = scope .(4);
		BuildAuxScene(tested);
		for (int tick = 0; tick < tickCount; tick++)
			tested.Step(PhysicsSettings.DeltaTime);
		tested.SaveSnapshot();
		for (int tick = 0; tick < tickCount; tick++)
			tested.Step(PhysicsSettings.DeltaTime);
		bool restored = tested.RestoreSnapshot();
		Check(restored, "angular-joint snapshot restores successfully");
		for (int tick = 0; tick < tickCount * 2; tick++)
			tested.Step(PhysicsSettings.DeltaTime);

		Check(tested.TickCount == reference.TickCount,
			scope $"tick count round-trips ({tested.TickCount} vs {reference.TickCount})");
		Check(tested.ComputeStateHash() == reference.ComputeStateHash(),
			"restored angular-joint world resimulates to the uninterrupted state hash");

		PhysicsWorld single = scope .(0);
		PhysicsWorld quad = scope .(4);
		BuildAuxScene(single);
		BuildAuxScene(quad);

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

		Check(identical, scope $"0-vs-4 worker angular-joint hash parity for 300 ticks (first divergence {firstDivergence})");
		Check(single.GetJointCount() == quad.GetJointCount(), "both worker modes keep the same joint count");
	}

	// Deterministic mixed scene: all three auxiliary joint types plus a pair of
	// dynamic bodies connected by an angular spring and a two-body motor.
	private static void BuildAuxScene(PhysicsWorld world)
	{
		world.useWorldBounds = false;

		Rigidbody springBody = world.AddBody(.(2.0f, 5.0f), 1.0f, false, 0.0f);
		springBody.SetCircleShape(0.2f, 0.1f, 0.5f);
		world.AddDampedRotarySpring(springBody.id, 0.2f, 2.5f, 0.3f);

		Rigidbody limitBody = world.AddBody(.(5.0f, 5.0f), 1.0f, false, 0.0f);
		limitBody.SetCircleShape(0.2f, 0.1f, 0.5f);
		world.AddRotaryLimit(limitBody.id, -0.6f, 0.6f);

		Rigidbody motorBody = world.AddBody(.(8.0f, 5.0f), 1.0f, false, 0.0f);
		motorBody.SetCircleShape(0.2f, 0.1f, 0.5f);
		world.AddSimpleMotor(motorBody.id, 2.0f, 3.0f);

		Rigidbody pairA = world.AddBody(.(11.0f, 5.0f), 1.0f, false, 0.0f);
		pairA.SetCircleShape(0.2f, 0.1f, 0.5f);
		Rigidbody pairB = world.AddBody(.(12.0f, 5.0f), 1.5f, false, 0.0f);
		pairB.SetCircleShape(0.2f, 0.1f, 0.5f);
		world.AddDampedRotarySpring(pairA.id, pairB.id, 0.3f, 3.0f, 0.4f);
		world.AddSimpleMotor(pairA.id, pairB.id, -1.5f, 2.0f);

		world.SetAngularVelocity(springBody.id, 1.0f);
		world.SetAngularVelocity(limitBody.id, 3.0f);
		world.SetAngularVelocity(pairB.id, 2.0f);
	}

	// Average interval between upward zero crossings of a sampled displacement.
	// Returns -1 when fewer than two crossings were observed.
	private static float AverageUpwardPeriod(List<float> samples)
	{
		int first = -1;
		int last = -1;
		int intervals = 0;
		for (int i = 1; i < samples.Count; i++)
		{
			if (samples[i - 1] < 0.0f && samples[i] >= 0.0f)
			{
				if (first < 0)
					first = i;
				else
				{
					last = i;
					intervals++;
				}
			}
		}

		if (intervals <= 0)
			return -1.0f;
		return (float)(last - first) / (float)intervals * PhysicsSettings.DeltaTime;
	}

	private static float MeasureRotaryMinimum(float dampingRatio)
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, 1.0f, false, 0.0f);
		body.SetCircleShape(0.2f, 0.2f, 0.5f);
		JointId joint = world.AddDampedRotarySpring(body.id, 0.0f, Frequency, dampingRatio);
		body.rotation = 0.5f;

		float minAngle = float.MaxValue;
		for (int tick = 0; tick < 180; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			if (tick >= 8)
			{
				float angle;
				world.GetJointAngle(joint, out angle);
				minAngle = Math.Min(minAngle, angle);
			}
		}
		return minAngle;
	}

	private static float MeasureLinearMaximum(float dampingRatio)
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		const float restLength = 2.0f;
		Rigidbody body = world.AddBody(.(0.0f, 1.0f), 1.0f, false, 0.0f);
		body.SetCircleShape(0.15f, 0.2f, 0.5f);
		world.AddSpringJoint(body.id, .(0.0f, 0.0f), restLength, Frequency, dampingRatio);

		float maxLength = 0.0f;
		for (int tick = 0; tick < 180; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			maxLength = Math.Max(maxLength, body.position.Length);
		}
		return maxLength;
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
