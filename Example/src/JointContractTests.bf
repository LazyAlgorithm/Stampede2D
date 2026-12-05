using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Example;

public static class JointContractTests
{
	const float Dt = 1.0f / 60.0f;
	static int checks;
	static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;
		Fixed();
		Hinge();
		Slider();
		RopeAndSpring();
		CorrectionCap();
		Rejection();
		Lifetime();
		Parity();
		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// maxCorrection limits a distance joint that is too short as well as too long.
	static void CorrectionCap()
	{
		for (float start in float[2](1.0f, 19.0f))
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			Pair(world, let a, let b, .(10, 0));
			world.AddDistanceJoint(a, b, .Zero, .Zero, 10.0f);
			world.SetPose(b, .(start, 0), 0.0f);
			world.Step(1.0f / 60.0f);
			float moved = Math.Abs(Position(world, b).x - start);
			Check(moved > 0.0f && moved <= 0.7f, "distance correction is capped both ways");
		}
	}

	static void Check(bool condition, StringView name)
	{
		checks++;
		if (!condition)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {name}");
		}
	}

	static PhysicsWorld NewWorld(int32 workers = 0, float gravity = 0.0f)
	{
		PhysicsWorld world = new .(workers);
		world.useWorldBounds = false;
		world.gravity = .(0, gravity);
		return world;
	}

	// A static anchor and a dynamic body, both circles that never touch by default.
	static void Pair(PhysicsWorld world, out BodyId a, out BodyId b, Vector2D positionB = default)
	{
		a = world.AddBody(.(0, 0), 0.0f, true).id;
		b = world.AddBody(positionB, 1.0f).id;
		world.AddCircleShape(b, 0.25f);
	}

	static Vector2D Position(PhysicsWorld world, BodyId id)
	{
		Vector2D value;
		world.TryGetPosition(id, out value);
		return value;
	}

	static float Rotation(PhysicsWorld world, BodyId id)
	{
		float value;
		world.TryGetRotation(id, out value);
		return value;
	}

	static JointStatusBits Bits(PhysicsWorld world, JointId id)
	{
		JointStatusBits bits;
		world.JointStatus(id, out bits);
		return bits;
	}

	static int Status(PhysicsWorld world, JointId id)
	{
		JointStatusBits bits;
		return world.JointStatus(id, out bits);
	}

	static void Run(PhysicsWorld world, int ticks)
	{
		for (int i < ticks)
			world.Step(Dt);
	}

	static JointControls Motor(float minimum, float maximum, float speed, float damping, float maxForce)
	{
		JointControls controls = default;
		controls.limitEnabled = true;
		controls.motorEnabled = true;
		controls.minimum = minimum;
		controls.maximum = maximum;
		controls.targetVelocity = speed;
		controls.damping = damping;
		controls.maxForce = maxForce;
		return controls;
	}

	static void Fixed()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId a, b;
		Pair(world, out a, out b, .(2, 0));
		JointId joint = world.CreateFixedJoint(a, b, .(.(1, 0), 0.5f), .(.(-1, 0), 0.0f));
		Check(joint.IsValid && Status(world, joint) == 1, "fixed: created");
		Check(Position(world, b) == .(2, 0) && Rotation(world, b) == 0.0f, "fixed: creation does not teleport");
		Run(world, 900); // slow: the correction works against a 1 m lever arm
		float angle = Rotation(world, b);
		Vector2D anchor = Position(world, b) + Vector2D(-1, 0).Rotate(angle);
		Check(Math.Abs(angle - 0.5f) < 0.02f, "fixed: holds the chosen relative rotation");
		Check((anchor - .(1, 0)).Length < 0.02f, "fixed: anchors coincide");
		Check(Bits(world, joint) == .Enabled, "fixed: status bits");
		Check(world.ConfigureJoint(joint, default) == .UnsupportedKind, "fixed: not configurable");
	}

	static void Hinge()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId a, b;
		Pair(world, out a, out b);
		JointId joint = world.CreateHingeJoint(a, b, .Zero, .Zero);
		Check(joint.IsValid && Bits(world, joint) == .Enabled, "hinge: created");
		Check(world.ConfigureJoint(joint, Motor(-0.25f, 0.5f, 3.0f, 20.0f, 100.0f)) == .None, "hinge: configure");
		Run(world, 240);
		Check(Math.Abs(Rotation(world, b) - 0.5f) < 0.02f, "hinge: motor drives to the upper limit");
		Check(Bits(world, joint) == (.Enabled | .LimitActive | .MotorActive), "hinge: limit and motor active");
		Check(Position(world, b).Length < 0.01f, "hinge: anchor holds");

		// Live reconfigure: position motor, no limit.
		JointControls controls = default;
		controls.motorEnabled = true;
		controls.targetPosition = -1.0f;
		controls.stiffness = 40.0f;
		controls.damping = 8.0f;
		controls.maxForce = 100.0f;
		Check(world.ConfigureJoint(joint, controls) == .None, "hinge: reconfigure");
		Run(world, 240);
		Check(Math.Abs(Rotation(world, b) + 1.0f) < 0.02f, "hinge: stiffness reaches the target position");
		Check(!Bits(world, joint).HasFlag(.LimitActive), "hinge: limit released");

		controls.stiffness = 0.0f;
		controls.damping = 0.0f;
		world.ConfigureJoint(joint, controls);
		Check(Bits(world, joint) == .Enabled, "hinge: coefficient-free motor is inactive");
		world.SetJointEnabled(joint, false);
		Check(Status(world, joint) == 1 && Bits(world, joint) == .None, "hinge: disabled bits");
	}

	static void Slider()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId a, b;
		Pair(world, out a, out b);
		// B's axis is its local +Y, so aligning it with A's +X turns B by -pi/2.
		JointId joint = world.CreateSliderJoint(a, b, .Zero, .Zero, .(1.0e-8f, 0), .(0, 5));
		Check(joint.IsValid, "slider: tiny and long axes accepted");
		Check(world.ConfigureJoint(joint, Motor(-0.25f, 0.5f, 2.0f, 20.0f, 100.0f)) == .None, "slider: configure");
		Run(world, 240);
		Vector2D position = Position(world, b);
		Check(Math.Abs(position.x - 0.5f) < 0.02f && Math.Abs(position.y) < 0.01f, "slider: travels to the limit on A's axis");
		Vector2D axisB = Vector2D(0, 1).Rotate(Rotation(world, b));
		Check(Math.Abs(axisB.y) < 0.02f && axisB.x > 0.99f, "slider: axes parallel after alignment");
		Check(Bits(world, joint) == (.Enabled | .LimitActive | .MotorActive), "slider: status bits");

		Check(world.ConfigureJoint(joint, Motor(-0.25f, 0.5f, -2.0f, 20.0f, 100.0f)) == .None, "slider: reverse");
		Run(world, 240);
		Check(Math.Abs(Position(world, b).x + 0.25f) < 0.02f, "slider: reaches the lower limit");

		Check(!world.CreateSliderJoint(a, b, .Zero, .Zero, .Zero, .(1, 0)).IsValid
			&& !world.CreateSliderJoint(a, b, .Zero, .Zero, .(1, 0), .(float.NaN, 0)).IsValid, "slider: bad axes refused");
	}

	static void RopeAndSpring()
	{
		PhysicsWorld world = NewWorld(0, -10.0f);
		defer delete world;
		BodyId a, b;
		Pair(world, out a, out b, .(0, -1));
		JointId rope = world.CreateRopeJoint(a, b, .Zero, .Zero, 2.0f);
		world.Step(Dt);
		Check(rope.IsValid && Bits(world, rope) == .Enabled, "rope: slack");
		Run(world, 240);
		Check(Math.Abs(Position(world, b).y + 2.0f) < 0.02f, "rope: stops at max length");
		Check(Bits(world, rope) == (.Enabled | .LimitActive), "rope: taut bit");
		Check(world.ConfigureJoint(rope, default) == .UnsupportedKind, "rope: not configurable");
		world.DestroyJoint(rope);

		// Rest at length + m g / k = 1 + 10 / 50.
		world.SetPose(b, .(0, -1), 0.0f);
		world.SetVelocity(b, .Zero);
		JointId spring = world.CreateSpringJoint(a, b, .Zero, .Zero, 1.0f, 50.0f, 10.0f);
		Run(world, 600);
		Check(spring.IsValid && Math.Abs(Position(world, b).y + 1.2f) < 0.02f, "spring: analytic static extension");
		Check(Bits(world, spring) == .Enabled, "spring: status bits");
		Check(world.ConfigureJoint(spring, default) == .UnsupportedKind, "spring: not configurable");

		Check(!world.CreateRopeJoint(a, b, .Zero, .Zero, -1.0f).IsValid
			&& !world.CreateSpringJoint(a, b, .Zero, .Zero, 1.0f, -1.0f, 0.0f).IsValid
			&& !world.CreateSpringJoint(a, b, .Zero, .Zero, 1.0f, 1.0f, float.PositiveInfinity).IsValid, "rope/spring: bad values refused");
	}

	static void Rejection()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId a, b;
		Pair(world, out a, out b);
		JointId joint = world.CreateHingeJoint(a, b, .Zero, .Zero);
		JointControls good = Motor(-0.25f, 0.5f, 2.0f, 20.0f, 100.0f);
		world.ConfigureJoint(joint, good);
		Run(world, 30);
		uint64 hash = world.ComputeStateHash();

		JointControls[6] bad = .(good, good, good, good, good, good);
		bad[0].minimum = 1.0f;
		bad[0].limitEnabled = false;
		bad[1].stiffness = -1.0f;
		bad[2].damping = float.NaN;
		bad[3].maxForce = -1.0f;
		bad[3].motorEnabled = false;
		bad[4].targetPosition = float.PositiveInfinity;
		bad[5].maximum = float.NaN;
		for (let controls in bad)
			Check(world.ConfigureJoint(joint, controls) == .InvalidSettings, "reject: invalid controls");
		Check(world.ComputeStateHash() == hash, "reject: state untouched");
		Check(world.ConfigureJoint(.Invalid, good) == .InvalidJoint && Status(world, .Invalid) == 0, "reject: absent joint");
		JointId pending = world.ReserveJointSlot();
		Check(Status(world, pending) == -1, "status: reserved slot is unavailable");

		BodyId fixedBody = world.AddBody(.(5, 0), 0.0f, true).id;
		Check(!world.CreateHingeJoint(a, fixedBody, .Zero, .Zero).IsValid, "reject: no dynamic endpoint");
		Check(!world.CreateHingeJoint(b, b, .Zero, .Zero).IsValid, "reject: self joint");
		Check(!world.CreateHingeJoint(a, .Invalid, .Zero, .Zero).IsValid, "reject: missing body");
		Check(!world.CreateFixedJoint(a, b, .(.Zero, float.NaN), .(.Zero, 0)).IsValid, "reject: bad frame");

		// A body with accumulated turns is not unwound.
		BodyId spun = world.AddBody(.(10, 0), 1.0f).id;
		world.SetRotation(spun, 4.0f * PhysicsMath.Pi);
		JointId turned = world.CreateHingeJoint(a, spun, .(10, 0), .Zero);
		world.ConfigureJoint(turned, Motor(-0.1f, 0.1f, 0.0f, 0.0f, 0.0f));
		Run(world, 30);
		Check(Math.Abs(Rotation(world, spun) - 4.0f * PhysicsMath.Pi) < 0.01f, "angle: whole turns preserved");
	}

	static void Lifetime()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId a, b;
		Pair(world, out a, out b);
		JointId joint = world.CreateHingeJoint(a, b, .Zero, .Zero);
		world.DestroyBody(b);
		Check(Status(world, joint) == 0, "lifetime: endpoint destruction retires the joint");

		BodyId c = world.AddBody(.(0, 0), 1.0f).id;
		joint = world.CreateRopeJoint(a, c, .Zero, .Zero, 1.0f);
		world.SetMotion(c, .Kinematic);
		Check(Status(world, joint) == 1, "lifetime: motion change keeps a joint with no dynamic end");
		BodyId d = world.AddBody(.(0, 0), 1.0f).id;
		joint = world.CreateRopeJoint(c, d, .Zero, .Zero, 1.0f);
		world.SetStatic(c, true);
		world.SetStatic(d, true);
		world.Step(1.0f / 60);
		Vector2D position = default;
		Check(Status(world, joint) == 1 && world.TryGetPosition(d, out position) && position.x == 0 && position.y == 0,
			"lifetime: a joint between two static bodies is kept and inert");

		// Configuring wakes sleeping bodies.
		world.SetStatic(d, false);
		joint = world.CreateHingeJoint(a, d, .Zero, .Zero);
		world.SleepBody(d);
		Check(world.IsBodySleeping(d), "wake: asleep before configure");
		world.ConfigureJoint(joint, default);
		Check(!world.IsBodySleeping(d), "wake: configure wakes");
	}

	static void Build(PhysicsWorld world, JointId[] ids)
	{
		BodyId ground = world.AddBody(.(0, 0), 0.0f, true).id;
		BodyId previous = ground;
		for (int i < 5)
		{
			BodyId next = world.AddBody(.(i + 1.0f, 0), 1.0f).id;
			world.AddCircleShape(next, 0.2f);
			Vector2D anchorA = .(i == 0 ? 0.0f : 0.5f, 0);
			Vector2D anchorB = .(i == 0 ? -1.0f : -0.5f, 0);
			switch (i)
			{
			case 0: ids[i] = world.CreateHingeJoint(previous, next, anchorA, anchorB);
			case 1: ids[i] = world.CreateFixedJoint(previous, next, .(anchorA, 0.2f), .(anchorB, 0));
			case 2: ids[i] = world.CreateSliderJoint(previous, next, anchorA, anchorB, .(1, 0), .(1, 0));
			case 3: ids[i] = world.CreateRopeJoint(previous, next, anchorA, anchorB, 0.5f);
			default: ids[i] = world.CreateSpringJoint(previous, next, anchorA, anchorB, 0.2f, 60.0f, 4.0f);
			}
			previous = next;
		}
		world.ConfigureJoint(ids[0], Motor(-1.0f, 1.0f, 1.0f, 5.0f, 40.0f));
		world.ConfigureJoint(ids[2], Motor(-0.3f, 0.3f, 1.0f, 5.0f, 40.0f));
	}

	static void Parity()
	{
		PhysicsWorld single = NewWorld(0, -10.0f);
		defer delete single;
		PhysicsWorld multi = NewWorld(3, -10.0f);
		defer delete multi;
		JointId[] ids = scope JointId[5];
		JointId[] multiIds = scope JointId[5];
		Build(single, ids);
		Build(multi, multiIds);
		bool same = true;
		for (int tick < 300)
		{
			single.Step(Dt);
			multi.Step(Dt);
			same &= single.ComputeStateHash() == multi.ComputeStateHash();
		}
		Check(same, "parity: ST and MT hashes match");

		single.SaveSnapshot();
		Run(single, 60);
		uint64 end = single.ComputeStateHash();
		single.ConfigureJoint(ids[0], default);
		single.ConfigureJoint(ids[2], default);
		Run(single, 5);
		Check(single.RestoreSnapshot(), "snapshot: restore");
		Run(single, 60);
		Check(single.ComputeStateHash() == end, "snapshot: coefficients and flags replay");

		// The legacy motor setter returns the hinge to the rigid velocity motor.
		single.SetJointMotor(ids[0], true, 0.5f, 40.0f);
		JointMeta meta;
		Check(single.TryGetJointMeta(ids[0], out meta) && !meta.flags.HasFlag(.ForceBased), "legacy motor clears ForceBased");
	}
}
