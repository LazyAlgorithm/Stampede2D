using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Example;

public static class JointLiveTests
{
	const float Dt = 1.0f / 60.0f;
	static int checks;
	static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;
		TeleportChain();
		TeleportSlider();
		Carry();
		TurnKeepsAngle();
		Edits();
		DrivenAnchors();
		Breaking();
		EnableDisable();
		Snapshot();
		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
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

	static PhysicsWorld NewWorld(float gravity = -10.0f)
	{
		PhysicsWorld world = new .(0);
		world.useWorldBounds = false;
		world.gravity = .(0, gravity);
		return world;
	}

	static BodyId Ball(PhysicsWorld world, Vector2D position)
	{
		BodyId id = world.AddBody(position, 1.0f).id;
		world.AddCircleShape(id, 0.1f);
		return id;
	}

	static BodyId Anchor(PhysicsWorld world, Vector2D position = default) => world.AddBody(position, 0.0f, true).id;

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

	static float Speed(PhysicsWorld world, BodyId id)
	{
		Vector2D value;
		world.TryGetVelocity(id, out value);
		return value.Length;
	}

	static void Run(PhysicsWorld world, int ticks)
	{
		for (int i < ticks)
			world.Step(Dt);
	}

	// Runs and returns the highest body speed seen.
	static float Peak(PhysicsWorld world, Span<BodyId> bodies, int ticks)
	{
		float peak = 0.0f;
		for (int tick < ticks)
		{
			world.Step(Dt);
			for (BodyId body in bodies)
				peak = Math.Max(peak, Speed(world, body));
		}
		return peak;
	}

	// Static anchor plus four balls hinged 0.5 m apart, hanging.
	static void Chain(PhysicsWorld world, ref BodyId[5] bodies, ref JointId[4] hinges)
	{
		bodies[0] = Anchor(world);
		for (int i = 1; i < 5; i++)
		{
			bodies[i] = Ball(world, .(0, -0.5f * i));
			hinges[i - 1] = world.CreateHingeJoint(bodies[i - 1], bodies[i], .(0, -0.25f), .(0, 0.25f));
		}
		world.SetJointAnchors(hinges[0], .Zero, .(0, 0.5f));
	}

	static float Gap(PhysicsWorld world, BodyId a, Vector2D anchorA, BodyId b, Vector2D anchorB)
	{
		Vector2D endA = Position(world, a) + anchorA.Rotate(Rotation(world, a));
		Vector2D endB = Position(world, b) + anchorB.Rotate(Rotation(world, b));
		return (endB - endA).Length;
	}

	static void TeleportChain()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId[5] bodies = ?;
		JointId[4] hinges = ?;
		Chain(world, ref bodies, ref hinges);
		Run(world, 60);
		// The tip moves a metre sideways, breaking the last hinge's constraint.
		world.SetPose(bodies[4], Position(world, bodies[4]) + .(1.0f, 0), 0.0f);
		float peak = Peak(world, bodies, 600);
		Check(peak < 8.0f, "teleport chain: no velocity spike");
		Check(Gap(world, bodies[3], .(0, -0.25f), bodies[4], .(0, 0.25f)) < 0.03f, "teleport chain: tip re-anchored");
		Check(Gap(world, bodies[0], .Zero, bodies[1], .(0, 0.5f)) < 0.03f, "teleport chain: root holds");
	}

	static void TeleportSlider()
	{
		PhysicsWorld world = NewWorld(0.0f);
		defer delete world;
		BodyId a = Anchor(world);
		BodyId b = Ball(world, .(1, 0));
		JointId slider = world.CreateSliderJoint(a, b, .Zero, .Zero, .(1, 0), .(1, 0));
		Run(world, 30);
		world.SetPose(b, .(2, 1.5f), 0.7f);
		float peak = Peak(world, scope BodyId[](b), 300);
		Check(peak < 0.5f, "teleport slider: no velocity spike");
		Check(Math.Abs(Position(world, b).y) < 0.02f && Math.Abs(Rotation(world, b)) < 0.02f, "teleport slider: back on axis");
		Check(Math.Abs(Position(world, b).x - 2.0f) < 0.1f, "teleport slider: keeps travel");
		Check(Status(world, slider) == 1, "teleport slider: joint survives");
	}

	static int Status(PhysicsWorld world, JointId id)
	{
		JointStatusBits bits;
		return world.JointStatus(id, out bits);
	}

	static void Carry()
	{
		PhysicsWorld world = NewWorld(0.0f);
		defer delete world;
		BodyId wall = Anchor(world, .(-5, 0));
		BodyId a = Ball(world, .(0, 0));
		BodyId b = Ball(world, .(1, 0));
		BodyId c = Ball(world, .(2, 0));
		world.CreateHingeJoint(a, b, .(0.5f, 0), .(-0.5f, 0));
		world.CreateHingeJoint(b, c, .(0.5f, 0), .(-0.5f, 0));
		world.CreateRopeJoint(wall, a, .Zero, .Zero, 100.0f);
		world.SetVelocity(a, .(1, 0));
		world.SetVelocity(b, .(1, 0));
		world.SetVelocity(c, .(1, 0));
		Run(world, 1);
		Vector2D start = Position(world, a);
		world.SetPose(a, start + .(0, 10), PhysicsMath.TwoPi * 0.25f, true);
		Run(world, 1);
		Check((Position(world, c) - (Position(world, a) + .(0, 2))).Length < 0.01f, "carry: assembly moved rigidly");
		Check(Math.Abs(Rotation(world, c) - PhysicsMath.TwoPi * 0.25f) < 0.01f, "carry: rotation shared");
		Vector2D velocity;
		world.TryGetVelocity(c, out velocity);
		Check((velocity - .(0, 1)).Length < 0.05f, "carry: velocity turned with it");
		Check(Position(world, wall) == .(-5, 0), "carry: static anchor stays");
	}

	static void TurnKeepsAngle()
	{
		PhysicsWorld world = NewWorld(0.0f);
		defer delete world;
		BodyId a = Anchor(world);
		BodyId b = Ball(world, .Zero);
		JointId hinge = world.CreateHingeJoint(a, b, .Zero, .Zero);
		JointControls controls = default;
		controls.limitEnabled = true;
		controls.minimum = -0.5f;
		controls.maximum = 0.5f;
		world.ConfigureJoint(hinge, controls);
		Run(world, 2);
		world.SetPose(b, .Zero, PhysicsMath.TwoPi * 3.0f);
		float peak = 0.0f;
		for (int i < 60)
		{
			world.Step(Dt);
			float spin;
			world.TryGetAngularVelocity(b, out spin);
			peak = Math.Max(peak, Math.Abs(spin));
		}
		Check(peak < 0.01f && Math.Abs(Rotation(world, b) - PhysicsMath.TwoPi * 3.0f) < 0.01f, "turn: whole turns do not unwind a limit");
	}

	static void Edits()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId a = Anchor(world);
		BodyId b = Ball(world, .(0, -1));
		JointId hinge = world.CreateHingeJoint(a, b, .Zero, .(0, 1));
		Run(world, 30);
		Check(world.SetJointAnchors(hinge, .(1, 0), .(0, 1)) == .None, "edit: anchors accepted");
		float peak = Peak(world, scope BodyId[](b), 120);
		Check(Gap(world, a, .(1, 0), b, .(0, 1)) < 0.03f && peak < 8.0f, "edit: body follows the new anchor");
		Check(world.SetJointAnchors(hinge, .(float.NaN, 0), .Zero) == .InvalidSettings, "edit: NaN refused");
		Check(world.SetJointAxis(hinge, .(1, 0), .(1, 0)) == .UnsupportedKind, "edit: hinge has no axis");
		Check(world.SetJointFrames(hinge, default, default) == .UnsupportedKind, "edit: hinge has no frames");
		Check(world.SetJointAnchors(.Invalid, .Zero, .Zero) == .InvalidJoint, "edit: invalid joint");

		BodyId c = Ball(world, .(5, 0));
		JointId slider = world.CreateSliderJoint(Anchor(world, .(5, 0)), c, .Zero, .Zero, .(1, 0), .(1, 0));
		Check(world.SetJointAxis(slider, .Zero, .(1, 0)) == .InvalidSettings, "edit: zero axis refused");
		Check(world.SetJointAxis(slider, .(0, 3), .(0, 1)) == .None, "edit: axis accepted");
		Run(world, 60);
		Check(Position(world, c).y < -1.0f && Math.Abs(Position(world, c).x - 5.0f) < 0.02f, "edit: now slides vertically");

		BodyId base_ = Anchor(world, .(10, 0));
		BodyId d = Ball(world, .(10, 0));
		world.SetGravityScale(d, 0.0f);
		JointId weld = world.CreateFixedJoint(base_, d, default, default);
		Check(world.SetJointFrames(weld, .(.(1, 0), 0.4f), default) == .None, "edit: frames accepted");
		Run(world, 300);
		Check((Position(world, d) - .(11, 0)).Length < 0.03f && Math.Abs(Rotation(world, d) - 0.4f) < 0.02f, "edit: new frames held");
		Check(world.SetJointAxis(weld, .(1, 0), .(1, 0)) == .UnsupportedKind, "edit: fixed has no axis");
	}

	// Hinged bobs must follow a sleeping-then-moving kinematic or step-motion body.
	static void DrivenAnchors()
	{
		for (int step < 2)
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			BodyId driver = Ball(world, .Zero);
			world.SetMotion(driver, step == 0 ? .Kinematic : .Dynamic);
			BodyId bob = Ball(world, .(0, -1));
			JointId hinge = world.CreateHingeJoint(driver, bob, .Zero, .(0, 1));
			Check(hinge.IsValid, "driven: hinge created");
			if (step == 1)
				world.SetStepTarget(driver, .Zero, 0.0f);
			Run(world, 180);
			for (int i = 1; i <= 120; i++)
			{
				Vector2D target = .(i * Dt, 0);
				if (step == 0)
					world.SetKinematicTarget(driver, target, 0.0f);
				else
					world.SetStepTarget(driver, target, 0.0f);
				world.Step(Dt);
			}
			Check((Position(world, driver) - .(2, 0)).Length < 0.01f, "driven: driver on target");
			Check(Gap(world, driver, .Zero, bob, .(0, 1)) < 0.05f, "driven: bob stays attached");
			world.SetPose(driver, .(20, 0), 0.0f, true);
			float peak = Peak(world, scope BodyId[](bob), 120);
			Check(peak < 5.0f && Gap(world, driver, .Zero, bob, .(0, 1)) < 0.05f, "driven: carried by a teleport");
		}
	}

	static void Breaking()
	{
		// A 1 kg body at g = 10 loads its joint with exactly 10 N.
		for (int pass < 2)
		{
			PhysicsWorld world = NewWorld();
			defer delete world;
			BodyId a = Anchor(world);
			BodyId b = Ball(world, .(0, -1));
			JointId hinge = world.CreateHingeJoint(a, b, .Zero, .(0, 1));
			world.SetJointBreakThresholds(hinge, pass == 0 ? 10.5f : 9.5f, float.MaxValue);
			uint32 jointToken = world.GetJointToken(hinge);
			Run(world, 1);
			float force, torque;
			Check(world.JointReaction(hinge, out force, out torque) == 1 && Math.Abs(force - 10.0f) < 0.1f, "break: reaction is m g");
			JointBreakEvent[2] events = ?;
			int count = world.JointBreakEvents(events);
			if (pass == 0)
			{
				Run(world, 60);
				Check(count == 0 && Status(world, hinge) == 1, "break: holds above the load");
				continue;
			}
			Check(count == 1 && events[0].joint == hinge, "break: event below the load");
			Check(events[0].jointToken == jointToken && events[0].tokenA == world.GetBodyToken(a)
				&& events[0].tokenB == world.GetBodyToken(b), "break: event tokens");
			Check(world.JointBreakEvents(default) == 1, "break: reading does not consume");
			Run(world, 1);
			Check(Status(world, hinge) == 0 && world.JointReaction(hinge, out force, out torque) == 0, "break: joint gone");
			Check(world.JointBreakEvents(events) == 0, "break: stream replaced each step");
		}
	}

	static void EnableDisable()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId a = Anchor(world);
		BodyId b = Ball(world, .(0, -1));
		JointId hinge = world.CreateHingeJoint(a, b, .Zero, .(0, 1));
		Run(world, 120);
		RevoluteJoint data;
		world.SetJointEnabled(hinge, true);
		Run(world, 1);
		float force, torque;
		world.JointReaction(hinge, out force, out torque);
		Check(Math.Abs(force - 10.0f) < 0.1f, "enable: repeating the state keeps the load");
		world.SetJointEnabled(hinge, false);
		Run(world, 1);
		world.TryGetRevoluteJoint(hinge, out data);
		world.JointReaction(hinge, out force, out torque);
		Check(data.pointImpulse == .Zero && force == 0.0f, "disable: impulses and reaction dropped");
		Run(world, 30);
		Check(Position(world, b).y < -1.5f, "disable: body falls");
		world.SetJointEnabled(hinge, true);
		float peak = Peak(world, scope BodyId[](b), 240);
		Check(Gap(world, a, .Zero, b, .(0, 1)) < 0.03f && peak < 15.0f, "re-enable: re-anchored");
	}

	static void Snapshot()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId[5] bodies = ?;
		JointId[4] hinges = ?;
		Chain(world, ref bodies, ref hinges);
		Run(world, 30);
		world.SetJointAnchors(hinges[2], .(0.2f, -0.25f), .(0, 0.25f));
		world.SetPose(bodies[1], .(0.5f, 0), PhysicsMath.TwoPi, true);
		Run(world, 5);
		world.SaveSnapshot();
		uint64 saved = world.ComputeStateHash();
		Run(world, 60);
		uint64 expected = world.ComputeStateHash();
		world.SetJointAnchors(hinges[2], .Zero, .Zero);
		Run(world, 10);
		Check(world.RestoreSnapshot() && world.ComputeStateHash() == saved, "snapshot: restores edits");
		Run(world, 60);
		Check(world.ComputeStateHash() == expected, "snapshot: replay matches");

		// Saved on the tick a break was reported, before the joint is destroyed.
		world.SetJointBreakThresholds(hinges[0], 0.5f, float.MaxValue);
		Run(world, 1);
		Check(world.JointBreakEvents(default) == 1, "snapshot: break pending");
		world.SaveSnapshot();
		Run(world, 1);
		expected = world.ComputeStateHash();
		Run(world, 5);
		Check(world.RestoreSnapshot() && Status(world, hinges[0]) == 1, "snapshot: joint back");
		Run(world, 1);
		Check(Status(world, hinges[0]) == 0 && world.ComputeStateHash() == expected, "snapshot: pending break replayed");
	}
}
