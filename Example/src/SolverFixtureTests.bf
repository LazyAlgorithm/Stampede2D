using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Joints;

namespace Example;

// Fixed geometry and input schedules. The thresholds are listed in solver-fixtures.md.
public static class SolverFixtureTests
{
	private const float Dt = 1.0f / 60.0f;
	private const float Gravity = 9.81f;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		int baseline = BaselineTests.Run();
		checks = 0;
		failures = 0;
		bool gameplayPassed = true;
		SolverSettings highQuality = SolverSettings.HighQuality;
		for (SolverSettings settings in SolverSettings[4](.(), .() { subSteps = 2 }, highQuality, .() { subSteps = 8 }))
		{
			Console.WriteLine(scope $"solver fixtures substeps={settings.subSteps}");
			Chain(settings);
			Motors(settings);
			Incline(settings, 0.2f);
			Incline(settings, 0.8f);
			Restitution(settings, 6.0f);
			Restitution(settings, 0.1f);
			Restitution(settings, 6.0f, flatFace: true);
			Restitution(settings, 0.1f, flatFace: true);
			RestAndWake(settings);
			gameplayPassed &= CharacterTests.RunSolverFixtures(settings.subSteps) == 0;
		}
		Console.WriteLine(scope $"{checks - failures}/{checks} additional rigid-body checks passed ({failures} failures)");
		return baseline == 0 && gameplayPassed && failures == 0 ? 0 : 1;
	}

	private static void Check(bool condition, StringView message)
	{
		checks++;
		if (!condition)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {message}");
		}
	}

	private static PhysicsWorld NewWorld(SolverSettings settings, float gravity = -Gravity)
	{
		PhysicsWorld world = new .(0);
		world.useWorldBounds = false;
		world.gravity = .(0, gravity);
		Check(world.SetSolverSettings(settings), "fixture profile accepted");
		return world;
	}

	private static float KineticEnergy(Rigidbody body)
	{
		float spin = body.angularVelocity;
		return 0.5f * (body.mass * body.velocity.LengthSquared + body.inertia * spin * spin);
	}

	private static void Chain(SolverSettings settings)
	{
		PhysicsWorld world = NewWorld(settings);
		defer delete world;
		Rigidbody[8] links = default;
		JointId[8] joints = default;
		BodyId previous = world.AddBody(.(0, 10), isStatic: true).id;
		for (int i = 0; i < links.Count; i++)
		{
			links[i] = world.AddBody(.(0, 9.5f - i), mass: i == links.Count - 1 ? 4 : 1);
			links[i].AddBoxShape(0.2f, 0.8f);
			joints[i] = world.AddRevoluteJoint(previous, links[i].id, .(0, 10 - i));
			Check(joints[i].IsValid, "chain hinge created");
			previous = links[i].id;
		}

		float peakGap = 0;
		float finalGap = 0;
		float peakSag = 0;
		float peakKinetic = 0;
		bool bounded = true;
		for (int tick = 0; tick < 1200; tick++)
		{
			world.Step(Dt);
			finalGap = 0;
			float kinetic = 0;
			for (int i = 0; i < links.Count; i++)
			{
				bool valid = world.TryGetJointWorldAnchors(joints[i], let a, let b);
				float gap = (b - a).Length;
				bounded &= valid && gap < 0.05f;
				finalGap = Math.Max(finalGap, gap);
				kinetic += KineticEnergy(links[i]);
			}
			float sag = 2.5f - links[links.Count - 1].position.y;
			bounded &= Math.Abs(sag) < 0.4f && kinetic <= float.MaxValue;
			peakGap = Math.Max(peakGap, finalGap);
			peakSag = Math.Max(peakSag, sag);
			peakKinetic = Math.Max(peakKinetic, kinetic);
		}
		Console.WriteLine(scope $"  chain final/peak gap={finalGap:0.000000}/{peakGap:0.000000} m peak sag={peakSag:0.000000} m peak kinetic={peakKinetic:0.000000} J");
		Check(bounded, "loaded chain stays within 5% of link spacing at every anchor and 5% of total length at the tip");
	}

	private static void Motors(SolverSettings settings)
	{
		PhysicsWorld world = NewWorld(settings, 0);
		defer delete world;
		Rigidbody anchor = world.AddBody(.Zero, isStatic: true);
		Rigidbody rotor = world.AddBody(.Zero);
		rotor.AddCircleShape(0.25f);
		JointId hinge = world.CreateHingeJoint(anchor.id, rotor.id, .Zero, .Zero);
		Rigidbody carriage = world.AddBody(.(0, 2));
		carriage.AddBoxShape(0.5f, 0.5f);
		JointId slider = world.CreateSliderJoint(anchor.id, carriage.id, .(0, 2), .Zero, .(1, 0), .(1, 0));
		Check(hinge.IsValid && slider.IsValid, "motor joints created");

		JointControls controls = default;
		controls.limitEnabled = true;
		controls.motorEnabled = true;
		controls.minimum = -0.25f;
		controls.maximum = 0.5f;
		controls.damping = 20;
		controls.maxForce = 100;
		float peakAngleBeyond = 0;
		float peakTravelBeyond = 0;
		float peakAxisError = 0;
		float peakKinetic = 0;
		bool bounded = true;
		for (int pass = 0; pass < 8; pass++)
		{
			bool forward = pass % 2 == 0;
			controls.targetVelocity = forward ? 2.0f : -2.0f;
			Check(world.ConfigureJoint(hinge, controls) == .None && world.ConfigureJoint(slider, controls) == .None,
				"both motors accept each reversal");
			for (int tick = 0; tick < 120; tick++)
			{
				world.Step(Dt);
				float angle = rotor.rotation;
				float travel = carriage.position.x;
				float angleBeyond = Math.Max(controls.minimum - angle, angle - controls.maximum);
				float travelBeyond = Math.Max(controls.minimum - travel, travel - controls.maximum);
				float axisError = Math.Max(rotor.position.Length, Math.Abs(carriage.position.y - 2));
				float kinetic = KineticEnergy(rotor) + KineticEnergy(carriage);
				bounded &= angleBeyond < 0.02f && travelBeyond < 0.02f && axisError < 0.01f && kinetic <= float.MaxValue;
				peakAngleBeyond = Math.Max(peakAngleBeyond, angleBeyond);
				peakTravelBeyond = Math.Max(peakTravelBeyond, travelBeyond);
				peakAxisError = Math.Max(peakAxisError, axisError);
				peakKinetic = Math.Max(peakKinetic, kinetic);
			}
			float target = forward ? controls.maximum : controls.minimum;
			Check(Math.Abs(rotor.rotation - target) < 0.02f && Math.Abs(carriage.position.x - target) < 0.02f,
				scope $"motors reach limit {target} on reversal {pass} (hinge {rotor.rotation}, slider {carriage.position.x})");
		}
		Console.WriteLine(scope $"  motors peak limit overshoot hinge={peakAngleBeyond:0.000000} rad slider={peakTravelBeyond:0.000000} m axis/anchor={peakAxisError:0.000000} m peak kinetic={peakKinetic:0.000000} J");
		Check(bounded, "motor limits and axis errors stay bounded during every reversal");
	}

	private static void Incline(SolverSettings settings, float friction)
	{
		const float Angle = 0.35f;
		const int Ticks = 90;
		Vector2D downhill = Vector2D(1, 0).Rotate(-Angle);
		Vector2D normal = Vector2D(0, 1).Rotate(-Angle);
		PhysicsWorld world = NewWorld(settings);
		defer delete world;
		Rigidbody ramp = world.AddBody(normal * -0.5f, isStatic: true);
		ramp.AddBoxShape(80, 1, restitution: 0, friction: friction);
		ramp.rotation = -Angle;
		Vector2D start = normal * 0.5f;
		Rigidbody crate = world.AddBody(start, freezeRotation: true);
		crate.AddBoxShape(1, 1, restitution: 0, friction: friction);
		crate.rotation = -Angle;
		crate.linearDamping = 0;
		crate.SetAllowSleep(false);
		float peakDepth = 0;
		bool supported = true;
		for (int tick = 0; tick < Ticks; tick++)
		{
			world.Step(Dt);
			float depth = 0.5f - Vector2D.Dot(crate.position, normal);
			peakDepth = Math.Max(peakDepth, depth);
			supported &= Math.Abs(depth) < 0.015f;
		}
		float acceleration = Gravity * Math.Max(0, Math.Sin(Angle) - friction * Math.Cos(Angle));
		float elapsed = Ticks * Dt;
		float expectedSpeed = acceleration * elapsed;
		float expectedTravel = 0.5f * acceleration * elapsed * elapsed;
		float speed = Vector2D.Dot(crate.velocity, downhill);
		float travel = Vector2D.Dot(crate.position - start, downhill);
		float energy = KineticEnergy(crate);
		Console.WriteLine(scope $"  incline mu={friction} travel={travel:0.000000}/{expectedTravel:0.000000} m speed={speed:0.000000}/{expectedSpeed:0.000000} m/s penetration={peakDepth:0.000000} m kinetic={energy:0.000000} J");
		Check(supported, "incline supports the crate within 15 mm");
		if (acceleration > 0)
			Check(Math.Abs(speed - expectedSpeed) < 0.12f && Math.Abs(travel - expectedTravel) < 0.12f
				&& Math.Abs(energy - 0.5f * expectedSpeed * expectedSpeed) < 0.35f, "sliding follows the Coulomb incline reference");
		else
			Check(Math.Abs(travel) < 0.01f && energy < 0.0001f, "friction holds the crate parked");
	}

	private static void Restitution(SolverSettings settings, float approach, bool flatFace = false)
	{
		const float Coefficient = 0.6f;
		PhysicsWorld world = NewWorld(settings, 0);
		defer delete world;
		world.AddBody(.(0, -0.5f), isStatic: true).AddBoxShape(20, 1, restitution: Coefficient, friction: 0);
		Rigidbody body = world.AddBody(.(0, approach > 1 ? 1.5f : 0.25f));
		if (flatFace)
			body.AddBoxShape(0.5f, 0.5f, restitution: Coefficient, friction: 0);
		else
			body.AddCircleShape(0.25f, restitution: Coefficient, friction: 0);
		body.linearDamping = 0;
		body.SetAllowSleep(false);
		body.velocity = .(0, -approach);
		float incidentEnergy = KineticEnergy(body);
		float peakRebound = 0;
		float peakReboundEnergy = 0;
		float peakSpin = 0;
		float peakDepth = 0;
		bool bounded = true;
		for (int tick = 0; tick < 120; tick++)
		{
			world.Step(Dt);
			float speed = body.velocity.y;
			float depth = 0.25f - body.position.y;
			float energy = KineticEnergy(body);
			bounded &= depth <= approach * Dt + 0.005f && Math.Abs(speed) <= approach + 0.001f;
			bounded &= energy <= incidentEnergy * 1.001f;
			peakDepth = Math.Max(peakDepth, depth);
			peakSpin = Math.Max(peakSpin, Math.Abs(body.angularVelocity));
			if (speed > 0)
			{
				peakRebound = Math.Max(peakRebound, speed);
				peakReboundEnergy = Math.Max(peakReboundEnergy, energy);
			}
		}
		float ratio = peakReboundEnergy / incidentEnergy;
		StringView shape = flatFace ? "box" : "circle";
		Console.WriteLine(scope $"  restitution {shape} incident={approach} m/s rebound={peakRebound:0.000000} m/s energy={incidentEnergy:0.000000}->{peakReboundEnergy:0.000000} J ratio={ratio:0.000000} penetration={peakDepth:0.000000} m spin={peakSpin:0.000000} rad/s");
		float expected = approach > 1 ? Coefficient : 0.0f;
		Check(bounded && Math.Abs(peakRebound / approach - expected) < 0.01f && Math.Abs(ratio - expected * expected) < 0.01f
			&& Math.Abs(body.velocity.y - expected * approach) < 0.01f, "rebound speed and energy follow restitution and its low-speed cutoff");
		if (flatFace)
			Check(peakSpin < 0.001f, "centered face impact does not create spin");
	}

	private static float FloorPenetration(Rigidbody crate)
	{
		float extent = 0.5f * (Math.Abs(Math.Sin(crate.rotation)) + Math.Abs(Math.Cos(crate.rotation)));
		return Math.Max(0, extent - crate.position.y);
	}

	private static void RestAndWake(SolverSettings settings)
	{
		PhysicsWorld world = NewWorld(settings);
		defer delete world;
		world.AddBody(.(0, -0.5f), isStatic: true).AddBoxShape(20, 1, restitution: 0, friction: 0.6f);
		Rigidbody active = world.AddBody(.(-4, 0.5f));
		active.AddBoxShape(1, 1, restitution: 0, friction: 0.6f);
		active.SetAllowSleep(false);
		Rigidbody sleeper = world.AddBody(.(4, 0.5f));
		sleeper.AddBoxShape(1, 1, restitution: 0, friction: 0.6f);
		for (int tick = 0; tick < 240; tick++)
			world.Step(Dt);
		Check(sleeper.IsSleeping, "sleep-enabled crate settles");

		Vector2D start = active.position;
		Vector2D sleepingAt = sleeper.position;
		float peakDrift = 0;
		float peakDepth = 0;
		float peakKinetic = 0;
		bool steady = true;
		for (int tick = 0; tick < 36000; tick++)
		{
			world.Step(Dt);
			float drift = (active.position - start).Length;
			float depth = FloorPenetration(active);
			float kinetic = KineticEnergy(active);
			steady &= drift < 0.005f && depth < 0.015f && kinetic < 0.0001f && !active.IsSleeping
				&& sleeper.IsSleeping && sleeper.position == sleepingAt && world.GetSolverConstraintCount() >= 2;
			peakDrift = Math.Max(peakDrift, drift);
			peakDepth = Math.Max(peakDepth, depth);
			peakKinetic = Math.Max(peakKinetic, kinetic);
		}
		Check(steady, "live contacts and sleeping neighbour remain steady for ten simulated minutes");

		sleeper.velocity = .(1, 0);
		world.Step(Dt);
		Check(!sleeper.IsSleeping && sleeper.position.x > sleepingAt.x, "velocity wakes and moves the sleeping crate");
		int sleepTick = 0;
		for (int tick = 1; tick <= 600; tick++)
		{
			world.Step(Dt);
			if (sleeper.IsSleeping && sleepTick == 0)
				sleepTick = tick;
		}
		float wakeTravel = sleeper.position.x - sleepingAt.x;
		Console.WriteLine(scope $"  rest ticks=36000 drift={peakDrift:0.000000} m penetration={peakDepth:0.000000} m kinetic={peakKinetic:0.000000000} J wake travel={wakeTravel:0.000000} m resleep tick={sleepTick}");
		Check(wakeTravel > 0.02f && wakeTravel < 0.25f && sleepTick > 0 && sleeper.IsSleeping && sleeper.velocity == .Zero
			&& sleeper.angularVelocity == 0, "woken crate travels, stops, and returns to sleep");
	}
}
