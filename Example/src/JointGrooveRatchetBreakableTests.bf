using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Example;

// Headless checks for the P7d Groove and Ratchet joints, breakable-joint
// support and the Generic configurable joint. Run with
// `Example --test-joint-groove-ratchet-breakable`; no window is created.
//
// Covers the groove's free slide inside its segment and the hard stop at both
// endpoints, the ratchet's one-way rotation (free forward, locked backward),
// breakable force and torque thresholds with exactly one JointBreakEvent per
// break, identical break ticks under 0 and 4 workers, the Generic hinge and
// slider compositions plus its limited/spring/motor modes, queued creation and
// snapshot + worker parity for all three new pools.
public static class JointGrooveRatchetBreakableTests
{
	private static int checks;
	private static int failures;

	private const float DeltaTime = PhysicsSettings.DeltaTime;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestGrooveSlidesAndCannotLeave();
		TestRatchetTurnsOneWay();
		TestBreakableForceThreshold();
		TestBreakableTorqueThreshold();
		TestBreakEventsFireOnce();
		TestGenericHinge();
		TestGenericSlider();
		TestGenericModes();
		TestQueuedCreation();
		TestSnapshotAndWorkerParity();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// A body anchored on a horizontal groove may slide freely, but the
	// perpendicular row keeps it on the line and the axial row stops it at both
	// endpoints instead of letting it run past the segment.
	private static void TestGrooveSlidesAndCannotLeave()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody rail = world.AddBody(.Zero, 1.0f, true, 0.0f);
		rail.SetBoxShape(0.1f, 0.1f, 0.0f, 0.5f);
		Rigidbody slider = world.AddBody(.Zero, 1.0f, false, 0.0f);
		slider.SetCircleShape(0.2f, 0.0f, 0.5f);

		JointId groove = world.AddGrooveJoint(rail.id, slider.id, .(-2.0f, 0.0f), .(2.0f, 0.0f), .Zero);
		Check(groove.IsValid, "groove joint creates a valid JointId");

		GrooveJoint poolJoint;
		bool hasJoint = world.TryGetGrooveJoint(groove, out poolJoint);
		Check(hasJoint && Math.Abs(poolJoint.localAnchorA.x + 2.0f) < 0.0001f
			&& Math.Abs(poolJoint.localGrooveB.x - 2.0f) < 0.0001f,
			"the groove pool stores the segment endpoints in body A's local frame");

		// Slide right into the far endpoint.
		world.SetVelocity(slider.id, .(3.0f, 0.0f));
		float maxPerpendicular = 0.0f;
		for (int tick = 0; tick < 180; tick++)
		{
			world.Step(DeltaTime);
			maxPerpendicular = Math.Max(maxPerpendicular, Math.Abs(slider.position.y));
		}

		Check(maxPerpendicular < 0.02f,
			scope $"the groove holds the anchor on its line (max perpendicular error {maxPerpendicular} m)");
		Check(slider.position.x > 1.95f && slider.position.x < 2.05f,
			scope $"the slider reaches the far endpoint and stops there ({slider.position.x})");

		// Drive hard back toward the near endpoint; it must stop there as well.
		world.SetVelocity(slider.id, .(-8.0f, 0.0f));
		for (int tick = 0; tick < 180; tick++)
		{
			world.Step(DeltaTime);
			maxPerpendicular = Math.Max(maxPerpendicular, Math.Abs(slider.position.y));
		}

		Check(slider.position.x < -1.95f && slider.position.x > -2.05f,
			scope $"the slider reaches the near endpoint and cannot leave the segment ({slider.position.x})");
		Check(maxPerpendicular < 0.02f, "the anchor stays on the groove line for the whole run");

		Vector2D anchorA;
		Vector2D anchorB;
		Check(world.TryGetJointWorldAnchors(groove, out anchorA, out anchorB)
			&& Math.Abs(anchorA.x + 2.0f) < 0.0001f
			&& (anchorB - slider.position).Length < 0.0001f,
			"world-anchor accessors cover the groove joint");

		// Rolling body A carries the groove with it: the segment is body-local.
		world.SetVelocity(slider.id, .Zero);
		world.SetRotation(rail.id, PhysicsMath.HalfPi);
		world.SetPosition(slider.id, .(0.0f, 1.0f));
		for (int tick = 0; tick < 60; tick++)
			world.Step(DeltaTime);
		Check(Math.Abs(slider.position.x) < 0.03f,
			scope $"a rotated groove constrains along its rotated axis ({slider.position.x})");
	}

	// Forward rotation climbs the ratchet's teeth freely; backward rotation is
	// stopped at the latched tooth, so the body can never return to its start.
	private static void TestRatchetTurnsOneWay()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, 1.0f, false, 0.0f);
		body.SetCircleShape(0.3f, 0.0f, 0.5f);

		JointId ratchet = world.AddRatchetJoint(body.id, 0.2f, 0.0f);
		Check(ratchet.IsValid, "ratchet joint creates a valid JointId");

		RatchetJoint poolJoint;
		bool hasJoint = world.TryGetRatchetJoint(ratchet, out poolJoint);
		Check(hasJoint && Math.Abs(poolJoint.pitch - 0.2f) < 0.0001f
			&& Math.Abs(poolJoint.toothAngle) < 0.0001f,
			"the ratchet pool stores the pitch and starts on a tooth");

		// Forward: free rotation.
		world.SetAngularVelocity(body.id, 4.0f);
		for (int tick = 0; tick < 60; tick++)
			world.Step(DeltaTime);

		float forwardRotation = body.rotation;
		Check(forwardRotation > 1.0f,
			scope $"the ratchet turns freely in the forward direction ({forwardRotation} rad)");

		world.TryGetRatchetJoint(ratchet, out poolJoint);
		float gap = forwardRotation - poolJoint.toothAngle;
		Check(poolJoint.toothAngle >= -0.001f && gap >= -0.02f && gap <= poolJoint.pitch + 0.02f,
			scope $"the latched tooth trails the rotation by at most one pitch (gap {gap})");

		// Backward: the unilateral row locks at the current tooth.
		world.SetAngularVelocity(body.id, -4.0f);
		for (int tick = 0; tick < 180; tick++)
			world.Step(DeltaTime);

		Check(body.rotation > forwardRotation - poolJoint.pitch - 0.05f,
			scope $"the ratchet cannot rotate backward past its tooth (rotation {body.rotation})");
		Check(body.rotation > 0.5f, "the reverse drive never rewinds the forward rotation");

		// A fresh ratchet must block reverse motion immediately as well.
		PhysicsWorld lockedWorld = scope .(0);
		lockedWorld.useWorldBounds = false;
		Rigidbody lockedBody = lockedWorld.AddBody(.Zero, 1.0f, false, 0.0f);
		lockedBody.SetCircleShape(0.3f, 0.0f, 0.5f);
		lockedWorld.AddRatchetJoint(lockedBody.id, 0.2f, 0.0f);
		lockedWorld.SetAngularVelocity(lockedBody.id, -3.0f);
		for (int tick = 0; tick < 60; tick++)
			lockedWorld.Step(DeltaTime);

		Check(Math.Abs(lockedBody.rotation) < 0.05f,
			scope $"a fresh ratchet blocks reverse rotation ({lockedBody.rotation} rad)");
	}

	// The reference run records the unbroken reaction-force history; a breakable
	// joint configured with half the peak force must report its event, and be
	// destroyed on the following tick, at exactly the first tick the reference
	// exceeded the threshold. 0 and 4 workers agree on that tick and every hash.
	private static void TestBreakableForceThreshold()
	{
		const int historyTicks = 240;

		List<float> reactions = scope .();

		PhysicsWorld reference = scope .(0);
		JointId referenceJoint = BuildBreakingDistanceScene(reference, false, 0.0f);
		BodyId anchorBody;
		BodyId movingBody;
		reference.TryGetJointBodies(referenceJoint, out anchorBody, out movingBody);
		for (int tick = 0; tick < historyTicks; tick++)
		{
			reference.Step(DeltaTime);
			float force;
			float torque;
			reference.TryGetJointReaction(referenceJoint, out force, out torque);
			reactions.Add(force);
		}

		float peak = 0.0f;
		for (int i = 0; i < reactions.Count; i++)
			peak = Math.Max(peak, reactions[i]);
		float threshold = peak * 0.5f;
		Check(peak > 0.5f && threshold > 0.0f,
			scope $"the hanging joint develops a measurable reaction force (peak {peak} N)");

		int expectedTick = -1;
		for (int i = 0; i < reactions.Count; i++)
		{
			if (reactions[i] > threshold)
			{
				expectedTick = i;
				break;
			}
		}
		Check(expectedTick >= 0, "the reference force crosses the chosen threshold");

		PhysicsWorld single = scope .(0);
		PhysicsWorld quad = scope .(4);
		JointId singleJoint = BuildBreakingDistanceScene(single, true, threshold);
		BuildBreakingDistanceScene(quad, true, threshold);

		int singleBreakTick = -1;
		int quadBreakTick = -1;
		int destroyTick = -1;
		bool hashesMatch = true;
		for (int tick = 0; tick < historyTicks; tick++)
		{
			single.Step(DeltaTime);
			quad.Step(DeltaTime);

			if (single.ComputeStateHash() != quad.ComputeStateHash())
				hashesMatch = false;

			if (singleBreakTick < 0 && single.GetJointBreakEventCount() > 0)
				singleBreakTick = tick;
			if (quadBreakTick < 0 && quad.GetJointBreakEventCount() > 0)
				quadBreakTick = tick;
			if (singleBreakTick >= 0 && destroyTick < 0 && !single.IsJointValid(singleJoint))
				destroyTick = tick;
		}

		Check(singleBreakTick == expectedTick,
			scope $"the joint breaks on the first tick the reaction force exceeds its threshold ({singleBreakTick} vs {expectedTick})");
		Check(quadBreakTick == expectedTick,
			scope $"4 workers report the same break tick ({quadBreakTick} vs {expectedTick})");
		Check(singleBreakTick == quadBreakTick, "0-worker and 4-worker break ticks are identical");
		Check(hashesMatch, "breakable worlds stay hash-identical across worker counts");
		Check(destroyTick == singleBreakTick + 1,
			scope $"the break is queued as a DestroyJoint one tick later ({destroyTick} vs {singleBreakTick + 1})");
		Check(!single.IsBodySleeping(anchorBody) && !single.IsBodySleeping(movingBody),
			"the break wakes both connected bodies");

		float trailingForce;
		float trailingTorque;
		Check(!single.TryGetJointReaction(singleJoint, out trailingForce, out trailingTorque),
			"the broken joint is destroyed on the following tick");
		Check(single.GetJointCount() == 0 && quad.GetJointCount() == 0,
			"no active joints remain after the break in either worker mode");

		// The event carries the joint and the force that crossed the threshold.
		// Events live only for the tick that produced them, so re-run to observe.
		PhysicsWorld observed = scope .(0);
		JointId observedJoint = BuildBreakingDistanceScene(observed, true, threshold);
		JointBreakEvent breakEvent = .();
		bool sawEvent = false;
		for (int tick = 0; tick < historyTicks; tick++)
		{
			observed.Step(DeltaTime);
			if (observed.GetJointBreakEventCount() > 0)
			{
				Check(observed.TryGetJointBreakEvent(0, out breakEvent), "the break event is readable");
				Check(breakEvent.joint == observedJoint, "the break event names the broken joint");
				Check(breakEvent.reactionForce > threshold, "the event force exceeds the configured threshold");
				sawEvent = true;
				break;
			}
		}
		Check(sawEvent, "the breakable joint reports a JointBreakEvent");
	}

	// A ratchet driven backward generates the angular reaction that its
	// breakTorque threshold watches; a huge threshold never fires.
	private static void TestBreakableTorqueThreshold()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody body = world.AddBody(.Zero, 1.0f, false, 0.0f);
		body.SetCircleShape(0.3f, 0.0f, 0.5f);

		RatchetJointDef def = RatchetJointDef.Default();
		def.bodyA = body.id;
		def.pitch = 0.2f;
		def.breakable = true;
		def.breakForce = float.MaxValue;
		def.breakTorque = 0.0001f;
		JointId ratchet = world.AddRatchetJoint(def);

		world.SetAngularVelocity(body.id, -2.0f);
		world.Step(DeltaTime);

		JointBreakEvent breakEvent = .();
		bool hasEvent = world.GetJointBreakEventCount() > 0;
		Check(hasEvent, "a ratchet breakTorque threshold produces a break event");
		Check(hasEvent && world.TryGetJointBreakEvent(0, out breakEvent)
			&& breakEvent.joint == ratchet
			&& breakEvent.reactionTorque > 0.0001f,
			"the torque break event carries the angular reaction above the threshold");

		world.Step(DeltaTime);
		Check(!world.IsJointValid(ratchet), "the torque-broken ratchet is destroyed on the following tick");

		// A threshold above any reachable torque leaves the joint intact.
		PhysicsWorld safe = scope .(0);
		safe.useWorldBounds = false;
		Rigidbody safeBody = safe.AddBody(.Zero, 1.0f, false, 0.0f);
		safeBody.SetCircleShape(0.3f, 0.0f, 0.5f);
		RatchetJointDef safeDef = RatchetJointDef.Default();
		safeDef.bodyA = safeBody.id;
		safeDef.pitch = 0.2f;
		safeDef.breakable = true;
		safeDef.breakTorque = 1000.0f;
		JointId safeRatchet = safe.AddRatchetJoint(safeDef);
		safe.SetAngularVelocity(safeBody.id, -2.0f);
		for (int tick = 0; tick < 30; tick++)
			safe.Step(DeltaTime);
		Check(safe.IsJointValid(safeRatchet) && safe.GetJointBreakEventCount() == 0,
			"a threshold above the reaction keeps the joint intact");
	}

	// Two breakable joints loaded at the same time emit exactly one event each,
	// sorted by JointId, and never again after the destroy tick.
	private static void TestBreakEventsFireOnce()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		JointId first = AddInstantBreakPair(world, 0.0f);
		JointId second = AddInstantBreakPair(world, 4.0f);

		world.Step(DeltaTime);
		Check(world.GetJointBreakEventCount() == 2,
			scope $"two simultaneous breaks report exactly two events ({world.GetJointBreakEventCount()})");

		JointBreakEvent eventA = .();
		JointBreakEvent eventB = .();
		bool readable = world.TryGetJointBreakEvent(0, out eventA) && world.TryGetJointBreakEvent(1, out eventB);
		Check(readable, "both break events are readable");
		Check(readable && eventA.joint == first && eventB.joint == second,
			"break events are sorted by JointId");
		Check(readable && eventA.joint.index < eventB.joint.index, "the event order is ascending");

		world.Step(DeltaTime);
		Check(world.GetJointBreakEventCount() == 0, "the break events fire only once");
		Check(!world.IsJointValid(first) && !world.IsJointValid(second),
			"both broken joints are destroyed on the following tick");
		Check(world.GetJointCount() == 0, "no active joints remain after the breaks");
	}

	// A Generic joint with both linear axes locked and rotation free is a hinge:
	// the anchors stay coincident while the body swings.
	private static void TestGenericHinge()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody pivot = world.AddBody(.Zero, 1.0f, true, 0.0f);
		pivot.SetBoxShape(0.1f, 0.1f, 0.0f, 0.5f);
		Rigidbody arm = world.AddBody(.(1.0f, 0.0f), 2.0f, false, 1.0f);
		arm.SetBoxShape(0.5f, 0.1f, 0.0f, 0.5f);

		JointId hinge = world.AddGenericJoint(pivot.id, arm.id, .Zero,
			GenericAxis.LockedAxis(), GenericAxis.LockedAxis(), GenericAxis.FreeAxis());
		Check(hinge.IsValid, "generic hinge creates a valid JointId");

		float maxSeparation = 0.0f;
		float maxRotation = 0.0f;
		float minY = 0.0f;
		for (int tick = 0; tick < 240; tick++)
		{
			world.Step(DeltaTime);
			Vector2D anchorA;
			Vector2D anchorB;
			if (world.TryGetJointWorldAnchors(hinge, out anchorA, out anchorB))
				maxSeparation = Math.Max(maxSeparation, (anchorB - anchorA).Length);
			maxRotation = Math.Max(maxRotation, Math.Abs(arm.rotation));
			minY = Math.Min(minY, arm.position.y);
		}

		Check(maxSeparation < 0.01f,
			scope $"the generic hinge keeps its anchors coincident (max separation {maxSeparation} m)");
		Check(maxRotation > 0.5f && minY < -0.3f,
			scope $"the generic hinge allows free rotation under gravity (max rotation {maxRotation}, min y {minY})");

		GenericJoint poolJoint;
		Check(world.TryGetGenericJoint(hinge, out poolJoint)
			&& poolJoint.linearX.mode == .Locked
			&& poolJoint.linearY.mode == .Locked
			&& poolJoint.angular.mode == .Free,
			"the generic pool preserves the per-axis modes");
		Check(poolJoint.reactionImpulse > 0.0f, "the hinge carries a linear reaction");
	}

	// A Generic joint with the local-Y translation and the relative angle locked
	// is a slider: body B advances along body A's local X axis without drifting
	// off the axis or rotating.
	private static void TestGenericSlider()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody rail = world.AddBody(.Zero, 1.0f, true, 0.0f);
		rail.SetBoxShape(0.1f, 0.1f, 0.0f, 0.5f);
		Rigidbody carriage = world.AddBody(.(1.0f, 0.0f), 1.0f, false, 1.0f);
		carriage.SetCircleShape(0.2f, 0.0f, 0.5f);

		JointId slider = world.AddGenericJoint(rail.id, carriage.id, carriage.position,
			GenericAxis.FreeAxis(), GenericAxis.LockedAxis(), GenericAxis.LockedAxis());
		Check(slider.IsValid, "generic slider creates a valid JointId");

		world.SetVelocity(carriage.id, .(2.0f, 0.0f));
		float maxPerpendicular = 0.0f;
		for (int tick = 0; tick < 180; tick++)
		{
			world.Step(DeltaTime);
			maxPerpendicular = Math.Max(maxPerpendicular, Math.Abs(carriage.position.y));
		}

		Check(carriage.position.x > 3.0f,
			scope $"the generic slider advances along body A's local X axis ({carriage.position.x})");
		Check(maxPerpendicular < 0.01f,
			scope $"the slider does not drift off its axis (max drift {maxPerpendicular} m)");
		Check(Math.Abs(carriage.rotation) < 0.01f,
			scope $"the slider locks the relative rotation ({carriage.rotation} rad)");
	}

	// Exercise the remaining per-axis modes: a limited slider stops at its
	// bounds, a spring axis pulls back to zero, and a motor axis reaches its
	// target speed.
	private static void TestGenericModes()
	{
		// Limited.
		{
			PhysicsWorld world = scope .(0);
			world.useWorldBounds = false;
			Rigidbody rail = world.AddBody(.Zero, 1.0f, true, 0.0f);
			rail.SetBoxShape(0.1f, 0.1f, 0.0f, 0.5f);
			Rigidbody carriage = world.AddBody(.(1.0f, 0.0f), 1.0f, false, 0.0f);
			carriage.SetCircleShape(0.2f, 0.0f, 0.5f);

			JointId limited = world.AddGenericJoint(rail.id, carriage.id, carriage.position,
				GenericAxis.LimitedAxis(-0.25f, 0.25f), GenericAxis.LockedAxis(), GenericAxis.LockedAxis());

			world.SetVelocity(carriage.id, .(4.0f, 0.0f));
			for (int tick = 0; tick < 180; tick++)
				world.Step(DeltaTime);

			Check(world.IsJointValid(limited)
				&& carriage.position.x > 1.2f && carriage.position.x < 1.3f,
				scope $"a generic limited axis stops at its upper bound ({carriage.position.x})");
		}

		// Spring.
		{
			PhysicsWorld world = scope .(0);
			world.useWorldBounds = false;
			Rigidbody rail = world.AddBody(.Zero, 1.0f, true, 0.0f);
			rail.SetBoxShape(0.1f, 0.1f, 0.0f, 0.5f);
			Rigidbody carriage = world.AddBody(.(1.0f, 0.0f), 1.0f, false, 0.0f);
			carriage.SetCircleShape(0.2f, 0.0f, 0.5f);

			JointId spring = world.AddGenericJoint(rail.id, carriage.id, carriage.position,
				GenericAxis.SpringAxis(80.0f, 8.0f), GenericAxis.LockedAxis(), GenericAxis.LockedAxis());

			world.SetPosition(carriage.id, .(1.6f, 0.0f));
			for (int tick = 0; tick < 240; tick++)
				world.Step(DeltaTime);

			Check(world.IsJointValid(spring) && Math.Abs(carriage.position.x - 1.0f) < 0.05f,
				scope $"a generic spring axis pulls back to zero ({carriage.position.x})");
		}

		// Motor.
		{
			PhysicsWorld world = scope .(0);
			world.useWorldBounds = false;
			Rigidbody rail = world.AddBody(.Zero, 1.0f, true, 0.0f);
			rail.SetBoxShape(0.1f, 0.1f, 0.0f, 0.5f);
			Rigidbody carriage = world.AddBody(.(1.0f, 0.0f), 1.0f, false, 0.0f);
			carriage.SetCircleShape(0.2f, 0.0f, 0.5f);

			JointId motor = world.AddGenericJoint(rail.id, carriage.id, carriage.position,
				GenericAxis.MotorAxis(1.0f, 200.0f), GenericAxis.LockedAxis(), GenericAxis.LockedAxis());

			for (int tick = 0; tick < 60; tick++)
				world.Step(DeltaTime);

			Check(world.IsJointValid(motor) && carriage.position.x > 1.4f,
				scope $"a generic motor axis drives toward its target speed ({carriage.position.x})");
		}
	}

	// Queued CreateGrooveJoint/CreateRatchetJoint/CreateGenericJoint commands
	// carry the pre-assigned handles and apply at their target tick.
	private static void TestQueuedCreation()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody rail = world.AddBody(.Zero, 1.0f, true, 0.0f);
		rail.SetBoxShape(0.1f, 0.1f, 0.0f, 0.5f);
		Rigidbody slider = world.AddBody(.Zero, 1.0f, false, 0.0f);
		slider.SetCircleShape(0.2f, 0.0f, 0.5f);
		Rigidbody wheel = world.AddBody(.(5.0f, 0.0f), 1.0f, false, 0.0f);
		wheel.SetCircleShape(0.3f, 0.0f, 0.5f);
		Rigidbody carriage = world.AddBody(.(9.0f, 0.0f), 1.0f, false, 0.0f);
		carriage.SetCircleShape(0.2f, 0.0f, 0.5f);
		Rigidbody genericRail = world.AddBody(.(8.0f, 0.0f), 1.0f, true, 0.0f);
		genericRail.SetBoxShape(0.1f, 0.1f, 0.0f, 0.5f);

		JointId grooveSlot = world.ReserveJointSlot();
		JointId ratchetSlot = world.ReserveJointSlot();
		JointId genericSlot = world.ReserveJointSlot();

		GrooveJointDef grooveDef = GrooveJointDef.Default();
		grooveDef.bodyA = rail.id;
		grooveDef.bodyB = slider.id;
		grooveDef.localAnchorA = .(-1.0f, 0.0f);
		grooveDef.localGrooveB = .(1.0f, 0.0f);
		RatchetJointDef ratchetDef = RatchetJointDef.Default();
		ratchetDef.bodyA = wheel.id;
		ratchetDef.pitch = 0.1f;
		GenericJointDef genericDef = GenericJointDef.Default();
		genericDef.bodyA = genericRail.id;
		genericDef.bodyB = carriage.id;
		genericDef.localAnchorA = .(1.0f, 0.0f);
		genericDef.linearX = GenericAxis.LockedAxis();
		genericDef.linearY = GenericAxis.LockedAxis();

		world.QueueCommand(PhysicsCommand.CreateGrooveJoint(grooveDef, grooveSlot, world.TickCount, 1));
		world.QueueCommand(PhysicsCommand.CreateRatchetJoint(ratchetDef, ratchetSlot, world.TickCount, 2));
		world.QueueCommand(PhysicsCommand.CreateGenericJoint(genericDef, genericSlot, world.TickCount, 3));
		world.Step(DeltaTime);

		Check(world.IsJointValid(grooveSlot) && world.IsJointValid(ratchetSlot) && world.IsJointValid(genericSlot),
			"queued groove/ratchet/generic creations apply at their target tick");

		GrooveJoint groove;
		RatchetJoint ratchet;
		GenericJoint generic;
		Check(world.TryGetGrooveJoint(grooveSlot, out groove) && Math.Abs(groove.localGrooveB.x - 1.0f) < 0.0001f,
			"the queued groove carries its segment");
		Check(world.TryGetRatchetJoint(ratchetSlot, out ratchet) && Math.Abs(ratchet.pitch - 0.1f) < 0.0001f,
			"the queued ratchet carries its pitch");
		Check(world.TryGetGenericJoint(genericSlot, out generic)
			&& generic.linearX.mode == .Locked && generic.linearY.mode == .Locked,
			"the queued generic carries its axis modes");
	}

	// Snapshot -> run -> restore -> resimulate reproduces the uninterrupted state
	// for all three pools, and 0-worker vs 4-worker runs agree on every tick.
	private static void TestSnapshotAndWorkerParity()
	{
		const int tickCount = 60;

		PhysicsWorld reference = scope .(4);
		BuildMixedScene(reference);
		for (int tick = 0; tick < tickCount * 3; tick++)
			reference.Step(DeltaTime);

		PhysicsWorld tested = scope .(4);
		BuildMixedScene(tested);
		for (int tick = 0; tick < tickCount; tick++)
			tested.Step(DeltaTime);
		tested.SaveSnapshot();
		for (int tick = 0; tick < tickCount; tick++)
			tested.Step(DeltaTime);
		bool restored = tested.RestoreSnapshot();
		Check(restored, "groove/ratchet/generic snapshot restores successfully");
		for (int tick = 0; tick < tickCount * 2; tick++)
			tested.Step(DeltaTime);

		Check(tested.TickCount == reference.TickCount,
			scope $"tick count round-trips ({tested.TickCount} vs {reference.TickCount})");
		Check(tested.ComputeStateHash() == reference.ComputeStateHash(),
			"restored groove/ratchet/generic world resimulates to the uninterrupted state hash");

		PhysicsWorld single = scope .(0);
		PhysicsWorld quad = scope .(4);
		BuildMixedScene(single);
		BuildMixedScene(quad);

		bool identical = true;
		int firstDivergence = -1;
		for (int tick = 0; tick < 300; tick++)
		{
			single.Step(DeltaTime);
			quad.Step(DeltaTime);
			if (single.ComputeStateHash() != quad.ComputeStateHash())
			{
				identical = false;
				if (firstDivergence < 0)
					firstDivergence = tick;
			}
		}

		Check(identical, scope $"0-vs-4 worker groove/ratchet/generic hash parity for 300 ticks (first divergence {firstDivergence})");
		Check(single.GetJointCount() == quad.GetJointCount(), "both worker modes keep the same joint count");
	}

	// Deterministic mixed scene: a groove slider, a world-anchored ratchet and a
	// generic slider, all with live rows and non-zero accumulators.
	private static void BuildMixedScene(PhysicsWorld world)
	{
		world.useWorldBounds = false;

		Rigidbody rail = world.AddBody(.Zero, 1.0f, true, 0.0f);
		rail.SetBoxShape(0.1f, 0.1f, 0.0f, 0.5f);
		Rigidbody grooveSlider = world.AddBody(.Zero, 1.0f, false, 0.0f);
		grooveSlider.SetCircleShape(0.2f, 0.0f, 0.5f);
		world.SetVelocity(grooveSlider.id, .(2.5f, 0.0f));
		world.AddGrooveJoint(rail.id, grooveSlider.id, .(-2.0f, 0.0f), .(2.0f, 0.0f), .Zero);

		Rigidbody wheel = world.AddBody(.(5.0f, 0.0f), 1.0f, false, 0.0f);
		wheel.SetCircleShape(0.3f, 0.0f, 0.5f);
		world.SetAngularVelocity(wheel.id, 3.0f);
		world.AddRatchetJoint(wheel.id, 0.15f, 0.0f);

		Rigidbody genericRail = world.AddBody(.(8.0f, 0.0f), 1.0f, true, 0.0f);
		genericRail.SetBoxShape(0.1f, 0.1f, 0.0f, 0.5f);
		Rigidbody carriage = world.AddBody(.(9.0f, 0.0f), 1.0f, false, 1.0f);
		carriage.SetCircleShape(0.2f, 0.0f, 0.5f);
		world.SetVelocity(carriage.id, .(1.5f, 0.0f));
		world.AddGenericJoint(genericRail.id, carriage.id, carriage.position,
			GenericAxis.FreeAxis(), GenericAxis.LockedAxis(), GenericAxis.LockedAxis());

		Rigidbody faller = world.AddBody(.(12.0f, 2.0f), 1.0f, false, 1.0f);
		faller.SetCircleShape(0.2f, 0.3f, 0.6f);
	}

	// The first two checks use an extension property so the breaking scene code
	// stays in one place; PhysicsWorld has no stored handle for these test joints.
	private static JointId AddInstantBreakPair(PhysicsWorld world, float x)
	{
		Rigidbody anchor = world.AddBody(.(x, 5.0f), 1.0f, true, 0.0f);
		anchor.SetBoxShape(0.1f, 0.1f, 0.0f, 0.5f);
		Rigidbody body = world.AddBody(.(x, 4.0f), 1.0f, false, 1.0f);
		body.SetCircleShape(0.2f, 0.0f, 0.5f);

		DistanceJointDef def = DistanceJointDef.Hard(anchor.id, body.id, .Zero, .Zero, 1.0f);
		def.breakable = true;
		def.breakForce = 0.0f;
		def.breakTorque = float.MaxValue;
		return world.AddDistanceJoint(def);
	}

	// Static anchor plus a hanging body on a rigid distance joint. Gravity loads
	// the joint every tick; the optional breakable configuration uses breakForce.
	private static JointId BuildBreakingDistanceScene(PhysicsWorld world, bool breakable, float threshold)
	{
		world.useWorldBounds = false;

		Rigidbody anchor = world.AddBody(.Zero, 1.0f, true, 0.0f);
		anchor.SetBoxShape(0.1f, 0.1f, 0.0f, 0.5f);
		Rigidbody body = world.AddBody(.(1.0f, 0.0f), 1.0f, false, 1.0f);
		body.SetCircleShape(0.2f, 0.0f, 0.5f);

		DistanceJointDef def = DistanceJointDef.Hard(anchor.id, body.id, .Zero, .Zero, 1.0f);
		def.breakable = breakable;
		def.breakForce = threshold;
		def.breakTorque = float.MaxValue;
		return world.AddDistanceJoint(def);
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
