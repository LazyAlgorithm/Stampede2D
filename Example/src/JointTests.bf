using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Collision;
using Stampede2D.Colliders;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Example;

// Headless checks for the P6a joint framework and the Distance / Rope / Spring
// joint. Run with `Example --test-joint-distance`; no window is created.
//
// Covers the hard length hold, rope slack-to-taut behavior, min/max clamping,
// spring frequency and damping, world anchors, collideConnected broadphase
// suppression, jointed-pair island sleep + wake propagation, queued joint
// commands and breakable joints, plus snapshot/state-hash round-trips and
// 0-vs-4-worker hash parity on a jointed scene.
public static class JointDistanceTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestHardLengthHold();
		TestRopeSlackToTaut();
		TestMinMaxClamp();
		TestSpringFrequencyAndDamping();
		TestWorldAnchor();
		TestCollideConnectedSuppression();
		TestSleepingJointedPair();
		TestQueuedCommandsAndBreakable();
		TestSnapshotRoundTrip();
		TestWorkerParity();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// A body hanging from a fixed world anchor keeps exactly the configured
	// length under gravity.
	private static void TestHardLengthHold()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		nVector2 anchor = .(0.0f, 10.0f);
		Rigidbody body = world.AddBody(.(0.0f, 8.0f), 1.0f);
		body.SetCircleShape(0.2f, 0.0f, 0.5f);

		JointId joint = world.AddDistanceJoint(body.id, anchor, 2.0f);
		Check(joint.IsValid, "hard distance joint creates a valid JointId");
		Check(world.IsJointValid(joint), "the new joint is valid in storage");
		Check(world.GetJointCount() == 1, "active joint count is one");

		float maxError = 0.0f;
		float maxReaction = 0.0f;
		for (int tick = 0; tick < 300; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			float length;
			world.TryGetJointLength(joint, out length);
			maxError = Math.Max(maxError, Math.Abs(length - 2.0f));

			float force;
			float torque;
			world.TryGetJointReaction(joint, out force, out torque);
			maxReaction = Math.Max(maxReaction, force);
		}

		Check(maxError < 0.02f, scope $"hard joint holds its length under gravity (max error {maxError})");
		Check(maxReaction > 1.0f, scope $"the grounded joint carries the body reaction force ({maxReaction} N)");
		Check(body.position.y < 8.1f && body.position.y > 7.7f,
			scope $"body hangs below the anchor (y {body.position.y})");
	}

	// A rope is slack at first and only pulls once its length reaches maxLength.
	private static void TestRopeSlackToTaut()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		nVector2 anchor = .(0.0f, 10.0f);
		Rigidbody body = world.AddBody(.(0.0f, 9.0f), 1.0f);
		body.SetCircleShape(0.2f, 0.0f, 0.5f);

		DistanceJointDef def = DistanceJointDef.Default();
		def.bodyA = body.id;
		def.bodyB = BodyId.Invalid;
		def.localAnchorA = .Zero;
		def.worldAnchorB = anchor;
		def.minLength = 0.0f;
		def.maxLength = 3.0f;
		def.restLength = 3.0f;
		def.hasLengthBounds = true;
		JointId joint = world.AddDistanceJoint(def);
		Check(joint.IsValid, "rope joint creates a valid JointId");

		float maxLengthSeen = 0.0f;
		float slackLength = 0.0f;
		for (int tick = 0; tick < 600; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			float length;
			world.TryGetJointLength(joint, out length);
			maxLengthSeen = Math.Max(maxLengthSeen, length);
			if (tick == 5)
				slackLength = length;
		}

		float finalLength;
		world.TryGetJointLength(joint, out finalLength);
		Check(slackLength < 2.0f, scope $"rope starts slack (length {slackLength} at tick 5)");
		Check(maxLengthSeen < 3.15f, scope $"rope never stretches past maxLength (max {maxLengthSeen})");
		Check(Math.Abs(finalLength - 3.0f) < 0.05f,
			scope $"rope settles taut at maxLength (final {finalLength})");
	}

	// Below minLength the joint pushes, above maxLength it pulls, and within the
	// interval it does nothing at all.
	private static void TestMinMaxClamp()
	{
		// Lower bound only: the body starts 0.5 m from the anchor and is pushed
		// out to at least 1 m.
		{
			PhysicsWorld world = scope .(0);
			world.useWorldBounds = false;

			nVector2 anchor = .(0.0f, 10.0f);
			Rigidbody body = world.AddBody(.(0.0f, 10.5f), 1.0f, false, 0.0f);
			body.SetCircleShape(0.2f, 0.0f, 0.5f);

			DistanceJointDef def = DistanceJointDef.Default();
			def.bodyA = body.id;
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = anchor;
			def.minLength = 1.0f;
			def.maxLength = 100.0f;
			def.restLength = 1.0f;
			def.hasLengthBounds = true;
			JointId joint = world.AddDistanceJoint(def);

			for (int tick = 0; tick < 120; tick++)
				world.Step(PhysicsSettings.DeltaTime);

			float finalLength;
			world.TryGetJointLength(joint, out finalLength);
			Check(finalLength > 0.95f,
				scope $"minLength pushes a too-short joint apart (final length {finalLength})");
		}

		// Upper bound only: the body starts 1 m too far and is pulled in to 3 m.
		{
			PhysicsWorld world = scope .(0);
			world.useWorldBounds = false;

			nVector2 anchor = .(0.0f, 10.0f);
			Rigidbody body = world.AddBody(.(0.0f, 6.0f), 1.0f, false, 0.0f);
			body.SetCircleShape(0.2f, 0.0f, 0.5f);

			DistanceJointDef def = DistanceJointDef.Default();
			def.bodyA = body.id;
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = anchor;
			def.minLength = 0.0f;
			def.maxLength = 3.0f;
			def.restLength = 3.0f;
			def.hasLengthBounds = true;
			JointId joint = world.AddDistanceJoint(def);

			for (int tick = 0; tick < 180; tick++)
				world.Step(PhysicsSettings.DeltaTime);

			float length;
			world.TryGetJointLength(joint, out length);
			Check(Math.Abs(length - 3.0f) < 0.02f, scope $"maxLength pulls an over-long joint back (length {length})");
		}
	}

	// A soft spring oscillates near its analytic frequency and its damping ratio
	// removes energy over time.
	private static void TestSpringFrequencyAndDamping()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		nVector2 anchor = .(0.0f, 0.0f);
		Rigidbody body = world.AddBody(.(0.0f, -1.5f), 1.0f, false, 0.0f);
		body.SetCircleShape(0.2f, 0.0f, 0.5f);

		JointId joint = world.AddSpringJoint(body.id, anchor, 1.0f, 2.0f, 0.15f);
		Check(joint.IsValid, "spring joint creates a valid JointId");

		const int tickCount = 600;
		float initialAmplitude = 0.5f;
		float lastAmplitude = 0.0f;
		int crossingCount = 0;
		float crossingSum = 0.0f;
		int previousCrossing = -1;
		bool previousPositive = true;
		int previousTick = 0;
		float previousOffset = -body.position.y - 1.0f;

		for (int tick = 1; tick < tickCount; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);

			float offset = -body.position.y - 1.0f;
			bool positive = offset > 0.0f;
			if (tick > 1 && positive != previousPositive)
			{
				if (previousCrossing >= 0)
				{
					crossingSum += (float)(previousTick - previousCrossing);
					crossingCount++;
				}
				previousCrossing = previousTick;
			}
			previousPositive = positive;
			previousTick = tick;
			previousOffset = offset;

			if (tick >= tickCount - 120)
				lastAmplitude = Math.Max(lastAmplitude, Math.Abs(offset));
		}

		Check(crossingCount >= 5, scope $"spring oscillates (observed {crossingCount} half-period intervals)");
		if (crossingCount > 0)
		{
			float halfPeriodTicks = crossingSum / (float)crossingCount;
			float periodSeconds = halfPeriodTicks * 2.0f * PhysicsSettings.DeltaTime;
			Check(periodSeconds > 0.35f && periodSeconds < 0.7f,
				scope $"spring period matches its 2 Hz frequency (measured {periodSeconds} s)");
		}

		Check(lastAmplitude < initialAmplitude * 0.2f,
			scope $"spring damping decays the oscillation (final amplitude {lastAmplitude})");
		Check(previousOffset.IsNaN == false, "spring state stays finite");
	}

	// The world anchor is truly fixed: its anchor point never moves with the
	// body, and the joint holds the body at the configured length.
	private static void TestWorldAnchor()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		nVector2 anchor = .(3.0f, 12.0f);
		Rigidbody body = world.AddBody(.(3.5f, 9.0f), 1.0f);
		body.SetCircleShape(0.25f, 0.0f, 0.5f);

		float restLength = (anchor - body.position).Length;
		JointId joint = world.AddDistanceJoint(body.id, anchor);
		Check(joint.IsValid, "world-anchored distance joint creates a valid JointId");

		nVector2 bodyAnchor;
		nVector2 fixedAnchor;
		bool hasAnchors = world.TryGetJointWorldAnchors(joint, out bodyAnchor, out fixedAnchor);
		Check(hasAnchors, "joint world anchors are readable");
		Check((fixedAnchor - anchor).Length < 0.0001f, "world anchor starts at the requested point");

		float maxAnchorDrift = 0.0f;
		float maxLengthError = 0.0f;
		for (int tick = 0; tick < 240; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			world.TryGetJointWorldAnchors(joint, out bodyAnchor, out fixedAnchor);
			maxAnchorDrift = Math.Max(maxAnchorDrift, (fixedAnchor - anchor).Length);

			float length;
			world.TryGetJointLength(joint, out length);
			maxLengthError = Math.Max(maxLengthError, Math.Abs(length - restLength));
		}

		Check(maxAnchorDrift < 0.0001f, scope $"world anchor never moves (max drift {maxAnchorDrift})");
		Check(maxLengthError < 0.03f, scope $"body stays at the anchor distance (max error {maxLengthError})");
	}

	// collideConnected == false drops the pair from the broadphase, so two
	// overlapping jointed bodies never generate contacts.
	private static void TestCollideConnectedSuppression()
	{
		{
			PhysicsWorld world = scope .(0);
			world.useWorldBounds = false;

			Rigidbody bodyA = world.AddBody(.(-0.2f, 0.0f), 1.0f, false, 0.0f);
			bodyA.SetCircleShape(0.5f, 0.2f, 0.5f);
			Rigidbody bodyB = world.AddBody(.(0.2f, 0.0f), 1.0f, false, 0.0f);
			bodyB.SetCircleShape(0.5f, 0.2f, 0.5f);

			DistanceJointDef def = DistanceJointDef.Default();
			def.bodyA = bodyA.id;
			def.bodyB = bodyB.id;
			def.localAnchorA = .Zero;
			def.localAnchorB = .Zero;
			def.restLength = 0.4f;
			def.collideConnected = false;
			JointId joint = world.AddDistanceJoint(def);
			Check(joint.IsValid, "collideConnected=false joint is created");

			List<uint64> pairs = scope .();
			world.ComputeBroadphasePairs(pairs);
			uint64 key = BroadphaseSAP.MakePairKey((int)bodyA.id.index, (int)bodyB.id.index);
			bool found = false;
			for (int i = 0; i < pairs.Count; i++)
			{
				if (pairs[i] == key)
					found = true;
			}
			Check(!found, "broadphase drops the collideConnected=false pair");

			int contactEvents = 0;
			for (int tick = 0; tick < 20; tick++)
			{
				world.Step(PhysicsSettings.DeltaTime);
				contactEvents += world.GetContactEventCount();
			}
			Check(contactEvents == 0, scope $"overlapping jointed bodies report no contacts ({contactEvents} events)");

			float length;
			world.TryGetJointLength(joint, out length);
			Check(Math.Abs(length - 0.4f) < 0.02f, scope $"the joint keeps the overlapping pair at its length ({length})");
		}

		{
			PhysicsWorld world = scope .(0);
			world.useWorldBounds = false;

			Rigidbody bodyA = world.AddBody(.(-0.2f, 0.0f), 1.0f, false, 0.0f);
			bodyA.SetCircleShape(0.5f, 0.2f, 0.5f);
			Rigidbody bodyB = world.AddBody(.(0.2f, 0.0f), 1.0f, false, 0.0f);
			bodyB.SetCircleShape(0.5f, 0.2f, 0.5f);

			DistanceJointDef def = DistanceJointDef.Default();
			def.bodyA = bodyA.id;
			def.bodyB = bodyB.id;
			def.localAnchorA = .Zero;
			def.localAnchorB = .Zero;
			def.restLength = 0.4f;
			def.collideConnected = true;
			JointId joint = world.AddDistanceJoint(def);
			Check(joint.IsValid, "collideConnected=true joint is created");

			int contactEvents = 0;
			for (int tick = 0; tick < 20; tick++)
			{
				world.Step(PhysicsSettings.DeltaTime);
				contactEvents += world.GetContactEventCount();
			}
			Check(contactEvents > 0, scope $"collideConnected=true still reports contacts ({contactEvents} events)");
		}
	}

	// A jointed pair resting on a floor sleeps as one island and wakes together.
	private static void TestSleepingJointedPair()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.Zero, 1.0f, true, 0.0f);
		floor.SetBoxShape(12.0f, 0.5f, 0.0f, 0.6f);

		Rigidbody left = world.AddBody(.(-0.35f, 0.75f), 1.0f);
		left.SetBoxShape(0.5f, 0.5f, 0.0f, 0.7f);
		Rigidbody right = world.AddBody(.(0.35f, 0.75f), 1.0f);
		right.SetBoxShape(0.5f, 0.5f, 0.0f, 0.7f);

		JointId joint = world.AddDistanceJoint(left.id, right.id, left.position, right.position, 0.7f, false);
		Check(joint.IsValid, "jointed sleeping pair is created");

		for (int tick = 0; tick < 600; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		Check(world.IsBodySleeping(left.id), "left body of the jointed pair sleeps");
		Check(world.IsBodySleeping(right.id), "right body of the jointed pair sleeps");

		nVector2 leftBefore = left.position;
		nVector2 rightBefore = right.position;
		float lengthBefore;
		world.TryGetJointLength(joint, out lengthBefore);

		for (int tick = 0; tick < 120; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		Check((left.position - leftBefore).Length < 0.0001f, "sleeping left body stays put");
		Check((right.position - rightBefore).Length < 0.0001f, "sleeping right body stays put");
		float lengthAfter;
		world.TryGetJointLength(joint, out lengthAfter);
		Check(Math.Abs(lengthAfter - lengthBefore) < 0.0001f, "sleeping jointed pair stays together");

		// Waking one end must propagate across the joint edge.
		world.ApplyImpulse(left.id, .(0.5f, 1.0f));
		world.Step(PhysicsSettings.DeltaTime);
		Check(!world.IsBodySleeping(left.id), "impulse wakes the left body");
		Check(!world.IsBodySleeping(right.id), "wake propagates across the joint to the right body");
	}

	// Queued pre-assigned CreateJoint, enable toggling, and breakable joints.
	private static void TestQueuedCommandsAndBreakable()
	{
		{
			PhysicsWorld world = scope .(0);
			world.useWorldBounds = false;

			nVector2 anchor = .(0.0f, 10.0f);
			Rigidbody body = world.AddBody(.(0.0f, 8.0f), 1.0f);
			body.SetCircleShape(0.2f, 0.0f, 0.5f);

			DistanceJointDef def = DistanceJointDef.Default();
			def.bodyA = body.id;
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = anchor;
			def.restLength = 2.0f;

			JointId reserved = world.ReserveJointSlot();
			Check(!world.IsJointValid(reserved), "pre-assigned joint waits for its target tick");
			world.QueueCommand(PhysicsCommand.CreateJoint(def, reserved, world.TickCount, 1));
			world.Step(PhysicsSettings.DeltaTime);
			Check(world.IsJointValid(reserved), "queued CreateJoint applies at its target tick");

			// Disable: the body starts falling.
			world.SetJointEnabled(reserved, false);
			world.SetVelocity(body.id, .(0.0f, -4.0f));
			for (int tick = 0; tick < 20; tick++)
				world.Step(PhysicsSettings.DeltaTime);

			float disabledLength;
			world.TryGetJointLength(reserved, out disabledLength);
			Check(disabledLength > 2.5f, scope $"disabled joint stops holding the body ({disabledLength})");

			// Re-enable and let the joint pull the body back.
			world.SetJointEnabled(reserved, true);
			for (int tick = 0; tick < 240; tick++)
				world.Step(PhysicsSettings.DeltaTime);

			float enabledLength;
			world.TryGetJointLength(reserved, out enabledLength);
			Check(Math.Abs(enabledLength - 2.0f) < 0.05f,
				scope $"re-enabled joint regains its length ({enabledLength})");

			world.DestroyJoint(reserved);
			world.Step(PhysicsSettings.DeltaTime);
			Check(!world.IsJointValid(reserved), "queued DestroyJoint removes the joint");
		}

		{
			PhysicsWorld world = scope .(0);
			world.useWorldBounds = false;

			nVector2 anchor = .(0.0f, 10.0f);
			Rigidbody body = world.AddBody(.(0.0f, 8.0f), 1.0f);
			body.SetCircleShape(0.2f, 0.0f, 0.5f);

			DistanceJointDef def = DistanceJointDef.Default();
			def.bodyA = body.id;
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = anchor;
			def.restLength = 2.0f;
			def.breakable = true;
			def.breakForce = 5.0f;
			def.breakTorque = float.MaxValue;
			JointId joint = world.AddDistanceJoint(def);

			bool sawBreak = false;
			for (int tick = 0; tick < 10; tick++)
			{
				world.Step(PhysicsSettings.DeltaTime);
				if (world.GetJointBreakEventCount() > 0)
					sawBreak = true;
			}

			Check(sawBreak, "a breakable joint reports a JointBreakEvent under load");
			Check(!world.IsJointValid(joint), "the broken joint is destroyed on the following tick");
			Check(world.GetJointCount() == 0, "no active joints remain after the break");
		}
	}

	// Snapshot -> run -> restore -> resimulate reproduces the uninterrupted joint
	// state bit for bit (including accumulated joint impulses).
	private static void TestSnapshotRoundTrip()
	{
		const int tickCount = 60;

		PhysicsWorld reference = scope .(4);
		BuildJointScene(reference);
		for (int tick = 0; tick < tickCount * 3; tick++)
			reference.Step(PhysicsSettings.DeltaTime);

		PhysicsWorld tested = scope .(4);
		BuildJointScene(tested);
		for (int tick = 0; tick < tickCount; tick++)
			tested.Step(PhysicsSettings.DeltaTime);
		tested.SaveSnapshot();
		for (int tick = 0; tick < tickCount; tick++)
			tested.Step(PhysicsSettings.DeltaTime);
		bool restored = tested.RestoreSnapshot();
		Check(restored, "jointed snapshot restores successfully");
		for (int tick = 0; tick < tickCount * 2; tick++)
			tested.Step(PhysicsSettings.DeltaTime);

		Check(tested.TickCount == reference.TickCount,
			scope $"tick count round-trips ({tested.TickCount} vs {reference.TickCount})");
		Check(tested.ComputeStateHash() == reference.ComputeStateHash(),
			"restored jointed world resimulates to the uninterrupted state hash");
	}

	// workerCount 0 and workerCount 4 must produce the same hash on every tick
	// when joints contribute rows to the colored solver.
	private static void TestWorkerParity()
	{
		const int tickCount = 300;

		PhysicsWorld single = scope .(0);
		PhysicsWorld quad = scope .(4);
		BuildJointScene(single);
		BuildJointScene(quad);

		bool identical = true;
		int firstDivergence = -1;
		for (int tick = 0; tick < tickCount; tick++)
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

		Check(identical, scope $"0-vs-4 worker joint hash parity for {tickCount} ticks (first divergence {firstDivergence})");
		Check(single.GetJointCount() == quad.GetJointCount(), "both worker modes keep the same joint count");
		Check(single.GetConstraintColorCount() >= 1, "the joint solver contributes colored constraint blocks");
	}

	// Deterministic jointed scene shared by the snapshot and parity checks: a
	// three-link hanging chain, a soft spring, and a jointed pair on a floor.
	private static void BuildJointScene(PhysicsWorld world)
	{
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.Zero, 1.0f, true, 0.0f);
		floor.SetBoxShape(20.0f, 0.5f, 0.0f, 0.7f);

		nVector2 anchor = .(0.0f, 7.0f);
		Rigidbody previous = world.AddBody(.(0.0f, 6.0f), 1.0f);
		previous.SetCircleShape(0.25f, 0.1f, 0.5f);
		world.AddDistanceJoint(previous.id, anchor, 1.0f);

		for (int link = 0; link < 2; link++)
		{
			Rigidbody current = world.AddBody(.(0.0f, 5.0f - (float)link), 1.0f);
			current.SetBoxShape(0.3f, 0.3f, 0.1f, 0.5f);
			world.AddDistanceJoint(previous.id, current.id, previous.position, current.position, 1.0f, false);
			previous = current;
		}

		Rigidbody springBody = world.AddBody(.(2.5f, 5.0f), 1.0f);
		springBody.SetCircleShape(0.25f, 0.1f, 0.5f);
		world.AddSpringJoint(springBody.id, .(2.5f, 7.0f), 2.0f, 2.0f, 0.3f);

		Rigidbody pairA = world.AddBody(.(5.0f, 0.8f), 1.0f);
		pairA.SetBoxShape(0.35f, 0.35f, 0.1f, 0.6f);
		Rigidbody pairB = world.AddBody(.(5.6f, 0.8f), 1.0f);
		pairB.SetBoxShape(0.35f, 0.35f, 0.1f, 0.6f);
		world.AddDistanceJoint(pairA.id, pairB.id, pairA.position, pairB.position, 0.6f, false);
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
