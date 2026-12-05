using System;
using System.Collections;
using System.Diagnostics;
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

		Vector2D anchor = .(0.0f, 10.0f);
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

		Vector2D anchor = .(0.0f, 10.0f);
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

			Vector2D anchor = .(0.0f, 10.0f);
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

			Vector2D anchor = .(0.0f, 10.0f);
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

		Vector2D anchor = .(0.0f, 0.0f);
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

		Vector2D anchor = .(3.0f, 12.0f);
		Rigidbody body = world.AddBody(.(3.5f, 9.0f), 1.0f);
		body.SetCircleShape(0.25f, 0.0f, 0.5f);

		float restLength = (anchor - body.position).Length;
		JointId joint = world.AddDistanceJoint(body.id, anchor);
		Check(joint.IsValid, "world-anchored distance joint creates a valid JointId");

		Vector2D bodyAnchor;
		Vector2D fixedAnchor;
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
			uint64 key = BroadphaseTree.MakePairKey((int)bodyA.id.index, (int)bodyB.id.index);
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

		Vector2D leftBefore = left.position;
		Vector2D rightBefore = right.position;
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

			Vector2D anchor = .(0.0f, 10.0f);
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

			Vector2D anchor = .(0.0f, 10.0f);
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

		Vector2D anchor = .(0.0f, 7.0f);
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

// Headless P8b joint stress, rollback, sleep-island and allocation verification
// for the whole joint stack. Run with `Example --test-joint-stress`; it also runs
// as part of `Example --test-all`; no window is created.
//
//   1. A 300-joint suspension bridge and a 512-body revolute ragdoll scene run
//      for 1,800 ticks without NaN or explosion, keep every joint anchor inside
//      tolerance and sleep as islands. The bridge reaches the same final hash
//      across three independent builds and runs.
//   2. workerCount 0 and workerCount 4 hash identically on every tick while
//      limits, motors, springs and breaking joints are active.
//   3. PhysicsSnapshot save -> 240 ticks -> restore -> resimulate reproduces the
//      final hash, the break tick and the break state bit for bit.
//   4. Breakable joints break on the same ticks and reach the same final hash
//      under single-thread, multi-thread and shuffled command arrival.
//   5. A joint-heavy scene keeps GetReusableBufferCapacity() (joint rows,
//      blocks, pools and events) exactly constant over 600 ticks.
//   6. A timing table reports every section so Debug and Release builds can be
//      compared.
public static class JointStressTests
{
	private const int BridgePlankCount = 150;
	private const int BridgeJointCount = 300;
	private const int RagdollCount = 128;
	private const int RagdollBodyCount = 512;
	private const int RagdollJointCount = 384;
	private const int StressTicks = 1800;
	private const int SampleInterval = 30;
	private const int ParityTicks = 600;
	private const int SnapshotSaveTick = 10;
	private const int SnapshotTicks = 240;
	private const int BreakDeterminismTicks = 120;
	private const int AllocationWarmupTicks = 600;
	private const int AllocationTicks = 600;
	private const float JointTolerance = 0.05f;

	private static int checks;
	private static int failures;

	private static double bridgeMs;
	private static double bridgeRepeatMs;
	private static double ragdollMs;
	private static double parityMs;
	private static double snapshotMs;
	private static double breakDeterminismMs;
	private static double allocationMs;

	public static int Run()
	{
		checks = 0;
		failures = 0;
		bridgeMs = 0.0;
		bridgeRepeatMs = 0.0;
		ragdollMs = 0.0;
		parityMs = 0.0;
		snapshotMs = 0.0;
		breakDeterminismMs = 0.0;
		allocationMs = 0.0;

		TestBridgeStressAndRepeatability();
		TestRagdollStress();
		TestJointedWorkerParity();
		TestJointedSnapshotRollback();
		TestBreakableDeterminism();
		TestJointAllocationFree();
		PrintTimingTable();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// -------------------------------------------------------------------------
	// 1. 300-joint suspension bridge and 512-body ragdoll stress
	// -------------------------------------------------------------------------

	private static void TestBridgeStressAndRepeatability()
	{
		uint64 firstHash = RunBridgeOnce(true);

		Stopwatch timer = scope .();
		timer.Start();
		uint64 secondHash = RunBridgeOnce(false);
		uint64 thirdHash = RunBridgeOnce(false);
		timer.Stop();
		bridgeRepeatMs = timer.Elapsed.TotalMilliseconds;

		Console.WriteLine(scope $"bridge: {BridgePlankCount} planks, {BridgeJointCount} joints, {StressTicks} ticks, final hash {firstHash} / {secondHash} / {thirdHash}");
		Check(firstHash != 0, "the bridge final hash is non-zero");
		Check(firstHash == secondHash && secondHash == thirdHash,
			scope $"the 300-joint bridge reaches the same final hash across three runs ({firstHash} / {secondHash} / {thirdHash})");
	}

	private static uint64 RunBridgeOnce(bool recordChecks)
	{
		PhysicsWorld world = scope .(0);
		List<Rigidbody> planks = scope .();
		List<JointId> hinges = scope .();
		List<JointId> cables = scope .();
		BuildSuspensionBridge(world, planks, hinges, cables);

		if (recordChecks)
		{
			Check(planks.Count == BridgePlankCount,
				scope $"the suspension bridge has {BridgePlankCount} planks ({planks.Count})");
			Check(world.GetJointCount() == BridgeJointCount,
				scope $"the suspension bridge has {BridgeJointCount} joints ({world.GetJointCount()})");
			Check(cables.Count + hinges.Count == BridgeJointCount,
				scope $"bridge joint lists cover every joint ({cables.Count} cables + {hinges.Count} hinges)");
		}

		bool finite = true;
		bool inBounds = true;
		float maxHingeGap = 0.0f;
		float maxCableError = 0.0f;

		Stopwatch timer = scope .();
		timer.Start();
		for (int tick = 0; tick < StressTicks; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			if ((tick % SampleInterval) != 0)
				continue;

			for (int i = 0; i < planks.Count; i++)
			{
				Vector2D position = planks[i].position;
				Vector2D velocity = planks[i].velocity;
				if (position.x.IsNaN || position.y.IsNaN || velocity.x.IsNaN || velocity.y.IsNaN)
					finite = false;
				if (position.y < 0.4f || position.y > 2.6f)
					inBounds = false;
			}

			for (int i = 0; i < hinges.Count; i++)
			{
				Vector2D anchorA;
				Vector2D anchorB;
				if (world.TryGetJointWorldAnchors(hinges[i], out anchorA, out anchorB))
					maxHingeGap = Math.Max(maxHingeGap, (anchorB - anchorA).Length);
			}

			for (int i = 0; i < cables.Count; i++)
			{
				float length;
				if (world.TryGetJointLength(cables[i], out length))
					maxCableError = Math.Max(maxCableError, Math.Abs(length - 2.0f));
			}
		}
		timer.Stop();

		uint64 hash = world.ComputeStateHash();
		if (recordChecks)
		{
			bridgeMs = timer.Elapsed.TotalMilliseconds;
			int sleepingCount = world.GetSleepingBodyCount();
			int jointRows = world.GetConstraintRowCount() - world.GetSolverConstraintCount() * 2;

			Check(finite, "every bridge plank stays finite for 1,800 ticks");
			Check(inBounds, "no bridge plank leaves its deck envelope");
			Check(maxHingeGap < JointTolerance,
				scope $"bridge hinge anchors stay coincident (max gap {maxHingeGap} m)");
			Check(maxCableError < JointTolerance,
				scope $"bridge cables hold their length (max error {maxCableError} m)");
			Check(sleepingCount == BridgePlankCount,
				scope $"the jointed bridge sleeps as one island ({sleepingCount}/{BridgePlankCount} asleep)");
			Check(jointRows >= BridgeJointCount,
				scope $"the bridge keeps a row per joint in the solver ({jointRows} joint rows)");
			Check(world.GetJointCount() == BridgeJointCount, "no bridge joint breaks or disappears");
		}
		return hash;
	}

	// 150 planks linked by 149 revolute hinges, 149 world-anchored cables and two
	// world-anchored end hinges: exactly 300 joints in one sleep island.
	private static void BuildSuspensionBridge(PhysicsWorld world, List<Rigidbody> planks, List<JointId> hinges, List<JointId> cables)
	{
		world.useWorldBounds = false;

		const float spacing = 0.5f;
		const float deckY = 1.0f;
		const float cableHeight = 2.0f;
		float startX = -0.5f * spacing * (float)(BridgePlankCount - 1);

		planks.Clear();
		hinges.Clear();
		cables.Clear();

		for (int index = 0; index < BridgePlankCount; index++)
		{
			float x = startX + spacing * (float)index;
			Rigidbody plank = world.AddBody(.(x, deckY), 1.0f);
			plank.SetBoxShape(spacing * 0.9f, 0.1f, 0.05f, 0.8f);
			plank.linearDamping = 1.0f;
			plank.angularDamping = 1.0f;
			planks.Add(plank);
		}

		for (int index = 1; index < BridgePlankCount; index++)
		{
			float hingeX = startX + spacing * (float)index - spacing * 0.5f;
			hinges.Add(world.AddRevoluteJoint(planks[index - 1].id, planks[index].id, .(hingeX, deckY)));
		}

		for (int index = 0; index < BridgePlankCount - 1; index++)
		{
			float x = startX + spacing * (float)index;
			cables.Add(world.AddDistanceJoint(planks[index].id, .(x, deckY + cableHeight), cableHeight));
		}

		hinges.Add(world.AddRevoluteJoint(planks[0].id, .(startX, deckY)));
		float lastX = startX + spacing * (float)(BridgePlankCount - 1);
		hinges.Add(world.AddRevoluteJoint(planks[BridgePlankCount - 1].id, .(lastX, deckY)));
	}

	private static void TestRagdollStress()
	{
		PhysicsWorld world = scope .(0);
		List<Rigidbody> bodies = scope .();
		List<JointId> joints = scope .();
		List<Vector2D> starts = scope .();
		BuildRagdollScene(world, bodies, joints, starts);

		Check(bodies.Count == RagdollBodyCount,
			scope $"the ragdoll scene has {RagdollBodyCount} dynamic bodies ({bodies.Count})");
		Check(world.GetJointCount() == RagdollJointCount,
			scope $"the ragdoll scene has {RagdollJointCount} revolute joints ({world.GetJointCount()})");

		bool finite = true;
		bool bounded = true;
		float maxHingeGap = 0.0f;
		float maxSpeed = 0.0f;

		Stopwatch timer = scope .();
		timer.Start();
		for (int tick = 0; tick < StressTicks; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			if ((tick % SampleInterval) != 0)
				continue;

			for (int i = 0; i < bodies.Count; i++)
			{
				Vector2D position = bodies[i].position;
				Vector2D velocity = bodies[i].velocity;
				float angularVelocity = bodies[i].angularVelocity;
				if (position.x.IsNaN || position.y.IsNaN || velocity.x.IsNaN || velocity.y.IsNaN || angularVelocity.IsNaN)
					finite = false;
				maxSpeed = Math.Max(maxSpeed, velocity.Length);
				if (position.y < -0.3f || position.y > 3.5f)
					bounded = false;
				if ((position - starts[i]).Length > 3.0f)
					bounded = false;
			}

			for (int i = 0; i < joints.Count; i++)
			{
				Vector2D anchorA;
				Vector2D anchorB;
				if (world.TryGetJointWorldAnchors(joints[i], out anchorA, out anchorB))
					maxHingeGap = Math.Max(maxHingeGap, (anchorB - anchorA).Length);
			}
		}
		timer.Stop();
		ragdollMs = timer.Elapsed.TotalMilliseconds;

		int sleepingCount = world.GetSleepingBodyCount();
		int jointRows = world.GetConstraintRowCount() - world.GetSolverConstraintCount() * 2;
		Console.WriteLine(scope $"ragdoll: {sleepingCount}/{RagdollBodyCount} asleep, peak sampled speed {maxSpeed}, max hinge gap {maxHingeGap}");

		Check(finite, "every ragdoll body stays finite for 1,800 ticks");
		Check(bounded, "no ragdoll body explodes out of its spawn envelope");
		Check(maxSpeed < 25.0f, scope $"ragdoll velocities never explode (peak {maxSpeed} m/s)");
		Check(maxHingeGap < JointTolerance,
			scope $"ragdoll hinge anchors stay coincident (max gap {maxHingeGap} m)");
		Check(sleepingCount >= RagdollBodyCount / 2,
			scope $"the jointed ragdoll islands settle and sleep ({sleepingCount}/{RagdollBodyCount} asleep)");
		Check(jointRows >= RagdollJointCount,
			scope $"the ragdoll solver keeps a row per joint ({jointRows} joint rows)");
		Check(world.GetJointCount() == RagdollJointCount, "no ragdoll joint disappears");
	}

	// 128 four-body ragdolls (torso, head and two arms) spaced far enough apart
	// that each revolute-connected group settles as its own island.
	private static void BuildRagdollScene(PhysicsWorld world, List<Rigidbody> bodies, List<JointId> joints, List<Vector2D> starts)
	{
		world.useWorldBounds = false;

		float floorWidth = 2.4f * (float)RagdollCount + 8.0f;
		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), 1.0f, true, 0.0f);
		floor.SetBoxShape(floorWidth, 1.0f, 0.2f, 0.8f);

		bodies.Clear();
		joints.Clear();
		starts.Clear();
		float startX = -0.5f * 2.4f * (float)(RagdollCount - 1);

		for (int index = 0; index < RagdollCount; index++)
		{
			float x = startX + 2.4f * (float)index;
			float baseY = 1.4f;

			Rigidbody torso = world.AddBody(.(x, baseY), 2.0f);
			torso.SetBoxShape(0.34f, 0.5f, 0.1f, 0.7f);
			Rigidbody head = world.AddBody(.(x, baseY + 0.45f), 0.6f);
			head.SetCircleShape(0.16f, 0.05f, 0.7f);
			Rigidbody leftArm = world.AddBody(.(x - 0.28f, baseY + 0.05f), 0.5f);
			leftArm.SetBoxShape(0.12f, 0.42f, 0.1f, 0.7f);
			Rigidbody rightArm = world.AddBody(.(x + 0.28f, baseY + 0.05f), 0.5f);
			rightArm.SetBoxShape(0.12f, 0.42f, 0.1f, 0.7f);

			torso.linearDamping = 0.4f;
			torso.angularDamping = 0.4f;
			head.linearDamping = 0.4f;
			head.angularDamping = 0.4f;
			leftArm.linearDamping = 0.4f;
			leftArm.angularDamping = 0.4f;
			rightArm.linearDamping = 0.4f;
			rightArm.angularDamping = 0.4f;

			joints.Add(world.AddRevoluteJoint(torso.id, head.id, .(x, baseY + 0.24f)));
			joints.Add(world.AddRevoluteJoint(torso.id, leftArm.id, .(x - 0.2f, baseY + 0.18f)));
			joints.Add(world.AddRevoluteJoint(torso.id, rightArm.id, .(x + 0.2f, baseY + 0.18f)));

			bodies.Add(torso);
			bodies.Add(head);
			bodies.Add(leftArm);
			bodies.Add(rightArm);
			starts.Add(torso.position);
			starts.Add(head.position);
			starts.Add(leftArm.position);
			starts.Add(rightArm.position);
		}
	}

	// -------------------------------------------------------------------------
	// 2. workerCount 0 vs 4 parity with joints, limits, motors, springs, breaks
	// -------------------------------------------------------------------------

	private static void TestJointedWorkerParity()
	{
		PhysicsWorld single = scope .(0);
		PhysicsWorld quad = scope .(4);
		List<JointId> singleJoints = scope .();
		List<JointId> quadJoints = scope .();
		List<JointId> singleBreakables = scope .();
		List<JointId> quadBreakables = scope .();
		BuildMixedJointScene(single, singleJoints, singleBreakables);
		BuildMixedJointScene(quad, quadJoints, quadBreakables);

		Check(singleJoints.Count == quadJoints.Count && singleBreakables.Count == 3,
			"the mixed joint scene builds three breakable joints in both worker modes");
		Check(single.ComputeStateHash() == quad.ComputeStateHash(),
			"the jointed parity scenes start with the same hash");

		int mismatches = 0;
		int firstMismatchTick = -1;
		int singleBreakTick = -1;
		int quadBreakTick = -1;
		int peakJointRows = 0;
		int peakColorCount = 0;
		int coloringChecks = 0;
		int coloringFailures = 0;

		Stopwatch timer = scope .();
		timer.Start();
		for (int tick = 0; tick < ParityTicks; tick++)
		{
			single.Step(PhysicsSettings.DeltaTime);
			quad.Step(PhysicsSettings.DeltaTime);

			if (single.ComputeStateHash() != quad.ComputeStateHash())
			{
				mismatches++;
				if (firstMismatchTick < 0)
					firstMismatchTick = tick;
			}

			if (singleBreakTick < 0 && single.GetJointBreakEventCount() > 0)
				singleBreakTick = tick;
			if (quadBreakTick < 0 && quad.GetJointBreakEventCount() > 0)
				quadBreakTick = tick;

			peakJointRows = Math.Max(peakJointRows, single.GetConstraintRowCount() - single.GetSolverConstraintCount() * 2);
			peakColorCount = Math.Max(peakColorCount, single.GetConstraintColorCount());
			if ((tick % 100) == 0)
			{
				coloringChecks++;
				if (!single.ValidateConstraintColoring() || !quad.ValidateConstraintColoring())
					coloringFailures++;
			}
		}
		timer.Stop();
		parityMs = timer.Elapsed.TotalMilliseconds;

		Check(mismatches == 0,
			scope $"workerCount 0 and 4 match on every tick with limits/motors/springs/breaks ({mismatches} mismatches, first at {firstMismatchTick})");
		Check(singleBreakTick >= 0 && singleBreakTick == quadBreakTick,
			scope $"the breakable joints break on the same tick in both worker modes ({singleBreakTick} vs {quadBreakTick})");
		Check(single.GetTotalJointBreakCount() == 3 && quad.GetTotalJointBreakCount() == 3,
			scope $"all three breakable joints break ({single.GetTotalJointBreakCount()} / {quad.GetTotalJointBreakCount()})");
		Check(peakJointRows >= 8,
			scope $"the mixed scene keeps joint rows in the solver (peak {peakJointRows})");
		Check(peakColorCount >= 2,
			scope $"joint blocks force several color batches (peak {peakColorCount})");
		Check(coloringChecks > 0 && coloringFailures == 0,
			scope $"joint coloring stays valid on every sampled tick ({coloringFailures}/{coloringChecks} invalid)");
		Check(single.GetJointCount() == quad.GetJointCount(),
			scope $"both worker modes keep the same joint count ({single.GetJointCount()})");
	}

	// Joints, an active limit, an active motor, a spring, a contact pile and three
	// breakable hanging joints that all break on the first tick.
	private static void BuildMixedJointScene(PhysicsWorld world, List<JointId> joints, List<JointId> breakables)
	{
		world.useWorldBounds = false;
		joints.Clear();
		breakables.Clear();

		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), 1.0f, true, 0.0f);
		floor.SetBoxShape(40.0f, 1.0f, 0.2f, 0.7f);

		Rigidbody anchor = world.AddBody(.(-8.0f, 6.0f), 1.0f, true, 0.0f);
		anchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody linkA = world.AddBody(.(-8.0f, 5.0f), 1.0f);
		linkA.SetBoxShape(0.2f, 1.0f, 0.1f, 0.6f);
		joints.Add(world.AddRevoluteJoint(anchor.id, linkA.id, .(-8.0f, 5.5f)));

		Rigidbody linkB = world.AddBody(.(-7.4f, 4.2f), 1.0f);
		linkB.SetBoxShape(0.2f, 1.0f, 0.1f, 0.6f);
		joints.Add(AddLimitedRevolute(world, linkA, linkB, .(-7.6f, 4.7f), -0.6f, 0.6f));

		Rigidbody pivot = world.AddBody(.(0.0f, 6.0f), 1.0f, true, 0.0f);
		pivot.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody rotor = world.AddBody(.(0.0f, 5.0f), 1.0f);
		rotor.SetCircleShape(0.35f, 0.1f, 0.6f);
		joints.Add(AddMotorRevolute(world, pivot, rotor, .(0.0f, 5.0f), 3.0f, 8.0f));

		Rigidbody springBody = world.AddBody(.(4.0f, 4.0f), 1.0f);
		springBody.SetCircleShape(0.25f, 0.1f, 0.5f);
		joints.Add(world.AddSpringJoint(springBody.id, .(4.0f, 6.0f), 2.0f, 2.0f, 0.25f));

		Rigidbody chainA = world.AddBody(.(6.0f, 4.0f), 1.0f);
		chainA.SetBoxShape(0.3f, 0.3f, 0.1f, 0.5f);
		Rigidbody chainB = world.AddBody(.(6.5f, 3.5f), 1.0f);
		chainB.SetBoxShape(0.3f, 0.3f, 0.1f, 0.5f);
		joints.Add(world.AddRevoluteJoint(chainA.id, chainB.id, .(6.25f, 3.75f)));

		for (int index = 0; index < 4; index++)
		{
			Rigidbody crate = world.AddBody(.(-3.0f + 1.1f * (float)index, 1.5f + 0.6f * (float)index), 1.0f);
			crate.SetBoxShape(0.5f, 0.5f, 0.1f, 0.6f);
		}

		for (int index = 0; index < 3; index++)
		{
			float x = 9.0f + 2.0f * (float)index;
			Rigidbody hangAnchor = world.AddBody(.(x, 6.0f), 1.0f, true, 0.0f);
			hangAnchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
			Rigidbody ball = world.AddBody(.(x, 5.0f), 1.0f);
			ball.SetCircleShape(0.2f, 0.0f, 0.5f);
			JointId breakable = AddBreakableDistance(world, hangAnchor, ball, .(x, 6.0f), .(x, 5.0f), 1.0f, 0.5f);
			joints.Add(breakable);
			breakables.Add(breakable);
		}
	}

	private static JointId AddLimitedRevolute(PhysicsWorld world, Rigidbody bodyA, Rigidbody bodyB, Vector2D worldAnchor, float lower, float upper)
	{
		RevoluteJointDef def = RevoluteJointDef.Default();
		def.bodyA = bodyA.id;
		def.bodyB = bodyB.id;
		def.localAnchorA = worldAnchor - bodyA.position;
		def.localAnchorB = worldAnchor - bodyB.position;
		def.enableLimit = true;
		def.lowerAngle = lower;
		def.upperAngle = upper;
		return world.AddRevoluteJoint(def);
	}

	private static JointId AddMotorRevolute(PhysicsWorld world, Rigidbody bodyA, Rigidbody bodyB, Vector2D worldAnchor, float speed, float maxTorque)
	{
		RevoluteJointDef def = RevoluteJointDef.Default();
		def.bodyA = bodyA.id;
		def.bodyB = bodyB.id;
		def.localAnchorA = worldAnchor - bodyA.position;
		def.localAnchorB = worldAnchor - bodyB.position;
		def.enableMotor = true;
		def.motorSpeed = speed;
		def.maxMotorTorque = maxTorque;
		return world.AddRevoluteJoint(def);
	}

	private static JointId AddBreakableDistance(PhysicsWorld world, Rigidbody bodyA, Rigidbody bodyB,
		Vector2D worldAnchorA, Vector2D worldAnchorB, float length, float breakForce)
	{
		DistanceJointDef def = DistanceJointDef.Hard(bodyA.id, bodyB.id,
			worldAnchorA - bodyA.position, worldAnchorB - bodyB.position, length);
		def.breakable = true;
		def.breakForce = breakForce;
		def.breakTorque = float.MaxValue;
		return world.AddDistanceJoint(def);
	}

	// -------------------------------------------------------------------------
	// 3. PhysicsSnapshot rollback with motors, springs and break state
	// -------------------------------------------------------------------------

	private static void TestJointedSnapshotRollback()
	{
		// Measure the unbroken pendulum reaction so the break lands well after the
		// save tick and inside the 240-tick rollback window.
		PhysicsWorld reference = scope .(0);
		JointId referencePendulum;
		JointId referenceInstant;
		BuildSnapshotScene(reference, false, 0.0f, out referencePendulum, out referenceInstant);

		List<float> reactions = scope .();
		for (int tick = 0; tick < SnapshotTicks + SnapshotSaveTick; tick++)
		{
			reference.Step(PhysicsSettings.DeltaTime);
			float force;
			float torque;
			if (reference.TryGetJointReaction(referencePendulum, out force, out torque))
				reactions.Add(force);
			else
				reactions.Add(0.0f);
		}

		float peak = 0.0f;
		for (int i = 0; i < reactions.Count; i++)
			peak = Math.Max(peak, reactions[i]);
		float threshold = peak * 0.75f;
		int expectedBreakTick = -1;
		for (int i = 0; i < reactions.Count; i++)
		{
			if (reactions[i] > threshold)
			{
				expectedBreakTick = i;
				break;
			}
		}
		Check(peak > 1.0f, scope $"the rollback pendulum develops a measurable reaction (peak {peak} N)");
		Check(expectedBreakTick > SnapshotSaveTick,
			scope $"the rollback break lands after the save tick ({expectedBreakTick} vs {SnapshotSaveTick})");

		PhysicsWorld world = scope .(4);
		JointId pendulum;
		JointId instantBreak;
		BuildSnapshotScene(world, true, threshold, out pendulum, out instantBreak);

		Stopwatch timer = scope .();
		timer.Start();
		for (int tick = 0; tick < SnapshotSaveTick; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		Check(!world.IsJointValid(instantBreak), "the instant breakable joint is already destroyed before the save");
		Check(world.IsJointValid(pendulum), "the delayed breakable joint is still alive at the save");

		uint64 hashAtSave = world.ComputeStateHash();
		uint64 tickAtSave = world.TickCount;
		world.SaveSnapshot();

		int firstBreakTick = RunSnapshotWindow(world, pendulum, SnapshotTicks);
		uint64 hashAfterWindow = world.ComputeStateHash();

		Check(firstBreakTick >= 0, "the delayed joint breaks inside the rollback window");
		Check(!world.IsJointValid(pendulum), "the broken pendulum is destroyed inside the rollback window");

		bool restored = world.RestoreSnapshot();
		Check(restored, "the jointed snapshot restores successfully");
		Check(world.TickCount == tickAtSave,
			scope $"the snapshot restores the jointed tick count ({world.TickCount} vs {tickAtSave})");
		Check(world.ComputeStateHash() == hashAtSave,
			"the restored joint/motor/spring state hashes identically");
		Check(world.IsJointValid(pendulum), "the snapshot restores the not-yet-broken joint");
		Check(!world.IsJointValid(instantBreak), "the snapshot preserves the already-broken joint state");

		int secondBreakTick = RunSnapshotWindow(world, pendulum, SnapshotTicks);
		timer.Stop();
		snapshotMs = timer.Elapsed.TotalMilliseconds;

		Check(secondBreakTick == firstBreakTick,
			scope $"the restored world breaks the joint on the same window tick ({secondBreakTick} vs {firstBreakTick})");
		Check(world.ComputeStateHash() == hashAfterWindow,
			"post-restore resimulation is bit-identical with joints, motors, springs and breaks");
		Check(world.GetJointCount() > 0, "the rest of the jointed scene survives the rollback");
	}

	// Runs one rollback window and returns the local tick at which the watched
	// joint reports its break, or -1.
	private static int RunSnapshotWindow(PhysicsWorld world, JointId watched, int tickCount)
	{
		int breakTick = -1;
		for (int tick = 0; tick < tickCount; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			for (int i = 0; i < world.GetJointBreakEventCount(); i++)
			{
				JointBreakEvent breakEvent;
				if (world.TryGetJointBreakEvent(i, out breakEvent) && breakEvent.joint == watched && breakTick < 0)
					breakTick = tick;
			}
		}
		return breakTick;
	}

	// Floor, contact pile, motorized hinge, limited hinge, spring oscillator, a
	// world-anchored pendulum and an instantly breaking joint.
	private static void BuildSnapshotScene(PhysicsWorld world, bool breakablePendulum, float breakForce,
		out JointId pendulum, out JointId instantBreak)
	{
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), 1.0f, true, 0.0f);
		floor.SetBoxShape(40.0f, 1.0f, 0.2f, 0.7f);

		Rigidbody pendulumAnchor = world.AddBody(.(-2.0f, 8.0f), 1.0f, true, 0.0f);
		pendulumAnchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody pendulumBody = world.AddBody(.(2.0f, 8.0f), 1.0f);
		pendulumBody.SetCircleShape(0.25f, 0.1f, 0.5f);

		DistanceJointDef pendulumDef = DistanceJointDef.Hard(pendulumAnchor.id, pendulumBody.id, .Zero, .Zero, 4.0f);
		pendulumDef.breakable = breakablePendulum;
		pendulumDef.breakForce = breakablePendulum ? breakForce : float.MaxValue;
		pendulumDef.breakTorque = float.MaxValue;
		pendulum = world.AddDistanceJoint(pendulumDef);

		Rigidbody instantAnchor = world.AddBody(.(10.0f, 8.0f), 1.0f, true, 0.0f);
		instantAnchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody instantBody = world.AddBody(.(10.0f, 7.0f), 1.0f);
		instantBody.SetCircleShape(0.2f, 0.0f, 0.5f);
		instantBreak = AddBreakableDistance(world, instantAnchor, instantBody, .(10.0f, 8.0f), .(10.0f, 7.0f), 1.0f, 0.5f);

		Rigidbody pivot = world.AddBody(.(0.0f, 6.0f), 1.0f, true, 0.0f);
		pivot.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody rotor = world.AddBody(.(0.0f, 5.0f), 1.0f);
		rotor.SetCircleShape(0.35f, 0.1f, 0.6f);
		AddMotorRevolute(world, pivot, rotor, .(0.0f, 5.0f), 2.5f, 6.0f);

		Rigidbody limitA = world.AddBody(.(5.0f, 5.0f), 1.0f);
		limitA.SetBoxShape(0.2f, 0.9f, 0.1f, 0.6f);
		Rigidbody limitB = world.AddBody(.(5.5f, 4.3f), 1.0f);
		limitB.SetBoxShape(0.2f, 0.9f, 0.1f, 0.6f);
		AddLimitedRevolute(world, limitA, limitB, .(5.2f, 4.8f), -0.4f, 0.4f);

		Rigidbody springBody = world.AddBody(.(7.0f, 4.0f), 1.0f);
		springBody.SetCircleShape(0.25f, 0.1f, 0.5f);
		world.AddSpringJoint(springBody.id, .(7.0f, 6.0f), 2.0f, 2.0f, 0.3f);

		for (int index = 0; index < 6; index++)
		{
			Rigidbody crate = world.AddBody(.(12.5f + 0.3f * (float)index, 1.2f + 0.7f * (float)(index % 3)), 1.0f);
			crate.SetBoxShape(0.5f, 0.5f, 0.1f, 0.6f);
		}
	}

	// -------------------------------------------------------------------------
	// 4. Breakable-joint determinism under ST/MT and shuffled command arrival
	// -------------------------------------------------------------------------

	private static void TestBreakableDeterminism()
	{
		List<int> referenceBreakTicks = scope .();
		List<int> referenceBreakJoints = scope .();
		uint64 referenceHash = RunBreakDeterminismWorld(0, false, 0, 0, referenceBreakTicks, referenceBreakJoints);

		List<int> singleBreakTicks = scope .();
		List<int> singleBreakJoints = scope .();
		uint64 singleHash = RunBreakDeterminismWorld(0, true, 7, 5, singleBreakTicks, singleBreakJoints);

		List<int> parallelBreakTicks = scope .();
		List<int> parallelBreakJoints = scope .();
		uint64 parallelHash = RunBreakDeterminismWorld(4, true, 3, 2, parallelBreakTicks, parallelBreakJoints);

		Check(referenceBreakTicks.Count >= 2,
			scope $"the break script produces at least two breaks ({referenceBreakTicks.Count})");
		Check(SameBreakSequence(referenceBreakTicks, referenceBreakJoints, singleBreakTicks, singleBreakJoints),
			"shuffled single-thread command arrival reproduces the same break ticks and joints");
		Check(SameBreakSequence(referenceBreakTicks, referenceBreakJoints, parallelBreakTicks, parallelBreakJoints),
			"shuffled four-worker command arrival reproduces the same break ticks and joints");
		Check(referenceHash == singleHash && singleHash == parallelHash,
			scope $"breakable joints reach the same final hash under ST/MT and shuffled arrival ({referenceHash} / {singleHash} / {parallelHash})");
	}

	private static bool SameBreakSequence(List<int> ticksA, List<int> jointsA, List<int> ticksB, List<int> jointsB)
	{
		if (ticksA.Count != ticksB.Count)
			return false;
		for (int i = 0; i < ticksA.Count; i++)
		{
			if (ticksA[i] != ticksB[i] || jointsA[i] != jointsB[i])
				return false;
		}
		return true;
	}

	private static uint64 RunBreakDeterminismWorld(int32 workerCount, bool shuffle, int stride, int offset,
		List<int> breakTicks, List<int> breakJoints)
	{
		PhysicsWorld world = scope .(workerCount);
		List<JointId> joints = scope .();
		List<BodyId> targets = scope .();
		List<PhysicsCommand> commands = scope .();
		BuildBreakDeterminismScene(world, joints, targets);
		BuildBreakCommands(joints, targets, commands);

		int count = commands.Count;
		if (shuffle)
		{
			// A stride coprime with the command count visits every entry once.
			for (int i = 0; i < count; i++)
				world.QueueCommand(commands[(offset + i * stride) % count]);
		}
		else
		{
			for (int i = 0; i < count; i++)
				world.QueueCommand(commands[i]);
		}

		breakTicks.Clear();
		breakJoints.Clear();
		Stopwatch timer = scope .();
		timer.Start();
		for (int tick = 0; tick < BreakDeterminismTicks; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			for (int i = 0; i < world.GetJointBreakEventCount(); i++)
			{
				JointBreakEvent breakEvent;
				if (world.TryGetJointBreakEvent(i, out breakEvent))
				{
					breakTicks.Add(tick);
					breakJoints.Add((int)breakEvent.joint.index);
				}
			}
		}
		timer.Stop();
		breakDeterminismMs += timer.Elapsed.TotalMilliseconds;

		Check(world.GetPendingCommandCount() == 0, "the break script applies every queued joint command");
		return world.ComputeStateHash();
	}

	private static void BuildBreakDeterminismScene(PhysicsWorld world, List<JointId> joints, List<BodyId> targets)
	{
		world.useWorldBounds = false;
		joints.Clear();
		targets.Clear();

		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), 1.0f, true, 0.0f);
		floor.SetBoxShape(40.0f, 1.0f, 0.2f, 0.7f);

		for (int index = 0; index < 3; index++)
		{
			float x = (float)index * 3.0f;
			Rigidbody anchor = world.AddBody(.(x, 6.0f), 1.0f, true, 0.0f);
			anchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
			Rigidbody ball = world.AddBody(.(x, 5.0f), 1.0f);
			ball.SetCircleShape(0.2f, 0.0f, 0.5f);
			joints.Add(AddBreakableDistance(world, anchor, ball, .(x, 6.0f), .(x, 5.0f), 1.0f, 1000.0f));
			targets.Add(ball.id);
		}

		Rigidbody pivot = world.AddBody(.(10.0f, 6.0f), 1.0f, true, 0.0f);
		pivot.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody rotor = world.AddBody(.(10.0f, 5.0f), 1.0f);
		rotor.SetCircleShape(0.35f, 0.1f, 0.6f);
		joints.Add(AddMotorRevolute(world, pivot, rotor, .(10.0f, 5.0f), 2.0f, 6.0f));
		targets.Add(rotor.id);

		Rigidbody limitA = world.AddBody(.(14.0f, 5.0f), 1.0f);
		limitA.SetBoxShape(0.2f, 0.9f, 0.1f, 0.6f);
		Rigidbody limitB = world.AddBody(.(14.5f, 4.3f), 1.0f);
		limitB.SetBoxShape(0.2f, 0.9f, 0.1f, 0.6f);
		joints.Add(AddLimitedRevolute(world, limitA, limitB, .(14.2f, 4.8f), -0.4f, 0.4f));

		Rigidbody springBody = world.AddBody(.(18.0f, 4.0f), 1.0f);
		springBody.SetCircleShape(0.25f, 0.1f, 0.5f);
		DistanceJointDef springDef = DistanceJointDef.Default();
		springDef.bodyA = springBody.id;
		springDef.bodyB = BodyId.Invalid;
		springDef.worldAnchorB = .(18.0f, 6.0f);
		springDef.restLength = 2.0f;
		springDef.useSpring = true;
		springDef.frequency = 2.0f;
		springDef.dampingRatio = 0.3f;
		springDef.enabled = false;
		joints.Add(world.AddDistanceJoint(springDef));

		Rigidbody chainA = world.AddBody(.(21.0f, 4.5f), 1.0f);
		chainA.SetBoxShape(0.3f, 0.3f, 0.1f, 0.5f);
		Rigidbody chainB = world.AddBody(.(21.5f, 4.0f), 1.0f);
		chainB.SetBoxShape(0.3f, 0.3f, 0.1f, 0.5f);
		joints.Add(world.AddRevoluteJoint(chainA.id, chainB.id, .(21.25f, 4.25f)));
		joints.Add(world.AddRevoluteJoint(chainB.id, .(22.0f, 3.5f)));
		targets.Add(chainB.id);
	}

	private static void BuildBreakCommands(List<JointId> joints, List<BodyId> targets, List<PhysicsCommand> commands)
	{
		commands.Clear();
		commands.Add(PhysicsCommand.ApplyImpulse(targets[0], .(0.6f, -0.3f), 2, 1));
		commands.Add(PhysicsCommand.SetJointMotor(joints[3], true, 2.0f, 6.0f, 3, 2));
		commands.Add(PhysicsCommand.SetJointBreakThresholds(joints[0], 0.5f, float.MaxValue, 4, 3));
		commands.Add(PhysicsCommand.SetJointLimits(joints[4], true, -0.2f, 0.2f, 5, 4));
		commands.Add(PhysicsCommand.SetJointBreakThresholds(joints[1], 0.5f, float.MaxValue, 6, 5));
		commands.Add(PhysicsCommand.ApplyAngularImpulse(targets[1], 0.4f, 7, 6));
		commands.Add(PhysicsCommand.SetJointEnabled(joints[5], true, 8, 7));
		commands.Add(PhysicsCommand.SetJointBreakThresholds(joints[2], 1000.0f, float.MaxValue, 9, 8));
		commands.Add(PhysicsCommand.WakeJoint(joints[4], 10, 9));
		commands.Add(PhysicsCommand.DestroyJoint(joints[6], 11, 10));
		commands.Add(PhysicsCommand.ApplyImpulse(targets[3], .(-0.4f, 0.2f), 12, 11));
	}

	// -------------------------------------------------------------------------
	// 5. Zero per-tick allocation with joint rows, blocks and events live
	// -------------------------------------------------------------------------

	private static void TestJointAllocationFree()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), 1.0f, true, 0.0f);
		floor.SetBoxShape(40.0f, 1.0f, 0.2f, 0.7f);

		List<Rigidbody> bodies = scope .();

		// A twelve-plank jointed deck lying on the floor.
		Rigidbody previous = .(world, BodyId.Invalid);
		bool hasPrevious = false;
		for (int index = 0; index < 12; index++)
		{
			float x = -3.0f + 0.55f * (float)index;
			Rigidbody plank = world.AddBody(.(x, 0.3f), 1.0f);
			plank.SetBoxShape(0.5f, 0.45f, 0.05f, 0.7f);
			plank.linearDamping = 0.8f;
			plank.angularDamping = 0.8f;
			bodies.Add(plank);
			if (hasPrevious)
				world.AddRevoluteJoint(previous.id, plank.id, .(x - 0.275f, 0.3f));
			previous = plank;
			hasPrevious = true;
		}

		// A motorized hinge pushed against an always-active limit.
		Rigidbody pivot = world.AddBody(.(8.0f, 5.0f), 1.0f, true, 0.0f);
		pivot.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody rotor = world.AddBody(.(8.0f, 4.0f), 1.0f);
		rotor.SetCircleShape(0.35f, 0.1f, 0.6f);
		bodies.Add(rotor);
		RevoluteJointDef limited = RevoluteJointDef.Default();
		limited.bodyA = pivot.id;
		limited.bodyB = rotor.id;
		limited.localAnchorA = .(0.0f, 0.0f);
		limited.localAnchorB = .(0.0f, 1.0f);
		limited.enableLimit = true;
		limited.lowerAngle = -0.5f;
		limited.upperAngle = 0.5f;
		limited.enableMotor = true;
		limited.motorSpeed = 4.0f;
		limited.maxMotorTorque = 10.0f;
		world.AddRevoluteJoint(limited);

		Rigidbody springBody = world.AddBody(.(7.0f, 3.0f), 1.0f);
		springBody.SetCircleShape(0.25f, 0.1f, 0.5f);
		bodies.Add(springBody);
		world.AddSpringJoint(springBody.id, .(7.0f, 5.0f), 2.0f, 2.0f, 0.4f);

		// A breakable world-anchored joint that breaks on the first warm-up tick,
		// so the break-event buffer reaches its steady-state capacity before the
		// measured window starts.
		Rigidbody breakAnchor = world.AddBody(.(11.0f, 5.0f), 1.0f, true, 0.0f);
		breakAnchor.SetBoxShape(0.2f, 0.2f, 0.0f, 0.5f);
		Rigidbody breakBody = world.AddBody(.(11.0f, 4.0f), 1.0f);
		breakBody.SetCircleShape(0.2f, 0.0f, 0.5f);
		bodies.Add(breakBody);
		AddBreakableDistance(world, breakAnchor, breakBody, .(11.0f, 5.0f), .(11.0f, 4.0f), 1.0f, 0.5f);

		for (int tick = 0; tick < AllocationWarmupTicks; tick++)
		{
			WakeBodies(world, bodies);
			world.Step(PhysicsSettings.DeltaTime);
		}

		Check(world.GetTotalJointBreakCount() >= 1, "the allocation scene warms the break-event buffer");
		int capacity = world.GetReusableBufferCapacity();
		int grownTicks = 0;
		int solvedTicks = 0;
		int jointRowTicks = 0;
		int contactRows = world.GetSolverConstraintCount() * 2;

		Stopwatch timer = scope .();
		timer.Start();
		for (int tick = 0; tick < AllocationTicks; tick++)
		{
			WakeBodies(world, bodies);
			world.Step(PhysicsSettings.DeltaTime);

			if (world.GetReusableBufferCapacity() != capacity)
				grownTicks++;
			if (world.GetSolverConstraintCount() > 0)
				solvedTicks++;
			if (world.GetConstraintRowCount() - world.GetSolverConstraintCount() * 2 > 0)
				jointRowTicks++;
		}
		timer.Stop();
		allocationMs = timer.Elapsed.TotalMilliseconds;

		Console.WriteLine(scope $"alloc-joints: {AllocationTicks} ticks, {world.GetJointCount()} live joints, reusable capacity {capacity}, contact rows {contactRows}");

		Check(capacity > 0, "the jointed reusable-buffer capacity is tracked");
		Check(grownTicks == 0,
			scope $"Step() never grows a reusable joint buffer across {AllocationTicks} ticks ({grownTicks} growth ticks)");
		Check(solvedTicks == AllocationTicks,
			scope $"the jointed allocation window is fully loaded ({solvedTicks}/{AllocationTicks} solved ticks)");
		Check(jointRowTicks == AllocationTicks,
			scope $"joint rows stay live through the allocation window ({jointRowTicks}/{AllocationTicks} ticks)");
		Check(world.GetJointCount() >= 13,
			scope $"the allocation scene keeps its joint load ({world.GetJointCount()} joints)");
	}

	private static void WakeBodies(PhysicsWorld world, List<Rigidbody> bodies)
	{
		for (int i = 0; i < bodies.Count; i++)
			world.WakeBody(bodies[i].id);
	}

	// -------------------------------------------------------------------------
	// 6. Timing table
	// -------------------------------------------------------------------------

	private static void PrintTimingTable()
	{
		Console.WriteLine("joint-stress timing (run under Debug and Release to compare):");
		Console.WriteLine("  | section                 | ticks | time (ms) | ticks/s |");
		PrintTimingRow("bridge-300-joint", StressTicks, bridgeMs);
		PrintTimingRow("bridge-3x-repeat", StressTicks * 2, bridgeRepeatMs);
		PrintTimingRow("ragdoll-512-body", StressTicks, ragdollMs);
		PrintTimingRow("worker-parity", ParityTicks, parityMs);
		PrintTimingRow("snapshot-rollback", SnapshotTicks * 2, snapshotMs);
		PrintTimingRow("break-determinism", BreakDeterminismTicks * 3, breakDeterminismMs);
		PrintTimingRow("allocation-window", AllocationTicks, allocationMs);
	}

	private static void PrintTimingRow(String label, int tickCount, double milliseconds)
	{
		int rate = milliseconds > 0.0 ? (int)((double)tickCount * 1000.0 / milliseconds) : 0;
		Console.WriteLine(scope $"  | {label} | {tickCount} | {(int)milliseconds} | {rate} |");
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
