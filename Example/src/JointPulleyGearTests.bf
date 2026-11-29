using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Example;

// Headless checks for the P7c Pulley and Gear joints. Run with
// `Example --test-joint-pulley-gear`; no window is created.
//
// Covers the pulley's length/ratio conservation, the block-and-tackle
// mechanical advantage (a light counterweight lifting a heavy body), the gear
// ratio coupling two revolute angles exactly and two prismatic translations,
// a three-gear train transferring motion without drift, deterministic
// destruction of gears when a referenced joint is deleted, the queued creation
// path, validation of bad references, and snapshot + 0-vs-N worker parity.
public static class JointPulleyGearTests
{
	private static int checks;
	private static int failures;

	private const float DeltaTime = PhysicsSettings.DeltaTime;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestPulleyLengthConservation();
		TestPulleyMechanicalAdvantage();
		TestPulleySurvivesBlastImpulse();
		TestGearCouplesRevoluteAngles();
		TestGearCouplesPrismaticTranslations();
		TestGearBetweenDynamicBodies();
		TestThreeGearTrainWithoutDrift();
		TestDestroyReferencedJoint();
		TestValidationAndQueuedCreation();
		TestSnapshotAndWorkerParity();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// A free-floating pulley pair must keep lengthA + ratio * lengthB equal to
	// the captured constant while both bodies are kicked around, and the pool
	// must report the world ground anchors and the current rope lengths.
	private static void TestPulleyLengthConservation()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody bodyA = world.AddBody(.(0.0f, 4.0f), 1.0f, false, 0.0f);
		bodyA.SetCircleShape(0.2f, 0.3f, 0.4f);
		Rigidbody bodyB = world.AddBody(.(4.0f, 3.0f), 2.0f, false, 0.0f);
		bodyB.SetCircleShape(0.2f, 0.3f, 0.4f);

		JointId pulley = world.AddPulleyJoint(bodyA.id, bodyB.id, .(0.0f, 8.0f), .(4.0f, 8.0f), .(0.0f, 4.0f), .(4.0f, 3.0f), 2.0f);
		Check(pulley.IsValid, "pulley joint creates a valid JointId");

		PulleyJoint poolJoint;
		bool hasJoint = world.TryGetPulleyJoint(pulley, out poolJoint);
		Check(hasJoint && Math.Abs(poolJoint.ratio - 2.0f) < 0.0001f,
			"the pulley pool stores the ratio");
		Check(hasJoint && Math.Abs(poolJoint.groundAnchorA.x) < 0.0001f && Math.Abs(poolJoint.groundAnchorA.y - 8.0f) < 0.0001f
			&& Math.Abs(poolJoint.groundAnchorB.x - 4.0f) < 0.0001f && Math.Abs(poolJoint.groundAnchorB.y - 8.0f) < 0.0001f,
			"the pulley ground anchors stay in world space");
		Check(hasJoint && Math.Abs(poolJoint.lengthA - 4.0f) < 0.0001f && Math.Abs(poolJoint.lengthB - 5.0f) < 0.0001f,
			"the pulley derives its rope lengths from the anchor distances");
		Check(hasJoint && Math.Abs(poolJoint.constant - 14.0f) < 0.0001f,
			"the pulley captures lengthA + ratio * lengthB at creation");

		world.SetVelocity(bodyA.id, .(0.3f, 0.4f));
		world.SetVelocity(bodyB.id, .(-0.2f, -0.1f));

		float expectedConstant = hasJoint ? poolJoint.constant : 14.0f;
		float maxError = 0.0f;
		bool finite = true;
		for (int tick = 0; tick < 240; tick++)
		{
			world.Step(DeltaTime);
			PulleyJoint current;
			if (!world.TryGetPulleyJoint(pulley, out current))
			{
				finite = false;
				break;
			}
			float relation = current.lengthA + current.ratio * current.lengthB - expectedConstant;
			maxError = Math.Max(maxError, Math.Abs(relation));
			if (bodyA.position.x.IsNaN || bodyA.position.y.IsNaN
				|| bodyB.position.x.IsNaN || bodyB.position.y.IsNaN)
				finite = false;
		}

		Check(finite, "the pulley pair stays finite and keeps its joint");
		Check(maxError < 0.02f,
			scope $"the pulley holds lengthA + ratio * lengthB (max error {maxError} m)");

		// The assembly refreshes the rope lengths from the start-of-tick transforms,
		// so a fresh joint must report the length implied by the position it saw.
		Vector2D positionBeforeStep = bodyA.position;
		world.Step(DeltaTime);
		PulleyJoint refreshedJoint;
		world.TryGetPulleyJoint(pulley, out refreshedJoint);
		float expectedLengthA = (positionBeforeStep - .(0.0f, 8.0f)).Length;
		Check(Math.Abs(refreshedJoint.lengthA - expectedLengthA) < 0.01f,
			scope $"the pulley refreshes its current rope length (lengthA {refreshedJoint.lengthA}, expected {expectedLengthA})");
	}

	// A 1 kg counterweight with ratio 3 must be able to lift a 2 kg body resting
	// on the floor: body B feels ratio times the rope tension applied to body A,
	// so the heavy side wins only while ratio * m_A > m_B.
	private static void TestPulleyMechanicalAdvantage()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.(2.0f, 0.0f), 1.0f, true, 0.0f);
		floor.SetBoxShape(8.0f, 0.3f, 0.0f, 0.0f);

		Rigidbody counterweight = world.AddBody(.(0.0f, 5.0f), 1.0f, false, 1.0f);
		Rigidbody heavy = world.AddBody(.(4.0f, 0.6f), 2.0f, false, 1.0f);
		heavy.SetCircleShape(0.3f, 0.4f, 0.0f);

		JointId pulley = world.AddPulleyJoint(counterweight.id, heavy.id,
			.(0.0f, 9.0f), .(4.0f, 9.0f), .(0.0f, 5.0f), .(4.0f, 0.6f), 3.0f);
		Check(pulley.IsValid, "the lifting pulley creates a valid JointId");

		float startHeavyY = heavy.position.y;
		float startCounterweightY = counterweight.position.y;

		PulleyJoint poolJoint;
		world.TryGetPulleyJoint(pulley, out poolJoint);
		float expectedConstant = poolJoint.constant;

		float maxError = 0.0f;
		for (int tick = 0; tick < 180; tick++)
		{
			world.Step(DeltaTime);
			PulleyJoint current;
			if (!world.TryGetPulleyJoint(pulley, out current))
				break;
			maxError = Math.Max(maxError, Math.Abs(current.lengthA + current.ratio * current.lengthB - expectedConstant));
		}

		Check(heavy.position.y > startHeavyY + 0.2f,
			scope $"a ratio-3 pulley lifts the 2 kg body with a 1 kg counterweight (y {startHeavyY} -> {heavy.position.y})");
		Check(counterweight.position.y < startCounterweightY - 0.5f,
			scope $"the counterweight descends as the heavy body rises (y {startCounterweightY} -> {counterweight.position.y})");
		Check(maxError < 0.03f,
			scope $"the lifting pulley keeps its length relation (max error {maxError} m)");
	}

	// A sharp blast-style impulse (what a click-explode or a fast dropped body
	// does) can stretch the rope far past the linear slop in a single tick. The
	// NGS position pass must then pull the pair back toward its ground anchors;
	// if it pushes the wrong way the rope ratchets longer every tick and the pair
	// falls forever. This mirrors the interactive crane demo.
	private static void TestPulleySurvivesBlastImpulse()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody counterweight = world.AddBody(.(0.0f, 12.3f), 2.5f, false, 1.0f);
		counterweight.SetBoxShape(0.45f, 0.45f, 0.1f, 0.6f);
		counterweight.linearDamping = 0.5f;
		Rigidbody load = world.AddBody(.(2.2f, 11.5f), 5.0f, false, 1.0f);
		load.SetBoxShape(0.8f, 0.8f, 0.1f, 0.6f);
		load.linearDamping = 0.5f;

		JointId pulley = world.AddPulleyJoint(counterweight.id, load.id,
			.(0.0f, 14.8f), .(2.2f, 14.8f), .(0.0f, 12.3f), .(2.2f, 11.5f), 2.0f);
		Check(pulley.IsValid, "the crane pulley creates a valid JointId");

		PulleyJoint start;
		world.TryGetPulleyJoint(pulley, out start);
		float expectedConstant = start.constant;
		float startRopeTotal = start.lengthA + start.lengthB;

		// A blast: a big sideways + downward kick on the load.
		world.ApplyImpulse(load.id, .(80.0f, -60.0f));

		float maxError = 0.0f;
		float maxRopeTotal = startRopeTotal;
		bool finite = true;
		for (int tick = 0; tick < 600; tick++)
		{
			world.Step(DeltaTime);
			PulleyJoint current;
			if (!world.TryGetPulleyJoint(pulley, out current))
			{
				finite = false;
				break;
			}
			float relation = current.lengthA + current.ratio * current.lengthB;
			maxError = Math.Max(maxError, Math.Abs(relation - expectedConstant));
			maxRopeTotal = Math.Max(maxRopeTotal, current.lengthA + current.lengthB);
			if (current.lengthA.IsNaN || current.lengthB.IsNaN)
				finite = false;
		}

		Check(finite, "the blasted pulley stays finite for 600 ticks");
		Check(maxError < 0.5f,
			scope $"the blasted pulley keeps its length relation (max error {maxError} m)");
		Check(maxRopeTotal < startRopeTotal + 5.0f,
			scope $"the blasted pulley rope does not ratchet longer (rope {startRopeTotal} -> {maxRopeTotal} m)");
	}

	// Two wheels pinned to the world by revolute joints and coupled by a ratio-2
	// gear must counter-rotate with coordinateA + 2 * coordinateB constant.
	private static void TestGearCouplesRevoluteAngles()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody gearOne = world.AddBody(.(0.0f, 3.0f), 1.0f, false, 0.0f);
		gearOne.SetCircleShape(0.3f, 0.5f, 0.2f);
		Rigidbody gearTwo = world.AddBody(.(2.0f, 3.0f), 1.0f, false, 0.0f);
		gearTwo.SetCircleShape(0.3f, 0.5f, 0.2f);

		JointId revoluteOne = world.AddRevoluteJoint(gearOne.id, .(0.0f, 3.0f));
		JointId revoluteTwo = world.AddRevoluteJoint(gearTwo.id, .(2.0f, 3.0f));
		JointId gear = world.AddGearJoint(revoluteOne, revoluteTwo, 2.0f);
		Check(gear.IsValid, "gear joint creates a valid JointId");
		Check(world.GetJointCount() == 3, "the gear counts as one active joint");

		GearJoint poolJoint;
		bool hasGear = world.TryGetGearJoint(gear, out poolJoint);
		Check(hasGear && poolJoint.jointA == revoluteOne && poolJoint.jointB == revoluteTwo,
			"the gear pool stores its referenced JointIds");
		Check(hasGear && Math.Abs(poolJoint.ratio - 2.0f) < 0.0001f && Math.Abs(poolJoint.constant) < 0.0001f,
			"the gear pool stores the ratio and the captured constant");

		world.SetAngularVelocity(gearOne.id, 3.0f);

		float maxRelationError = 0.0f;
		for (int tick = 0; tick < 240; tick++)
		{
			world.Step(DeltaTime);
			float angleOne;
			float angleTwo;
			bool hasOne = world.GetJointAngle(revoluteOne, out angleOne);
			bool hasTwo = world.GetJointAngle(revoluteTwo, out angleTwo);
			if (!hasOne || !hasTwo)
			{
				maxRelationError = float.MaxValue;
				break;
			}
			maxRelationError = Math.Max(maxRelationError, Math.Abs(angleOne + 2.0f * angleTwo));
		}

		float finalAngleOne;
		float finalAngleTwo;
		world.GetJointAngle(revoluteOne, out finalAngleOne);
		world.GetJointAngle(revoluteTwo, out finalAngleTwo);

		Check(maxRelationError < 0.02f,
			scope $"the gear couples both revolute angles (max |a + 2b| {maxRelationError} rad)");
		Check(finalAngleOne > 1.0f && finalAngleTwo < -0.5f,
			scope $"the geared wheels counter-rotate (angles {finalAngleOne}, {finalAngleTwo})");
		Check(Math.Abs(finalAngleOne + 2.0f * finalAngleTwo) < 0.02f,
			scope $"the final revolute angles satisfy the gear relation ({finalAngleOne} + 2*{finalAngleTwo})");
		Check(Math.Abs(gearTwo.angularVelocity + gearOne.angularVelocity * 0.5f) < 0.02f,
			scope $"the angular speeds obey the ratio (w1 {gearOne.angularVelocity}, w2 {gearTwo.angularVelocity})");
	}

	// The same relation must hold for two prismatic joints: translationA +
	// ratio * translationB stays constant while one slider is driven.
	private static void TestGearCouplesPrismaticTranslations()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody sliderOne = world.AddBody(.(0.0f, 4.0f), 1.0f, false, 0.0f);
		sliderOne.SetBoxShape(0.3f, 0.2f, 0.3f, 0.0f);
		Rigidbody sliderTwo = world.AddBody(.(4.0f, 4.0f), 1.0f, false, 0.0f);
		sliderTwo.SetBoxShape(0.3f, 0.2f, 0.3f, 0.0f);

		JointId sliderJointOne = world.AddPrismaticJoint(sliderOne.id, .(0.0f, 4.0f), .(1.0f, 0.0f));
		JointId sliderJointTwo = world.AddPrismaticJoint(sliderTwo.id, .(4.0f, 4.0f), .(1.0f, 0.0f));
		JointId gear = world.AddGearJoint(sliderJointOne, sliderJointTwo, 1.5f);
		Check(gear.IsValid, "a gear between two prismatic joints creates a valid JointId");

		world.SetVelocity(sliderOne.id, .(1.0f, 0.0f));

		float maxRelationError = 0.0f;
		for (int tick = 0; tick < 120; tick++)
		{
			world.Step(DeltaTime);
			float translationOne;
			float translationTwo;
			bool hasOne = world.GetJointTranslation(sliderJointOne, out translationOne);
			bool hasTwo = world.GetJointTranslation(sliderJointTwo, out translationTwo);
			if (!hasOne || !hasTwo)
			{
				maxRelationError = float.MaxValue;
				break;
			}
			maxRelationError = Math.Max(maxRelationError, Math.Abs(translationOne + 1.5f * translationTwo));
		}

		float finalTranslationOne;
		float finalTranslationTwo;
		world.GetJointTranslation(sliderJointOne, out finalTranslationOne);
		world.GetJointTranslation(sliderJointTwo, out finalTranslationTwo);

		Check(maxRelationError < 0.02f,
			scope $"the gear couples both slider translations (max error {maxRelationError} m)");
		// Translation is measured from the body anchor toward the fixed world point,
		// so a +x body velocity produces a negative slider translation.
		Check(finalTranslationOne < -0.5f && finalTranslationTwo > 0.3f,
			scope $"the geared sliders move in opposite directions (t1 {finalTranslationOne}, t2 {finalTranslationTwo})");
	}

	// A gear may reference revolute joints whose own bodies are both dynamic. The
	// row then weighs four distinct bodies, which exercises the multi-body row and
	// its four-body coloring path instead of the usual world-anchored two.
	private static void TestGearBetweenDynamicBodies()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody armOne = world.AddBody(.(0.0f, 6.0f), 1.0f, false, 0.0f);
		armOne.SetBoxShape(0.4f, 0.1f, 0.4f, 0.0f);
		Rigidbody armTwo = world.AddBody(.(0.5f, 6.0f), 1.0f, false, 0.0f);
		armTwo.SetBoxShape(0.4f, 0.1f, 0.4f, 0.0f);
		Rigidbody armThree = world.AddBody(.(4.0f, 6.0f), 1.0f, false, 0.0f);
		armThree.SetBoxShape(0.4f, 0.1f, 0.4f, 0.0f);
		Rigidbody armFour = world.AddBody(.(4.5f, 6.0f), 1.0f, false, 0.0f);
		armFour.SetBoxShape(0.4f, 0.1f, 0.4f, 0.0f);

		JointId hingeOne = world.AddRevoluteJoint(armOne.id, armTwo.id, .(0.25f, 6.0f));
		JointId hingeTwo = world.AddRevoluteJoint(armThree.id, armFour.id, .(4.25f, 6.0f));
		JointId gear = world.AddGearJoint(hingeOne, hingeTwo, 1.0f);
		Check(gear.IsValid, "a gear between two two-body revolutes creates a valid JointId");

		GearJoint poolJoint;
		world.TryGetGearJoint(gear, out poolJoint);
		Check(poolJoint.jointA == hingeOne && poolJoint.jointB == hingeTwo,
			"the four-body gear stores both referenced JointIds");

		world.SetAngularVelocity(armOne.id, 2.0f);

		float maxRelationError = 0.0f;
		bool finite = true;
		for (int tick = 0; tick < 300; tick++)
		{
			world.Step(DeltaTime);
			float angleOne;
			float angleTwo;
			bool hasOne = world.GetJointAngle(hingeOne, out angleOne);
			bool hasTwo = world.GetJointAngle(hingeTwo, out angleTwo);
			if (!hasOne || !hasTwo)
			{
				finite = false;
				break;
			}
			maxRelationError = Math.Max(maxRelationError, Math.Abs(angleOne + angleTwo));
			if (armTwo.position.x.IsNaN || armFour.position.y.IsNaN)
				finite = false;
		}

		Check(finite, "the four-body gear scene stays finite for 300 ticks");
		Check(maxRelationError < 0.03f,
			scope $"the four-body gear holds its angle relation (max error {maxRelationError} rad)");
	}

	// Three world-pinned wheels in a train: wheel1 <-> wheel2 (ratio 2) and
	// wheel2 <-> wheel3 (ratio 3). With wheel1 driven at 6 rad/s the train must
	// settle at speeds 6, -3, 1 rad/s and keep both relations through 600 ticks.
	private static void TestThreeGearTrainWithoutDrift()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody wheelOne = world.AddBody(.(0.0f, 4.0f), 1.0f, false, 0.0f);
		wheelOne.SetCircleShape(0.4f, 0.5f, 0.2f);
		Rigidbody wheelTwo = world.AddBody(.(2.0f, 4.0f), 1.0f, false, 0.0f);
		wheelTwo.SetCircleShape(0.4f, 0.5f, 0.2f);
		Rigidbody wheelThree = world.AddBody(.(4.0f, 4.0f), 1.0f, false, 0.0f);
		wheelThree.SetCircleShape(0.4f, 0.5f, 0.2f);

		JointId revoluteOne = world.AddRevoluteJoint(wheelOne.id, .(0.0f, 4.0f));
		JointId revoluteTwo = world.AddRevoluteJoint(wheelTwo.id, .(2.0f, 4.0f));
		JointId revoluteThree = world.AddRevoluteJoint(wheelThree.id, .(4.0f, 4.0f));

		JointId gearOneTwo = world.AddGearJoint(revoluteOne, revoluteTwo, 2.0f);
		JointId gearTwoThree = world.AddGearJoint(revoluteTwo, revoluteThree, 3.0f);
		Check(gearOneTwo.IsValid && gearTwoThree.IsValid, "both train gears are created");

		world.SetAngularVelocity(wheelOne.id, 6.0f);

		float maxFirstRelation = 0.0f;
		float maxSecondRelation = 0.0f;
		bool finite = true;
		for (int tick = 0; tick < 600; tick++)
		{
			world.Step(DeltaTime);

			float angleOne;
			float angleTwo;
			float angleThree;
			bool hasOne = world.GetJointAngle(revoluteOne, out angleOne);
			bool hasTwo = world.GetJointAngle(revoluteTwo, out angleTwo);
			bool hasThree = world.GetJointAngle(revoluteThree, out angleThree);
			if (!hasOne || !hasTwo || !hasThree)
			{
				finite = false;
				break;
			}

			maxFirstRelation = Math.Max(maxFirstRelation, Math.Abs(angleOne + 2.0f * angleTwo));
			maxSecondRelation = Math.Max(maxSecondRelation, Math.Abs(angleTwo + 3.0f * angleThree));

			if (wheelOne.angularVelocity.IsNaN || wheelTwo.angularVelocity.IsNaN || wheelThree.angularVelocity.IsNaN)
				finite = false;
		}

		Check(finite, "the three-wheel train stays finite for 600 ticks");
		Check(maxFirstRelation < 0.03f,
			scope $"the first gear holds its angle relation for 600 ticks (max error {maxFirstRelation} rad)");
		Check(maxSecondRelation < 0.03f,
			scope $"the second gear holds its angle relation for 600 ticks (max error {maxSecondRelation} rad)");
		Check(Math.Abs(wheelTwo.angularVelocity + wheelOne.angularVelocity * 0.5f) < 0.02f
			&& Math.Abs(wheelThree.angularVelocity - wheelOne.angularVelocity / 6.0f) < 0.02f,
			scope $"the train transfers motion through both ratios (w1 {wheelOne.angularVelocity}, w2 {wheelTwo.angularVelocity}, w3 {wheelThree.angularVelocity})");
	}

	// Destroying a referenced joint must destroy every gear that names it, in
	// ascending slot order, while unrelated joints survive. Two identical worlds
	// that issue the same destroy at the same tick must stay hash-identical.
	private static void TestDestroyReferencedJoint()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody wheelOne = world.AddBody(.(0.0f, 4.0f), 1.0f, false, 0.0f);
		wheelOne.SetCircleShape(0.4f, 0.5f, 0.2f);
		Rigidbody wheelTwo = world.AddBody(.(2.0f, 4.0f), 1.0f, false, 0.0f);
		wheelTwo.SetCircleShape(0.4f, 0.5f, 0.2f);
		Rigidbody wheelThree = world.AddBody(.(4.0f, 4.0f), 1.0f, false, 0.0f);
		wheelThree.SetCircleShape(0.4f, 0.5f, 0.2f);

		JointId revoluteOne = world.AddRevoluteJoint(wheelOne.id, .(0.0f, 4.0f));
		JointId revoluteTwo = world.AddRevoluteJoint(wheelTwo.id, .(2.0f, 4.0f));
		JointId revoluteThree = world.AddRevoluteJoint(wheelThree.id, .(4.0f, 4.0f));

		JointId gearOneTwo = world.AddGearJoint(revoluteOne, revoluteTwo, 2.0f);
		JointId gearTwoThree = world.AddGearJoint(revoluteTwo, revoluteThree, 3.0f);
		world.SetAngularVelocity(wheelOne.id, 2.0f);
		world.Step(DeltaTime);

		world.DestroyJoint(revoluteTwo);
		world.Step(DeltaTime);

		Check(!world.IsJointValid(revoluteTwo), "the destroyed referenced joint is gone");
		Check(!world.IsJointValid(gearOneTwo), "the gear that named it is destroyed");
		Check(!world.IsJointValid(gearTwoThree), "the second gear that named it is destroyed");
		Check(world.IsJointValid(revoluteOne) && world.IsJointValid(revoluteThree),
			"unrelated joints survive the dependent destruction");
		Check(world.GetJointCount() == 2, scope $"only the two surviving revolutes remain ({world.GetJointCount()})");

		// Determinism: two identical worlds destroy the same reference at the same
		// tick and must remain bit-identical.
		PhysicsWorld first = scope .(0);
		PhysicsWorld second = scope .(0);
		BuildTrainScene(first);
		BuildTrainScene(second);
		for (int tick = 0; tick < 30; tick++)
		{
			first.Step(DeltaTime);
			second.Step(DeltaTime);
		}
		JointId firstMid = first.GetJointIdAtSlot(1);
		JointId secondMid = second.GetJointIdAtSlot(1);
		first.DestroyJoint(firstMid);
		second.DestroyJoint(secondMid);

		bool identical = true;
		for (int tick = 0; tick < 60; tick++)
		{
			first.Step(DeltaTime);
			second.Step(DeltaTime);
			if (first.ComputeStateHash() != second.ComputeStateHash())
				identical = false;
		}

		Check(first.GetJointCount() == second.GetJointCount() && first.GetJointCount() == 2,
			"dependent destruction leaves the same joint count in both worlds");
		Check(identical, "dependent destruction is deterministic across identical worlds");
	}

	// Bad authoring data is rejected without leaving a stale slot, and the queued
	// Create commands build the same pulley/gear a lockstep peer would.
	private static void TestValidationAndQueuedCreation()
	{
		PhysicsWorld world = scope .(0);
		world.useWorldBounds = false;

		Rigidbody bodyA = world.AddBody(.(0.0f, 4.0f), 1.0f, false, 0.0f);
		bodyA.SetCircleShape(0.3f, 0.4f, 0.2f);
		Rigidbody bodyB = world.AddBody(.(3.0f, 4.0f), 1.0f, false, 0.0f);
		bodyB.SetCircleShape(0.3f, 0.4f, 0.2f);
		Rigidbody bodyC = world.AddBody(.(6.0f, 4.0f), 1.0f, false, 0.0f);
		bodyC.SetCircleShape(0.3f, 0.4f, 0.2f);

		JointId revoluteA = world.AddRevoluteJoint(bodyA.id, .(0.0f, 4.0f));
		JointId revoluteB = world.AddRevoluteJoint(bodyB.id, .(3.0f, 4.0f));
		JointId revoluteC = world.AddRevoluteJoint(bodyC.id, .(6.0f, 4.0f));
		JointId distance = world.AddDistanceJoint(bodyA.id, .(0.0f, 6.0f), 2.0f);

		Check(!world.IsJointValid(world.AddGearJoint(revoluteA, JointId.Invalid, 1.0f)),
			"a gear with an invalid reference is rejected");
		Check(!world.IsJointValid(world.AddGearJoint(revoluteA, distance, 1.0f)),
			"a gear referencing a non-revolute/prismatic joint is rejected");
		Check(!world.IsJointValid(world.AddGearJoint(revoluteA, revoluteA, 1.0f)),
			"a gear referencing the same joint twice is rejected");
		Check(world.GetJointCount() == 4, "rejected gears leave no active joint behind");

		PulleyJointDef badPulley = PulleyJointDef.Default();
		badPulley.bodyA = bodyA.id;
		badPulley.bodyB = bodyB.id;
		badPulley.groundAnchorA = .(0.0f, 8.0f);
		badPulley.groundAnchorB = .(3.0f, 8.0f);
		badPulley.ratio = 0.0f;
		Check(!world.IsJointValid(world.AddPulleyJoint(badPulley)), "a pulley with a non-positive ratio is rejected");

		// Queued creation: the references already exist, so the gear command only
		// has to carry their JointIds. Both bodies sit exactly on the chosen body
		// anchors, so the local anchors are zero.
		PulleyJointDef pulleyDef = PulleyJointDef.Default();
		pulleyDef.bodyA = bodyA.id;
		pulleyDef.bodyB = bodyB.id;
		pulleyDef.groundAnchorA = .(0.0f, 8.0f);
		pulleyDef.groundAnchorB = .(3.0f, 8.0f);
		pulleyDef.ratio = 2.0f;
		JointId pulleyId = world.ReserveJointSlot();
		world.QueueCommand(PhysicsCommand.CreatePulleyJoint(pulleyDef, pulleyId, world.TickCount, 1));

		GearJointDef gearDef = GearJointDef.Default();
		gearDef.jointA = revoluteB;
		gearDef.jointB = revoluteC;
		gearDef.ratio = 1.5f;
		JointId gearId = world.ReserveJointSlot();
		world.QueueCommand(PhysicsCommand.CreateGearJoint(gearDef, gearId, world.TickCount, 2));

		world.Step(DeltaTime);

		Check(world.IsJointValid(pulleyId), "queued CreatePulleyJoint creates the joint");
		Check(world.IsJointValid(gearId), "queued CreateGearJoint creates the joint");

		PulleyJoint pulley;
		GearJoint gear;
		Check(world.TryGetPulleyJoint(pulleyId, out pulley) && Math.Abs(pulley.ratio - 2.0f) < 0.0001f,
			"the queued pulley carries its ratio");
		Check(world.TryGetGearJoint(gearId, out gear)
			&& gear.jointA == revoluteB && gear.jointB == revoluteC
			&& Math.Abs(gear.ratio - 1.5f) < 0.0001f,
			"the queued gear carries its reference JointIds and ratio");
	}

	// Snapshot -> run -> restore -> resimulate reproduces the uninterrupted state
	// bit for bit, and 0-worker vs 4-worker runs agree on every tick.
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
		Check(restored, "pulley/gear snapshot restores successfully");
		for (int tick = 0; tick < tickCount * 2; tick++)
			tested.Step(DeltaTime);

		Check(tested.TickCount == reference.TickCount,
			scope $"tick count round-trips ({tested.TickCount} vs {reference.TickCount})");
		Check(tested.ComputeStateHash() == reference.ComputeStateHash(),
			"restored pulley/gear world resimulates to the uninterrupted state hash");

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

		Check(identical, scope $"0-vs-4 worker pulley/gear hash parity for 300 ticks (first divergence {firstDivergence})");
		Check(single.GetJointCount() == quad.GetJointCount(), "both worker modes keep the same joint count");
	}

	// Deterministic mixed scene: a loaded pulley plus a revolute gear pair, a
	// prismatic gear pair and a three-wheel train, all producing live rows.
	private static void BuildMixedScene(PhysicsWorld world)
	{
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.(2.0f, 0.0f), 1.0f, true, 0.0f);
		floor.SetBoxShape(10.0f, 0.3f, 0.4f, 0.0f);

		Rigidbody counterweight = world.AddBody(.(0.0f, 5.0f), 1.0f, false, 1.0f);
		Rigidbody heavy = world.AddBody(.(4.0f, 0.7f), 2.0f, false, 1.0f);
		heavy.SetCircleShape(0.3f, 0.4f, 0.0f);
		world.AddPulleyJoint(counterweight.id, heavy.id,
			.(0.0f, 9.0f), .(4.0f, 9.0f), .(0.0f, 5.0f), .(4.0f, 0.7f), 3.0f);

		Rigidbody wheelOne = world.AddBody(.(8.0f, 4.0f), 1.0f, false, 0.0f);
		wheelOne.SetCircleShape(0.4f, 0.5f, 0.2f);
		Rigidbody wheelTwo = world.AddBody(.(10.0f, 4.0f), 1.0f, false, 0.0f);
		wheelTwo.SetCircleShape(0.4f, 0.5f, 0.2f);
		Rigidbody wheelThree = world.AddBody(.(12.0f, 4.0f), 1.0f, false, 0.0f);
		wheelThree.SetCircleShape(0.4f, 0.5f, 0.2f);
		JointId revoluteOne = world.AddRevoluteJoint(wheelOne.id, .(8.0f, 4.0f));
		JointId revoluteTwo = world.AddRevoluteJoint(wheelTwo.id, .(10.0f, 4.0f));
		JointId revoluteThree = world.AddRevoluteJoint(wheelThree.id, .(12.0f, 4.0f));
		world.AddGearJoint(revoluteOne, revoluteTwo, 2.0f);
		world.AddGearJoint(revoluteTwo, revoluteThree, 3.0f);
		world.SetAngularVelocity(wheelOne.id, 4.0f);

		Rigidbody sliderOne = world.AddBody(.(16.0f, 4.0f), 1.0f, false, 0.0f);
		sliderOne.SetBoxShape(0.3f, 0.2f, 0.3f, 0.0f);
		Rigidbody sliderTwo = world.AddBody(.(19.0f, 4.0f), 1.0f, false, 0.0f);
		sliderTwo.SetBoxShape(0.3f, 0.2f, 0.3f, 0.0f);
		JointId sliderJointOne = world.AddPrismaticJoint(sliderOne.id, .(16.0f, 4.0f), .(1.0f, 0.0f));
		JointId sliderJointTwo = world.AddPrismaticJoint(sliderTwo.id, .(19.0f, 4.0f), .(1.0f, 0.0f));
		world.AddGearJoint(sliderJointOne, sliderJointTwo, 1.5f);
		world.SetVelocity(sliderOne.id, .(1.0f, 0.0f));

		Rigidbody faller = world.AddBody(.(22.0f, 6.0f), 1.0f, false, 1.0f);
		faller.SetBoxShape(0.3f, 0.3f, 0.4f, 0.2f);

		// Four-body gear: each referenced revolute joins two dynamic bodies, so the
		// gear row weighs four distinct bodies and colors them as one block.
		Rigidbody armOne = world.AddBody(.(26.0f, 6.0f), 1.0f, false, 0.0f);
		armOne.SetBoxShape(0.4f, 0.1f, 0.4f, 0.0f);
		Rigidbody armTwo = world.AddBody(.(26.5f, 6.0f), 1.0f, false, 0.0f);
		armTwo.SetBoxShape(0.4f, 0.1f, 0.4f, 0.0f);
		Rigidbody armThree = world.AddBody(.(30.0f, 6.0f), 1.0f, false, 0.0f);
		armThree.SetBoxShape(0.4f, 0.1f, 0.4f, 0.0f);
		Rigidbody armFour = world.AddBody(.(30.5f, 6.0f), 1.0f, false, 0.0f);
		armFour.SetBoxShape(0.4f, 0.1f, 0.4f, 0.0f);
		JointId armHingeOne = world.AddRevoluteJoint(armOne.id, armTwo.id, .(26.25f, 6.0f));
		JointId armHingeTwo = world.AddRevoluteJoint(armThree.id, armFour.id, .(30.25f, 6.0f));
		world.AddGearJoint(armHingeOne, armHingeTwo, 1.0f);
		world.SetAngularVelocity(armOne.id, 2.0f);
	}

	// Same train scene used by the destruction determinism check. Slot order is
	// revoluteOne (0), revoluteTwo (1), revoluteThree (2), gearOneTwo (3),
	// gearTwoThree (4).
	private static void BuildTrainScene(PhysicsWorld world)
	{
		world.useWorldBounds = false;

		Rigidbody wheelOne = world.AddBody(.(0.0f, 4.0f), 1.0f, false, 0.0f);
		wheelOne.SetCircleShape(0.4f, 0.5f, 0.2f);
		Rigidbody wheelTwo = world.AddBody(.(2.0f, 4.0f), 1.0f, false, 0.0f);
		wheelTwo.SetCircleShape(0.4f, 0.5f, 0.2f);
		Rigidbody wheelThree = world.AddBody(.(4.0f, 4.0f), 1.0f, false, 0.0f);
		wheelThree.SetCircleShape(0.4f, 0.5f, 0.2f);

		JointId revoluteOne = world.AddRevoluteJoint(wheelOne.id, .(0.0f, 4.0f));
		JointId revoluteTwo = world.AddRevoluteJoint(wheelTwo.id, .(2.0f, 4.0f));
		JointId revoluteThree = world.AddRevoluteJoint(wheelThree.id, .(4.0f, 4.0f));
		world.AddGearJoint(revoluteOne, revoluteTwo, 2.0f);
		world.AddGearJoint(revoluteTwo, revoluteThree, 3.0f);
		world.SetAngularVelocity(wheelOne.id, 2.0f);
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
