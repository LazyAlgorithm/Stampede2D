using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;

namespace Example;

// Headless checks for live material/filter/sensor/combine controls.
// Run with `Example --test-material-controls`.
public static class MaterialControlTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestCombineTable();
		TestRestitutionRules();
		TestFrictionRules();
		TestLiveChanges();
		TestValidation();
		TestSleepNoOp();
		TestHashParity();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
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

	private static bool Near(float a, float b, float tolerance) => Math.Abs(a - b) <= tolerance;

	private static void StepN(PhysicsWorld world, int count)
	{
		for (int i = 0; i < count; i++)
			world.Step();
	}

	// Independent analytic value: priority Max > Multiply > Min > Average.
	private static float Expected(float a, CombineRule ra, float b, CombineRule rb)
	{
		if (ra == .Maximum || rb == .Maximum)
			return Math.Max(a, b);
		if (ra == .Multiply || rb == .Multiply)
			return a * b;
		if (ra == .Minimum || rb == .Minimum)
			return Math.Min(a, b);
		return (a + b) * 0.5f;
	}

	private static void TestCombineTable()
	{
		CombineRule[4] rules = .(.Average, .Minimum, .Multiply, .Maximum);
		bool all = true;
		for (CombineRule ra in rules)
			for (CombineRule rb in rules)
				if (!Near(CombineRules.Combine(0.3f, ra, 0.8f, rb), Expected(0.3f, ra, 0.8f, rb), 0.00001f)
					|| !Near(CombineRules.Combine(0.8f, rb, 0.3f, ra), Expected(0.3f, ra, 0.8f, rb), 0.00001f))
					all = false;
		Check(all, "all 16 rule pairs match analytic values in both orders");
		Check(Near(CombineRules.Combine(0.3f, .Average, 0.8f, .Average), 0.55f, 0.00001f), "average 0.55");
		Check(Near(CombineRules.Combine(0.3f, .Minimum, 0.8f, .Average), 0.3f, 0.00001f), "min beats average");
		Check(Near(CombineRules.Combine(0.3f, .Minimum, 0.8f, .Multiply), 0.24f, 0.00001f), "multiply beats min");
		Check(Near(CombineRules.Combine(0.3f, .Multiply, 0.8f, .Maximum), 0.8f, 0.00001f), "max beats multiply");
	}

	// A ball moving toward a static floor in zero gravity leaves at e * speed.
	private static float BounceSpeed(CombineRule ballRule, CombineRule floorRule)
	{
		PhysicsWorld world = scope .(0);
		world.gravity = .Zero;
		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), mass: 1.0f, isStatic: true);
		floor.AddBoxShape(20.0f, 1.0f, restitution: 0.2f);
		Rigidbody ball = world.AddBody(.(0.0f, 1.0f), mass: 1.0f);
		ball.AddCircleShape(0.5f, restitution: 0.8f);
		ball.SetRestitutionCombine(ballRule);
		floor.SetRestitutionCombine(floorRule);
		ball.velocity = .(0.0f, -5.0f);
		float best = 0.0f;
		for (int i = 0; i < 120; i++)
		{
			world.Step();
			best = Math.Max(best, ball.velocity.y);
		}
		return best;
	}

	private static void TestRestitutionRules()
	{
		Check(Near(BounceSpeed(.Average, .Average), 2.5f, 0.15f), "restitution average 0.5 -> 2.5 m/s");
		Check(Near(BounceSpeed(.Minimum, .Minimum), 1.0f, 0.15f), "restitution minimum 0.2 -> 1.0 m/s");
		Check(Near(BounceSpeed(.Multiply, .Multiply), 0.8f, 0.15f), "restitution multiply 0.16 -> 0.8 m/s");
		Check(Near(BounceSpeed(.Maximum, .Maximum), 4.0f, 0.15f), "restitution maximum 0.8 -> 4.0 m/s");
		Check(Near(BounceSpeed(.Average, .Maximum), 4.0f, 0.15f), "mixed rules: maximum wins over average");
		Check(Near(BounceSpeed(.Minimum, .Multiply), 0.8f, 0.15f), "mixed rules: multiply wins over minimum");
	}

	// A box sliding at v0 on a floor decelerates at mu * g (g = 10 here).
	private static float SlideLoss(CombineRule boxRule, CombineRule floorRule, float boxFriction, float floorFriction)
	{
		PhysicsWorld world = scope .(0);
		world.gravity = .(0.0f, -10.0f);
		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), mass: 1.0f, isStatic: true);
		floor.AddBoxShape(200.0f, 1.0f, restitution: 0.0f, friction: floorFriction);
		Rigidbody slider = world.AddBody(.(0.0f, 0.5f), mass: 1.0f);
		slider.AddBoxShape(1.0f, 1.0f, restitution: 0.0f, friction: boxFriction);
		slider.SetFrictionCombine(boxRule);
		floor.SetFrictionCombine(floorRule);
		StepN(world, 20);
		slider.velocity = .(10.0f, 0.0f);
		StepN(world, 30);
		return 10.0f - slider.velocity.x;
	}

	private static void TestFrictionRules()
	{
		// Box 0.2, floor 0.6, t = 0.5 s: loss = mu * 10 * 0.5 = 5 mu.
		Check(Near(SlideLoss(.Average, .Average, 0.2f, 0.6f), 2.0f, 0.3f), "friction average 0.4 -> loss 2.0");
		Check(Near(SlideLoss(.Minimum, .Minimum, 0.2f, 0.6f), 1.0f, 0.3f), "friction minimum 0.2 -> loss 1.0");
		Check(Near(SlideLoss(.Multiply, .Multiply, 0.2f, 0.6f), 0.6f, 0.3f), "friction multiply 0.12 -> loss 0.6");
		Check(Near(SlideLoss(.Maximum, .Maximum, 0.2f, 0.6f), 3.0f, 0.3f), "friction maximum 0.6 -> loss 3.0");
		Check(Near(SlideLoss(.Minimum, .Maximum, 0.2f, 0.6f), 3.0f, 0.3f), "mixed friction rules: maximum wins");
	}

	private static void TestLiveChanges()
	{
		// Friction change takes effect on the next step.
		{
			PhysicsWorld world = scope .(0);
			world.gravity = .(0.0f, -10.0f);
			Rigidbody floor = world.AddBody(.(0.0f, -0.5f), mass: 1.0f, isStatic: true);
			floor.AddBoxShape(400.0f, 1.0f, restitution: 0.0f, friction: 0.1f);
			Rigidbody slider = world.AddBody(.(0.0f, 0.5f), mass: 1.0f);
			slider.AddBoxShape(1.0f, 1.0f, restitution: 0.0f, friction: 0.1f);
			slider.SetFrictionCombine(.Maximum);
			StepN(world, 20);
			slider.velocity = .(20.0f, 0.0f);
			StepN(world, 30);
			float lossLow = 20.0f - slider.velocity.x;
			float before = slider.velocity.x;
			Check(slider.SetFriction(0.9f), "SetFriction accepted");
			StepN(world, 30);
			float lossHigh = before - slider.velocity.x;
			Check(Near(lossLow, 0.5f, 0.2f) && Near(lossHigh, 4.5f, 0.6f), "live friction change applies on the next steps");
		}

		// Sensor and filter changes turn a resting ball into a falling one.
		for (int mode = 0; mode < 2; mode++)
		{
			PhysicsWorld world = scope .(0);
			Rigidbody floor = world.AddBody(.(0.0f, -0.5f), mass: 1.0f, isStatic: true);
			floor.AddBoxShape(20.0f, 1.0f);
			Rigidbody ball = world.AddBody(.(0.0f, 0.6f), mass: 1.0f);
			ball.AddCircleShape(0.5f);
			StepN(world, 60);
			Check(ball.position.y > 0.4f, "ball rests before the change");
			if (mode == 0)
				Check(ball.SetSensor(true), "SetSensor accepted");
			else
				Check(ball.SetCollisionFilter(CollisionFilter(0x2, 0x4, 0)), "SetCollisionFilter accepted");
			StepN(world, 60);
			Check(ball.position.y < -1.0f, mode == 0 ? "sensor ball falls through" : "filtered ball falls through");
			if (mode == 0)
				ball.SetSensor(false);
			else
				ball.SetCollisionFilter(CollisionFilter.Default);
			Check(ball.position.y < 0.0f, "ball is below the floor top again (state sanity)");
		}

		// Group index still resolves (positive same group collides, negative does not).
		{
			PhysicsWorld world = scope .(0);
			Rigidbody floor = world.AddBody(.(0.0f, -0.5f), mass: 1.0f, isStatic: true);
			floor.AddBoxShape(20.0f, 1.0f);
			floor.SetCollisionFilter(CollisionFilter(0x1, 0x0, -3));
			Rigidbody ball = world.AddBody(.(0.0f, 0.6f), mass: 1.0f);
			ball.AddCircleShape(0.5f);
			ball.SetCollisionFilter(CollisionFilter(0x1, 0xFFFFFFFF, -3));
			StepN(world, 60);
			Check(ball.position.y < -1.0f, "negative shared group never collides");
			floor.SetCollisionFilter(CollisionFilter(0x1, 0x0, 3));
			ball.SetCollisionFilter(CollisionFilter(0x1, 0x0, 3));
			ball.position = .(0.0f, 0.6f);
			ball.velocity = .Zero;
			StepN(world, 60);
			Check(ball.position.y > 0.3f, "positive shared group collides despite zero masks");
		}
	}

	private static void TestValidation()
	{
		PhysicsWorld world = scope .(0);
		Rigidbody body = world.AddBody(.(0.0f, 0.0f), mass: 1.0f);
		ShapeId shape = body.AddCircleShape(0.5f, restitution: 0.3f, friction: 0.4f);
		Check(!body.SetShapeFriction(shape, -1.0f), "negative friction rejected");
		Check(!body.SetShapeFriction(shape, float.NaN), "NaN friction rejected");
		Check(!body.SetShapeRestitution(shape, float.PositiveInfinity), "infinite restitution rejected");
		Check(!body.SetShapeFrictionCombine(shape, (CombineRule)9), "out-of-range rule rejected");
		Check(!body.SetShapeFriction(ShapeId.Invalid, 0.5f), "invalid shape id rejected");
		Check(body.SetShapeFriction(shape, 0.0f) && body.SetShapeRestitution(shape, 0.0f), "zero values accepted");
		Check(body.SetShapeCollisionFilter(shape, CollisionFilter(0, 0, 0)), "unset filter normalizes to default");
		Check(body.SetShapeFriction(shape, 0.4f), "restore friction");
		Check(body.SetShapeRestitution(shape, 0.3f), "restore restitution");
		Check(body.SetShapeCollisionFilter(shape, CollisionFilter.Default), "restore filter");
		Rigidbody empty = world.AddBody(.(5.0f, 0.0f), mass: 1.0f);
		Check(!empty.SetFriction(0.5f), "body with no colliders returns false");
	}

	private static void TestSleepNoOp()
	{
		PhysicsWorld world = scope .(0);
		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), mass: 1.0f, isStatic: true);
		floor.AddBoxShape(20.0f, 1.0f);
		Rigidbody crate = world.AddBody(.(0.0f, 0.5f), mass: 1.0f);
		ShapeId shape = crate.AddBoxShape(1.0f, 1.0f, restitution: 0.0f, friction: 0.5f);
		StepN(world, 600);
		Check(crate.IsSleeping, "crate falls asleep");
		uint64 hash = world.ComputeStateHash();

		bool ok = crate.SetShapeFriction(shape, 0.5f) && crate.SetShapeRestitution(shape, 0.0f)
			&& crate.SetShapeCollisionFilter(shape, CollisionFilter.Default) && crate.SetShapeSensor(shape, false)
			&& crate.SetShapeFrictionCombine(shape, .Average) && crate.SetShapeRestitutionCombine(shape, .Average)
			&& crate.SetFriction(0.5f) && crate.SetCollisionFilter(CollisionFilter(0, 0, 0));
		Check(ok, "same-value setters succeed");
		Check(crate.IsSleeping, "same-value setters do not wake");
		Check(world.ComputeStateHash() == hash, "same-value setters leave the hash unchanged");

		Check(crate.SetShapeFriction(shape, 0.7f), "changed friction accepted");
		Check(!crate.IsSleeping, "changed value wakes the body");
		Check(world.ComputeStateHash() != hash, "changed value changes the hash");
	}

	private static uint64 RunScene(bool noOps, CombineRule rule, bool changeRule)
	{
		PhysicsWorld world = scope .(0);
		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), mass: 1.0f, isStatic: true);
		floor.AddBoxShape(60.0f, 1.0f);
		uint64 hash = 0;
		Rigidbody[8] bodies = .();
		ShapeId[8] shapes = .();
		for (int i = 0; i < 8; i++)
		{
			bodies[i] = world.AddBody(.(-3.0f + (float)i * 0.8f, 1.0f + (float)i), mass: 1.0f);
			shapes[i] = bodies[i].AddBoxShape(0.7f, 0.7f);
			if (changeRule)
				bodies[i].SetFrictionCombine(rule);
		}
		for (int tick = 0; tick < 300; tick++)
		{
			if (noOps)
			{
				for (int i = 0; i < 8; i++)
				{
					bodies[i].SetShapeFriction(shapes[i], 0.4f);
					bodies[i].SetShapeRestitution(shapes[i], 0.5f);
					bodies[i].SetShapeFrictionCombine(shapes[i], changeRule ? rule : .Average);
					bodies[i].SetShapeCollisionFilter(shapes[i], CollisionFilter.Default);
					bodies[i].SetShapeSensor(shapes[i], false);
				}
			}
			world.Step();
			hash = hash * 31 + world.ComputeStateHash();
		}
		return hash;
	}

	private static void TestHashParity()
	{
		Check(RunScene(false, .Average, false) == RunScene(true, .Average, false), "no-op setters keep the hash trace identical (default rules)");
		Check(RunScene(false, .Maximum, true) == RunScene(true, .Maximum, true), "no-op setters keep the hash trace identical (Maximum)");
		Check(RunScene(false, .Maximum, true) == RunScene(false, .Maximum, true), "rule scenes are deterministic");
		Check(RunScene(false, .Maximum, true) != RunScene(false, .Average, false), "a different rule changes the trace");
	}
}
