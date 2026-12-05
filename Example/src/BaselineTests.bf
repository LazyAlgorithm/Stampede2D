using System;
using System.Diagnostics;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Joints;

namespace Example;

// Fixed-scene roadmap baseline. The recorded geometries and limits are in budgets.json.
public static class BaselineTests
{
	private const float Dt = 1.0f / 60.0f;
	private const int StackCount = 20;
	private const int WarmupTicks = 240;
	private const int SampleTicks = 1200;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;
		SolverSettings defaults = .();
		SolverSettings highQuality = SolverSettings.HighQuality;
		Check(defaults.subSteps == 1 && defaults.velocityIterations == 8 && defaults.positionIterations == 3,
			"default profile keeps the frozen solver schedule");
		Check(highQuality.subSteps == 4 && highQuality.velocityIterations == 8 && highQuality.positionIterations == 3,
			"higher-quality profile uses four substeps at the frozen iteration counts");
		for (SolverSettings settings in SolverSettings[4](defaults, .() { subSteps = 2 }, highQuality, .() { subSteps = 8 }))
		{
			Console.WriteLine(scope $"baseline substeps={settings.subSteps}");
			ContinuousWall(settings);
			Column(settings);
			WeldChain(settings);
			LiveContacts(settings);
		}
		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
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

	private static PhysicsWorld NewWorld(SolverSettings settings)
	{
		PhysicsWorld world = new .(0);
		world.useWorldBounds = false;
		Check(world.SetSolverSettings(settings), "baseline profile accepted");
		return world;
	}

	private static void ContinuousWall(SolverSettings settings)
	{
		PhysicsWorld world = NewWorld(settings);
		defer delete world;
		world.gravity = .Zero;
		world.AddBody(.(1, 0), isStatic: true).AddBoxShape(0.1f, 4.0f, restitution: 0, friction: 0);
		Rigidbody projectile = world.AddBody(.Zero, mass: 1.0f);
		projectile.AddCircleShape(0.1f, restitution: 0, friction: 0);
		const float speed = 100.0f;
		projectile.velocity = .(speed, 0);

		// The wall front is x=0.95, so a radius-0.1 circle first touches at x=0.85.
		// In this one-dimensional undamped fixture, clipped travel / speed gives TOI.
		const float contactX = 0.85f;
		const float initialEnergy = 0.5f * speed * speed;
		float separation = 0;
		float peakEnergyGain = 0;
		bool held = true;
		for (int tick = 0; tick < 60; tick++)
		{
			world.Step(Dt);
			float x = projectile.position.x;
			if (tick == 0)
				separation = contactX - x;
			float spin = projectile.angularVelocity;
			float energy = 0.5f * (projectile.mass * projectile.velocity.LengthSquared + projectile.inertia * spin * spin);
			peakEnergyGain = Math.Max(peakEnergyGain, (energy - initialEnergy) / initialEnergy);
			held &= Math.Abs(x) <= float.MaxValue && x < 0.95f && energy <= initialEnergy * 1.001f;
		}
		float toiError = Math.Abs(separation) / speed;
		Console.WriteLine(scope $"  CCD separation={separation:0.000000} m TOI error={toiError:0.000000000} s peak energy gain={peakEnergyGain:0.000000} fraction");
		Check(Math.Abs(separation) <= 0.015f && toiError <= 0.00015f, "CCD separation and analytic TOI tolerances");
		Check(held && peakEnergyGain <= 0.001f, "CCD stays in front of the wall and does not add energy");
	}

	private static void AddFloor(PhysicsWorld world)
	{
		world.AddBody(.(0, -0.5f), isStatic: true).AddBoxShape(100, 1, restitution: 0, friction: 0.6f);
	}

	private static Rigidbody AddBox(PhysicsWorld world, Vector2D position)
	{
		Rigidbody crate = world.AddBody(position, mass: 1.0f);
		crate.AddBoxShape(1, 1, restitution: 0, friction: 0.6f);
		return crate;
	}

	private static void Column(SolverSettings settings)
	{
		PhysicsWorld world = NewWorld(settings);
		defer delete world;
		AddFloor(world);
		Rigidbody[StackCount] boxes = default;
		for (int i = 0; i < boxes.Count; i++)
			boxes[i] = AddBox(world, .(0, 0.5f + i));

		float minY = float.MaxValue;
		bool finite = true;
		for (int tick = 0; tick < 900; tick++)
		{
			world.Step(Dt);
			for (Rigidbody crate in boxes)
			{
				Vector2D position = crate.position;
				finite &= Math.Abs(position.x) <= float.MaxValue && Math.Abs(position.y) <= float.MaxValue;
				minY = Math.Min(minY, position.y);
			}
		}

		float drift = 0;
		float sag = 0;
		int asleep = 0;
		for (int i = 0; i < boxes.Count; i++)
		{
			Vector2D position = boxes[i].position;
			drift = Math.Max(drift, Math.Abs(position.x));
			sag = Math.Max(sag, 0.5f + i - position.y);
			if (world.BodySleepOperation(boxes[i].id, 2))
				asleep++;
		}
		bool standing = drift < 0.1f && sag < 0.3f && asleep == StackCount;
		Console.WriteLine(scope $"  column20 drift={drift:0.000000} m sag={sag:0.000000} m minY={minY:0.000000} m asleep={asleep}/{StackCount} standing={standing}");
		Check(finite && minY >= 0.25f, "column bodies remain finite and above the floor");
		Check(standing, "column meets the standing budget");
	}

	private static float AnchorError(PhysicsWorld world, JointId joint)
	{
		if (!world.TryGetJointWorldAnchors(joint, let a, let b))
			return float.MaxValue;
		return (b - a).Length;
	}

	private static void WeldChain(SolverSettings settings)
	{
		PhysicsWorld world = NewWorld(settings);
		defer delete world;
		Rigidbody pivot = world.AddBody(.(0, 4), isStatic: true);
		pivot.AddBoxShape(0.2f, 0.2f, restitution: 0, friction: 0.5f);
		Rigidbody light = world.AddBody(.(0.5f, 4), mass: 0.1f);
		light.AddBoxShape(0.4f, 0.2f, restitution: 0, friction: 0.5f);
		Rigidbody heavy = world.AddBody(.(1, 4), mass: 10);
		heavy.AddBoxShape(0.4f, 0.2f, restitution: 0, friction: 0.5f);
		JointId inner = world.AddWeldJoint(pivot.id, light.id, .(0.25f, 4));
		JointId outer = world.AddWeldJoint(light.id, heavy.id, .(0.75f, 4));

		float error = 0;
		float angle = 0;
		float sag = 0;
		float peakError = 0;
		float peakAngle = 0;
		float peakSag = 0;
		bool bounded = true;
		for (int tick = 0; tick < 720; tick++)
		{
			world.Step(Dt);
			error = Math.Max(AnchorError(world, inner), AnchorError(world, outer));
			angle = Math.Max(Math.Abs(light.rotation), Math.Abs(heavy.rotation - light.rotation));
			sag = 4.0f - heavy.position.y;
			peakError = Math.Max(peakError, error);
			peakAngle = Math.Max(peakAngle, angle);
			peakSag = Math.Max(peakSag, sag);
			bounded &= error < 0.4f && angle < 3.14159265f && sag < 1.0f && Math.Abs(sag) <= float.MaxValue;
		}
		bool meetsAccuracy = error <= 0.003f && angle <= 0.003f;
		Console.WriteLine(scope $"  weld final/peak error={error:0.000000}/{peakError:0.000000} m angle={angle:0.000000}/{peakAngle:0.000000} rad sag={sag:0.000000}/{peakSag:0.000000} m meetsAccuracy={meetsAccuracy}");
		Check(bounded, "light link retains the heavy link within the baseline bounds");
		Check(meetsAccuracy, "the 100:1 weld stays within 3 mm and 3 mrad at the end of the run");
	}

	private static void LiveContacts(SolverSettings settings)
	{
		PhysicsWorld world = NewWorld(settings);
		defer delete world;
		AddFloor(world);
		for (int i = 0; i < StackCount; i++)
			AddBox(world, .(-19 + 2 * i, 0.5f)).SetAllowSleep(false);
		for (int tick = 0; tick < WarmupTicks; tick++)
			world.Step(Dt);

		int capacity = world.GetReusableBufferCapacity();
		Stopwatch watch = scope .();
		double[3] rates = default;
		for (int sample = 0; sample < rates.Count; sample++)
		{
			watch.Restart();
			for (int tick = 0; tick < SampleTicks; tick++)
				world.Step(Dt);
			watch.Stop();
			rates[sample] = SampleTicks * 1000000.0 / watch.ElapsedMicroseconds;
		}
		double median = Math.Max(Math.Min(rates[0], rates[1]), Math.Min(Math.Max(rates[0], rates[1]), rates[2]));
		int allocations = -1;
#if BF_PLATFORM_LINUX
		HeapCounter.Start();
		for (int tick = 0; tick < SampleTicks; tick++)
			world.Step(Dt);
		HeapCounter.Stop();
		allocations = HeapCounter.Allocations;
#endif
		int growth = world.GetReusableBufferCapacity() - capacity;
		int constraints = world.GetSolverConstraintCount();
		Console.WriteLine(scope $"  contacts rates={rates[0]:0.0}/{rates[1]:0.0}/{rates[2]:0.0} median={median:0.0} steps/s medianStep={1000000.0 / median:0.000} us allocations={allocations} capacityGrowth={growth} constraints={constraints}");
		Check(constraints >= StackCount && growth == 0, "live contacts and stable reusable capacity");
		let extensionBytes = world.GetMemoryStats().ExtensionBytes;
		Console.WriteLine(scope $"  disabled extension reserved bytes={extensionBytes}");
		Check(extensionBytes == 0, "rigid-only worlds reserve zero extension bytes");
		Check(median >= 600 && median <= double.MaxValue, "live contact throughput budget");
#if BF_PLATFORM_LINUX
		Check(allocations == 0, "Linux steady-state heap audit recorded zero allocations");
#endif
	}
}
