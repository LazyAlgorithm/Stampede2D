using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Example;

// Headless runner for tools/platform_evidence.py (no raylib, so it builds on every
// target). A path argument checks the golden file. No argument prints the golden
// hashes, a jointed scene, an FNV of its SaveState bytes and each behaviour
// suite's "suite <name> exit <code>" line (Beef's wasm main
// forwards no arguments, so one plain run has to cover everything).
class Program
{
	public static int Main(String[] args)
	{
		if (args.Count > 0)
			return DeterminismTests.GoldenHash(true, args[0]) | PortabilityTests.Run();
		int goldenResult = DeterminismTests.GoldenHash(false, default);
		int replayResult = CheckpointTests.Run();
		Console.WriteLine(scope $"suite checkpoint exit {replayResult}");

		PhysicsWorld world = scope .(0);
		List<Rigidbody> bodies = scope .();
		DeterminismTests.BuildStressScene(world, bodies, 512);
		AddJoints(world, bodies);
		for (int tick = 1; tick <= 600; tick++)
		{
			world.Step(PhysicsSettings.DeltaTime);
			if ((tick % 100) == 0)
				Console.WriteLine(scope $"joints {tick} 0x{world.ComputeStateHash():X16}");
		}

		List<uint8> state = scope .();
		state.Count = world.StateSize;
		world.SaveState(Span<uint8>(state.Ptr, state.Count));
		uint64 hash = PhysicsMath.FnvOffsetBasis;
		for (let value in state)
			hash = PhysicsMath.Fnv1aHash(hash, value);
		Console.WriteLine(scope $"state bytes {state.Count} 0x{hash:X16}");
		return goldenResult | replayResult | RunSuites();
	}

	private static int RunSuites()
	{
		int failed = 0;
		mixin Suite(StringView name, int code)
		{
			Console.WriteLine(scope $"suite {name} exit {code}");
			if (code != 0)
				failed = 1;
		}
		Suite!("portability", PortabilityTests.Run());
		Suite!("hosting", HostingTests.Run());
		Suite!("mt-parity", MTParityTests.Run());
		Suite!("ccd", ContinuousTests.Run());
		Suite!("solver-fixtures", SolverFixtureTests.Run());
		return failed;
	}

	// Every joint type once per block of bodies, four blocks.
	private static void AddJoints(PhysicsWorld world, List<Rigidbody> bodies)
	{
		for (int block = 0; block < 4; block++)
		{
			int next = block * 64;
			Rigidbody a = default;
			Rigidbody b = default;
			Vector2D mid = default;

			mixin Pair()
			{
				a = bodies[next];
				b = bodies[next + 1];
				next += 2;
				mid = (a.position + b.position) * 0.5f;
			}

			Pair!();
			Check(world.AddDistanceJoint(a.id, b.id, a.position, b.position));
			Pair!();
			Check(world.AddSpringJoint(a.id, b.id, a.position, b.position, 1.0f, 3.0f, 0.3f));
			Pair!();
			JointId hinge = world.AddRevoluteJoint(a.id, b.id, mid);
			Check(hinge);
			Pair!();
			JointId slider = world.AddPrismaticJoint(a.id, b.id, mid, .(0.6f, 0.8f));
			Check(slider);
			Check(world.AddGearJoint(hinge, slider, 1.5f));
			Pair!();
			Check(world.AddWheelJoint(a.id, b.id, mid, .(0.0f, 1.0f)));
			Pair!();
			Check(world.AddWeldJoint(a.id, b.id, mid));
			Pair!();
			Check(world.AddFrictionJoint(a.id, b.id, mid, 5.0f, 2.0f));
			Pair!();
			Check(world.AddMotorJoint(a.id, b.id, .(1.0f, 0.5f), 0.7f, 20.0f, 5.0f));
			Pair!();
			Check(world.AddRatchetJoint(a.id, b.id, 0.3f, 0.1f));
			Pair!();
			Check(world.AddMouseJoint(a.id, a.position + .(2.0f, 3.0f)));

			Pair!();
			PulleyJointDef pulley = .Default();
			pulley.bodyA = a.id;
			pulley.bodyB = b.id;
			pulley.groundAnchorA = a.position + .(0.0f, 3.0f);
			pulley.groundAnchorB = b.position + .(0.0f, 3.0f);
			pulley.ratio = 1.3f;
			Check(world.AddPulleyJoint(pulley));

			Pair!();
			GrooveJointDef groove = .Default();
			groove.bodyA = a.id;
			groove.bodyB = b.id;
			groove.localGrooveB = .(0.9f, 0.4f);
			Check(world.AddGrooveJoint(groove));

			Pair!();
			GenericJointDef generic = .Default();
			generic.bodyA = a.id;
			generic.bodyB = b.id;
			generic.angular.stiffness = 4.0f;
			generic.angular.damping = 0.5f;
			Check(world.AddGenericJoint(generic));
		}
	}

	private static void Check(JointId joint)
	{
		if (!joint.IsValid)
			Runtime.FatalError("golden: joint refused");
	}
}
