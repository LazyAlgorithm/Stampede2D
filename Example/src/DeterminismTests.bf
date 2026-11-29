using System;
using System.Collections;
using _2DPhysics;
using _2DPhysics.Bodies;
using _2DPhysics.Globals;

namespace Example;

// Headless checks for the tick-stamped command queue, the state hasher and
// snapshot rollback. Run with `Example --test-determinism-basic`; no window is
// created.
public static class DeterminismTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		TestCommandArrivalOrder();
		TestSnapshotRollback();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// Two worlds are built identically, the same commands are enqueued in order
	// in one and in a shuffled arrival order in the other, and both must produce
	// the same state hash after stepping.
	private static void TestCommandArrivalOrder()
	{
		PhysicsWorld worldA = scope .();
		PhysicsWorld worldB = scope .();
		List<BodyId> bodiesA = scope .();
		List<BodyId> bodiesB = scope .();

		BuildScene(worldA, bodiesA);
		BuildScene(worldB, bodiesB);

		uint64 initialHashA = worldA.ComputeStateHash();
		uint64 initialHashB = worldB.ComputeStateHash();
		Check(initialHashA == initialHashB, "identical scenes start with identical hashes");
		Check(initialHashA != 0, "state hash is non-zero");

		List<PhysicsCommand> commands = scope .();
		BuildCommands(bodiesA, commands);
		Check(commands.Count == 12, "command sequence has twelve entries");

		for (int i = 0; i < commands.Count; i++)
			worldA.QueueCommand(commands[i]);

		// Same commands, same (targetTick, sequenceId) tags, shuffled arrival.
		// Stride 5 is coprime with 12, so this visits every entry exactly once.
		int count = commands.Count;
		for (int k = 0; k < count; k++)
		{
			int index = (3 + k * 5) % count;
			worldB.QueueCommand(commands[index]);
		}

		Check(worldA.GetPendingCommandCount() == count, "world A buffered every command");
		Check(worldB.GetPendingCommandCount() == count, "world B buffered every command");

		for (int tick = 0; tick < 120; tick++)
		{
			worldA.Step(PhysicsSettings.DeltaTime);
			worldB.Step(PhysicsSettings.DeltaTime);
		}

		Check(worldA.TickCount == 120, "world A advanced 120 ticks");
		Check(worldB.TickCount == 120, "world B advanced 120 ticks");
		Check(worldA.GetPendingCommandCount() == 0, "world A applied all commands");
		Check(worldB.GetPendingCommandCount() == 0, "world B applied all commands");

		uint64 hashA = worldA.ComputeStateHash();
		uint64 hashB = worldB.ComputeStateHash();
		Check(hashA == hashB, "shuffled command arrival produces an identical state hash");
		Check(hashA != initialHashA, "commands and simulation changed the state");
	}

	// Save, simulate 120 ticks, restore, and simulate the same 120 ticks again:
	// the hash after round two must match the first run bit-for-bit.
	private static void TestSnapshotRollback()
	{
		PhysicsWorld world = scope .();
		List<BodyId> bodies = scope .();
		BuildScene(world, bodies);

		for (int tick = 0; tick < 10; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		uint64 hashAtSave = world.ComputeStateHash();
		world.SaveSnapshot();

		for (int tick = 0; tick < 120; tick++)
			world.Step(PhysicsSettings.DeltaTime);
		uint64 hashAfterFirstRun = world.ComputeStateHash();

		Check(world.RestoreSnapshot(), "snapshot restores successfully");
		Check(world.TickCount == 10, "snapshot restores the tick count");
		Check(world.ComputeStateHash() == hashAtSave, "restored state hashes identically");

		for (int tick = 0; tick < 120; tick++)
			world.Step(PhysicsSettings.DeltaTime);

		Check(world.TickCount == 130, "restored world advances to the same tick");
		Check(world.ComputeStateHash() == hashAfterFirstRun, "post-restore simulation is bit-identical");
	}

	// Static floor plus two circles and two boxes with different masses, radii
	// and initial velocities. bodyIds receives the dynamic bodies in slot order.
	private static void BuildScene(PhysicsWorld world, List<BodyId> bodyIds)
	{
		world.useWorldBounds = false;

		Rigidbody floor = world.AddBody(.(0.0f, -0.5f), mass: 0.0f, isStatic: true);
		floor.SetBoxShape(20.0f, 1.0f, restitution: 0.1f, friction: 0.6f);

		Rigidbody circleA = world.AddBody(.(-0.6f, 2.5f), mass: 1.0f);
		circleA.SetCircleShape(0.5f, restitution: 0.3f, friction: 0.5f);
		circleA.velocity = .(0.75f, 0.0f);
		bodyIds.Add(circleA.id);

		Rigidbody circleB = world.AddBody(.(0.0f, 4.0f), mass: 2.0f);
		circleB.SetCircleShape(0.4f, restitution: 0.2f, friction: 0.4f);
		bodyIds.Add(circleB.id);

		Rigidbody boxA = world.AddBody(.(0.6f, 5.5f), mass: 1.5f);
		boxA.SetBoxShape(0.8f, 0.6f, restitution: 0.1f, friction: 0.4f);
		boxA.angularVelocity = 1.25f;
		bodyIds.Add(boxA.id);

		Rigidbody boxB = world.AddBody(.(-0.3f, 7.0f), mass: 1.0f);
		boxB.SetBoxShape(0.7f, 0.7f, restitution: 0.1f, friction: 0.4f);
		bodyIds.Add(boxB.id);
	}

	// A fixed command script. Every entry carries an explicit (targetTick,
	// sequenceId) so the same sequence can be replayed in any arrival order.
	private static void BuildCommands(List<BodyId> bodies, List<PhysicsCommand> commands)
	{
		commands.Add(PhysicsCommand.SetVelocity(bodies[1], .(1.25f, -0.5f), 2, 1));
		commands.Add(PhysicsCommand.ApplyImpulse(bodies[2], .(-0.8f, 0.4f), 2, 2));
		commands.Add(PhysicsCommand.ApplyForce(bodies[3], .(3.0f, 0.0f), 3, 3));
		commands.Add(PhysicsCommand.ApplyTorque(bodies[2], 1.5f, 3, 4));
		commands.Add(PhysicsCommand.SetPosition(bodies[0], .(-1.0f, 2.5f), 4, 5));
		commands.Add(PhysicsCommand.SetAngularVelocity(bodies[3], 2.0f, 4, 6));
		commands.Add(PhysicsCommand.ApplyImpulse(bodies[1], .(0.3f, 0.2f), 5, 7));
		commands.Add(PhysicsCommand.ApplyAngularImpulse(bodies[0], 0.5f, 5, 8));
		commands.Add(PhysicsCommand.SetMass(bodies[2], 2.5f, 6, 9));
		commands.Add(PhysicsCommand.SetGravityScale(bodies[1], 1.5f, 6, 10));
		commands.Add(PhysicsCommand.ApplyForceAtPoint(bodies[3], .(1.0f, 0.0f), .(0.0f, 1.0f), 7, 11));
		commands.Add(PhysicsCommand.SetLinearDamping(bodies[2], 0.2f, 7, 12));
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
