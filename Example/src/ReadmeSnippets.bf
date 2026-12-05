using System;
using System.Collections;
using System.IO;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;
using Stampede2D.Joints;
using Stampede2D.Ropes;

#pragma warning disable 168 // the snippets assign results they never read

namespace Example;

// Every ```beef block of README.md and docs/api-stability.md, verbatim, plus the setup each one assumes. The build
// compiles them; --test-readme-snippets runs them and checks both documents still match.
public static class ReadmeSnippets
{
	class Program
	{
		public static int Main(String[] args)
		{
			PhysicsWorld world = scope .();

			// The world defaults to a solid 16 x 12 m boundary. Disable it or call
			// SetWorldBounds(width, height) if your play area is larger.
			world.useWorldBounds = false;

			// Static ground box, centered on the origin: 20 m wide, 1 m tall.
			Rigidbody ground = world.AddBody(.Zero, isStatic: true);
			ground.AddBoxShape(20.0f, 1.0f);

			// Dynamic ball that falls onto it.
			Rigidbody ball = world.AddBody(.(0.0f, 10.0f), 1.0f);
			ball.SetCircleShape(0.5f, restitution: 0.6f, friction: 0.4f);

			for (int i = 0; i < 300; i++)
				world.Step(1.0f / 60.0f);

			Console.WriteLine(scope $"ball: {ball.position.x}, {ball.position.y}");
			return 0;
		}
	}

	static void Snippet3()
	{
		PhysicsWorld world = scope .();
		Rigidbody ball = world.AddBody(.(0.0f, 5.0f), 1.0f);
		ball.SetCircleShape(0.5f);
		float alpha = world.Alpha; // 0..1 between ticks; meaningful while Simulate() is running

		Vector2D position;
		float rotation;
		if (ball.TryGetRenderTransform(alpha, out position, out rotation))
		{
			// Draw the body at `position` with `rotation` radians.
		}
	}

	static void Snippet4()
	{
		PhysicsWorld world = scope .();
		Rigidbody ball = world.AddBody(.(0.0f, 5.0f), 1.0f);
		ball.SetCircleShape(0.5f);
		float frameSeconds = 0.05f;
		FixedStepAccumulator clock = .();
		int32 steps = clock.Advance(frameSeconds);
		for (int i < steps)
			world.Step(clock.stepTime);
		BodyTransform pose;
		ball.GetInterpolatedPose(clock.Alpha, out pose);
	}

	static void Snippet5()
	{
		PhysicsWorld world = scope .();
		Rigidbody body = world.AddBody(.(0.0f, 3.0f), 2.0f);
		body.AddCircleShape(0.3f, offset: .(-0.5f, 0.0f));
		body.AddBoxShape(1.0f, 0.2f);

		// Placed with a centre and local angle: circle, box, capsule (along local +X) or polygon.
		ColliderSettings settings = .();
		settings.friction = 0.8f;
		ShapeId arm = world.AddCollider(body.id, ColliderDesc.Capsule(0.4f, 0.1f), .(0.0f, 0.5f), settings,
			localAngle: Math.PI_f * 0.5f);
		ShapeId first = world.GetColliderShape(body.id, 0);

		// Convex hull of up to 64 points, optionally with rounded corners.
		Vector2D[4] points = .(.(-0.5f, 0.0f), .(0.5f, 0.0f), .(0.3f, 0.6f), .(-0.3f, 0.6f));
		PolygonShape hull;
		if (PolygonShape.FromPoints(points, out hull, radius: 0.05f))
			body.AddPolygonShape(hull);

		// Terrain: a chain of segments, one- or two-sided.
		Rigidbody terrain = world.AddBody(.Zero, isStatic: true);
		Vector2D[3] ridge = .(.(-10.0f, 0.0f), .(0.0f, 1.0f), .(10.0f, 0.0f));
		terrain.AddChainShape(ridge, isTwoSided: true);

		// Live material and filter edits, per collider or (SetBody*) for every collider.
		world.SetShapeFriction(arm, 0.2f);
		world.SetBodyRestitution(body.id, 0.5f);
		world.SetShapeFrictionCombine(arm, .Maximum); // Maximum > Multiply > Minimum > Average
		world.SetBodyCollisionFilter(body.id, .(0x0004, 0xFFFFFFFF));
		world.RemoveShape(first);
	}

	static void Snippet6()
	{
		PhysicsWorld world = scope .();
		Rigidbody body = world.AddBody(.(0.0f, 3.0f), 1.0f);
		body.AddBoxShape(1.0f, 1.0f);
		world.SetMotion(body.id, .Kinematic);   // .Static, .Kinematic or .Dynamic; clears velocity and forces
		world.SetKinematicTarget(body.id, .(2.0f, 1.0f), 0.0f);
		world.SetMotion(body.id, .Dynamic);

		world.SetMassProperties(body.id, 3.0f, .(0.0f, -0.1f), 0.5f); // mass, centre of mass, inertia
		world.SetLinearDamping(body.id, 0.1f);
		world.SetAngularDamping(body.id, 0.0f);  // the default is 0.5
		world.SetSpeedLimits(body.id, 50.0f, 20.0f);
		world.SetFreezeRotation(body.id, true);
		world.SetContinuous(body.id, true);      // also sweep against other dynamic bodies

		world.SetAllowSleep(body.id, false);
		world.SetAllowSleep(body.id, true);
		world.SleepBody(body.id);
		world.WakeBody(body.id);

		// Tokens are nonzero uint32 identities that are never reused.
		uint32 token = world.GetBodyToken(body.id);
		BodyId found;
		world.TryGetBodyId(token, out found);
		BodyStatus2D status;
		world.TryGetBodyStatus(found, out status);
		world.TryDestroyBody(found);             // false for a stale handle
	}

	static void Snippet7()
	{
		PhysicsWorld world = scope .();
		Rigidbody body = world.AddBody(.(0.0f, 3.0f), 1.0f);
		body.AddBoxShape(1.0f, 1.0f);
		ShapeId shapeA = world.GetColliderShape(body.id, 0);
		ShapeId shapeB = body.AddCircleShape(0.2f, offset: .(2.0f, 0.0f));
		RayHit[16] hits = default;
		Span<RayHit> span = .(&hits[0], hits.Count);

		RayHit closest = .();
		if (world.Raycast(.(0.0f, 5.0f), .(0.0f, -1.0f), 20.0f, ref closest) == 1)
			Console.WriteLine(scope $"hit body {closest.bodyToken} at {closest.distance} m");

		int along = world.RaycastAll(.(-10.0f, 1.0f), .(1.0f, 0.0f), 20.0f, span, mask: 0x0001);
		int cast = world.QueryShape(ColliderDesc.Circle(0.5f), .(0.0f, 5.0f), 0.0f, .(0.0f, -1.0f), 10.0f, span);
		int under = world.OverlapPoint(.(0.0f, 0.5f), span, sensors: true);
		int inside = world.OverlapAABB(.(.(-1.0f, -1.0f), .(1.0f, 1.0f)), span);

		Vector2D nearest;
		world.ClosestPoint(shapeA, .(3.0f, 3.0f), out nearest);
		ShapeDistance gap;
		world.Distance(shapeA, shapeB, out gap); // negative distance = penetration depth
	}

	static void Snippet8()
	{
		PhysicsWorld world = scope .();
		Rigidbody body = world.AddBody(.(0.0f, 3.0f), 1.0f);
		body.AddBoxShape(1.0f, 1.0f);
		ShapeId shape = world.GetColliderShape(body.id, 0);
		BodyId bodyA = body.id;
		Rigidbody other = world.AddBody(.(0.0f, 4.0f), 1.0f);
		other.AddBoxShape(1.0f, 1.0f);
		BodyId bodyB = other.id;
		world.SetShapeContactEvents(shape, true, forceThreshold: 10.0f);
		world.Step(1.0f / 60.0f);

		Contact2D[64] contacts = default;
		int contactCount = world.Contacts(.(&contacts[0], contacts.Count)); // points with impulses
		ContactForceEvent[16] forces = default;
		int forceCount = world.ContactForceEvents(.(&forces[0], forces.Count));
		PairEvent[64] pairs = default;
		int pairCount = world.PairEvents(.(&pairs[0], pairs.Count));       // started / stopped touching

		uint32 token = world.GetBodyToken(bodyA);
		bool touching = world.PairTouching(token, world.GetBodyToken(bodyB), sensor: false);

		// Between steps, without integrating: refresh query data, re-detect contacts, list peers.
		world.PrepareQueries();
		world.RefreshContacts();
		uint32[8] peers = default;
		int peerCount = world.ProbeBodyContacts(token, .(&peers[0], peers.Count));
	}

	static void Snippet9()
	{
		PhysicsWorld world = scope .();
		// Explicit mass: shared across the body's shapes by area * density.
		Rigidbody crate = world.AddBody(.(0.0f, 4.0f), mass: 8.0f);
		crate.AddBoxShape(1.0f, 1.0f);                  // density defaults to 1.0

		// Density-derived mass: total mass = sum(shape area * density).
		Rigidbody ball = world.AddBody(.(2.0f, 4.0f), computeMassFromDensity: true);
		ShapeId shell = ball.AddCircleShape(0.5f, density: 2.5f);
		Console.WriteLine(ball.mass);                   // pi * 0.5^2 * 2.5

		world.SetShapeDensity(shell, 4.0f);              // applies now; wakes the body if the value changes
		ball.mass = 3.0f;                                // explicit; leaves density mode
		ball.SetMassFromDensity();                       // re-derive from the shapes
	}

	static void Snippet10()
	{
		PhysicsWorld world = scope .();
		Rigidbody body = world.AddBody(.(0.0f, 3.0f), 1.0f);
		body.AddBoxShape(1.0f, 1.0f);
		world.gravity = .(0.0f, -9.81f);    // any direction; this is the default
		body.gravityMultiplier = 0.25f;     // alias of gravityScale; 0 = weightless, negative flips
	}

	static void Snippet11()
	{
		PhysicsWorld world = scope .();
		world.fixedDeltaTime = 1.0f / 120.0f;  // or: world.tickRate = 120.0f
		world.Step();                           // uses the world timestep
		world.Step(1.0f / 60.0f);               // explicit delta still works
	}

	static void Snippet12()
	{
		PhysicsWorld world = scope .();

		Rigidbody anchor = world.AddBody(.(0.0f, 6.0f), isStatic: true);
		anchor.AddBoxShape(0.4f, 0.4f);

		Rigidbody plank = world.AddBody(.(2.0f, 6.0f), 1.0f);
		plank.AddBoxShape(1.0f, 0.2f, restitution: 0.1f, friction: 0.6f);

		// Hinge at the plank's left edge.
		JointId hinge = world.AddRevoluteJoint(anchor.id, plank.id, .(1.5f, 6.0f));

		// Optional motor and angular limits (radians).
		world.SetJointMotor(hinge, true, speed: 2.0f, maxMagnitude: 40.0f);
		world.SetJointLimits(hinge, true, lower: -1.0f, upper: 1.0f);

		// A soft spring between two bodies, anchored at world points.
		world.AddSpringJoint(anchor.id, plank.id, .(0.0f, 6.0f), .(2.0f, 6.0f),
			restLength: 1.5f, frequency: 4.0f, dampingRatio: 0.7f);

		// Breakable weld: it snaps once the reaction force or torque exceeds a threshold.
		JointId weld = world.AddWeldJoint(anchor.id, plank.id, .(1.5f, 6.0f));
		world.SetJointBreakThresholds(weld, force: 500.0f, torque: 200.0f);

		float force;
		float torque;
		if (world.TryGetJointReaction(weld, out force, out torque))
		{
			// Inspect the current constraint load.
		}

		JointBreakEvent breakEvent;
		for (int i = 0; i < world.GetJointBreakEventCount(); i++)
		{
			if (world.TryGetJointBreakEvent(i, out breakEvent))
			{
				// React to the joint that just broke this tick.
			}
		}
	}

	static void Snippet13()
	{
		PhysicsWorld world = scope .();

		List<Rigidbody> links = scope .();
		List<JointId> pins = scope .();

		Rope.Build(world, .(-3.0f, 9.0f), .(3.0f, 9.0f), linkCount: 16,
			radius: 0.08f, links: links, joints: pins);
	}

	static void Snippet14()
	{
		PhysicsWorld world = scope .();

		Rigidbody trigger = world.AddBody(.(0.0f, 5.0f), isStatic: true);
		ShapeId triggerShape = trigger.AddBoxShape(4.0f, 2.0f);
		world.SetShapeSensor(triggerShape, true);

		// After a Step():
		SensorEvent sensorEvent;
		for (int i = 0; i < world.GetSensorEventCount(); i++)
		{
			if (world.TryGetSensorEvent(i, out sensorEvent))
				HandleOverlap(sensorEvent.sensorBody, sensorEvent.otherBody);
		}

		ContactEvent contactEvent;
		for (int i = 0; i < world.GetContactEventCount(); i++)
		{
			if (world.TryGetContactEvent(i, out contactEvent))
				HandleContact(contactEvent);
		}
	}

	static void Snippet15()
	{
		PhysicsWorld world = scope .();
		Rigidbody ghost = world.AddBody(.(0.0f, 2.0f), 1.0f);
		CollisionFilter playerLayer = CollisionFilter.Default;
		playerLayer.categoryBits = 0x0001;
		playerLayer.maskBits = 0x0002;

		CollisionFilter ghostLayer = CollisionFilter.Default;
		ghostLayer.categoryBits = 0x0002;
		ghostLayer.maskBits = 0x0001;

		ShapeId ghostShape = ghost.AddCircleShape(0.5f, filter: ghostLayer);
	}

	static void Snippet16()
	{
		PhysicsWorld world = scope .();
		ShapeId platformShape = world.AddBody(.Zero, isStatic: true).AddBoxShape(4.0f, 0.5f);
		ShapeId beltShape = world.AddBody(.(5.0f, 0.0f), isStatic: true).AddBoxShape(4.0f, 0.5f);
		world.SetShapeOneWay(platformShape, .(0.0f, 1.0f)); // solid from above, open from below
		world.SetShapeSurfaceVelocity(beltShape, 2.0f);     // top face carries toward +x

		ContactFilterFunc filter = new (modification) => { /* enabled, friction, restitution, tangentSpeed */ };
		world.SetContactFilter(filter);                     // the caller owns and deletes it
		world.Step();
		world.SetContactFilter(null);
		delete filter;
	}

	static void Snippet17()
	{
		PhysicsWorld world = scope .();
		Rigidbody pool = world.AddBody(.Zero, isStatic: true);
		ShapeId water = pool.AddBoxShape(20.0f, 10.0f);
		world.SetShapeSensor(water, true);
		world.SetShapeEffector(water, .Fluid(2.0f, 4.0f, 1.0f));
	}

	static void Snippet18()
	{
		PhysicsWorld world = scope .();
		Vector2D velocity = .Zero;
		float dt = 1.0f / 60.0f;
		CharacterController2D character = .();
		character.position = .(0.0f, 1.0f);
		// Each tick, after world.Step:
		velocity.y = (character.grounded && velocity.y <= 0.0f) ? 0.0f : velocity.y;
		velocity.y -= 9.81f * dt;
		character.Move(world, velocity, dt);
	}

	static void Snippet19()
	{
		PhysicsWorld world = scope .();
		SolverSettings s = SolverSettings.HighQuality;
		s.internalEdgeRemoval = true; // Optional for adjacent static box or polygon tiles.
		s.speculativeDistance = 0.02f;
		world.SetSolverSettings(s);
	}

	static void FractureSnippet()
	{
		PhysicsWorld world = scope .(workerCount: 0);
		Rigidbody panel = world.AddBody(.(2, 3), mass: 8.0f);
		Vector2D[4] corners = .(.(-2, -1), .(2, -1), .(2, 1), .(-2, 1));
		panel.AddPolygonShape(corners);
		if (world.TryQueueFracture(panel, .(0.5f, -2), .(0.5f, 2), 5.0f, 3.0f))
		{
			world.Step(1.0f / 60.0f);
			FractureEvent[4] cuts = default;
			int committed = world.GetFractureEvents(cuts);
		}
	}

	static void Snippet20()
	{
		PhysicsWorld world = scope .();
		Rigidbody body = world.AddBody(.(0.0f, 3.0f), 1.0f);
		body.AddBoxShape(1.0f, 1.0f);
		DebugLine2D[] lines = scope .[4096];
		int total = world.DebugLines(.Shapes | .Joints | .Contacts, lines);
		for (int i < Math.Min(total, lines.Count))
			DrawLine(lines[i].a, lines[i].b);
	}

	static void Snippet21()
	{
		PhysicsWorld world = scope .();
		int32 bodies = 64, colliders = 64, joints = 16, pairs = 128;
		world.profilerClock = => NowMicros; // function uint64()
		world.Step();
		uint64 solve = world.LastStepTimings[.VelocitySolve]; // also .Total
		PhysicsCounters counters = world.GetCounters(); // bodies, awakeBodies, pairs, manifolds, colors, joints, treeNodes, queries
		PhysicsMemoryStats memory = world.GetMemoryStats(); // bytes per subsystem and TotalBytes
		world.Reserve(bodies, colliders, joints, pairs); // grow up front
	}

	static void Snippet22()
	{
		// workerCount: -1 or omitted = automatic (logical CPUs - 1).
		// workerCount:  0            = deterministic single-thread inline mode.
		PhysicsWorld world = scope .(workerCount: 0);

		world.SaveSnapshot();
		for (int i = 0; i < 120; i++)
			world.Step(1.0f / 60.0f);
		uint64 hash = world.ComputeStateHash();

		// Rewind to the saved tick (used by rollback netcode).
		world.RestoreSnapshot();
	}

	static void Snippet23()
	{
		PhysicsWorld world = scope .();
		Rigidbody body = world.AddBody(.(0.0f, 3.0f), 1.0f);
		body.AddBoxShape(1.0f, 1.0f);
		uint8[] state = scope uint8[world.StateSize]; // exact size right now
		int written = world.SaveState(state);       // -1 if the span is too small
		world.RestoreState(.(state, 0, written));   // exact bytes only; false leaves the world unchanged
	}

	static void Snippet24()
	{
		PhysicsWorld world = scope .();
		Rigidbody ball = world.AddBody(.(0.0f, 5.0f), 1.0f);
		ball.SetCircleShape(0.5f);
		SnapshotRing ring = scope .(8);
		CommandLog log = scope .();
		PhysicsCommand command = PhysicsCommand.SetVelocity(ball.id, .Zero, targetTick: 1);
		uint64 n = world.TickCount;
		ring.Save(world);                       // every tick, before Step()
		log.Queue(world, command);              // instead of world.QueueCommand
		// late input for tick N:
		if (ring.Restore(world, n))
		{
			log.Replay(world, n);               // then Step() back up to the present
		}
		log.DiscardBefore(ring.OldestTick);
	}

	static void Snippet25()
	{
		PhysicsWorld world = scope .();
		Rigidbody ball = world.AddBody(.(0.0f, 5.0f), 1.0f);
		ball.SetCircleShape(0.5f);
		world.QueueCommand(PhysicsCommand.SetVelocity(ball.id, .(5.0f, 0.0f),
			targetTick: world.TickCount + 1, sequenceId: 42));
	}

	static void Snippet60()
	{
		PhysicsWorld world = scope .();
		CharacterController2D character = .();
		uint64 inputSequence = 1;
		CharacterCheckpoint hero = scope .(1, &character); // or any ICheckpointPayload
		ICheckpointPayload[1] hooks = .(hero);
		List<uint8> checkpoint = scope .();
		world.SaveCheckpoint(checkpoint, inputSequence, hooks); // between steps
		CheckpointResult result = world.RestoreCheckpoint(checkpoint, hooks);
	}

	static void Snippet61()
	{
		CapabilityReport report = .Current;
		bool chains = report.Supports(ColliderType.Chain);        // true
		bool chainCasts = report.CanCast(ColliderType.Chain);     // false
		bool fluids = report.extensions.HasFlag(.Fluids);         // world-owned CPU particle fluids
		bool certified = !report.limits.HasFlag(.PlatformCertificationPending);
	}

	// docs/api-stability.md: how a deprecated member is declared.
	[Obsolete("Use NewName; removed no earlier than the next minor release", false)]
	public static int OldName() => NewName();
	public static int NewName() => 1;

	static void HandleOverlap(BodyId sensorBody, BodyId otherBody) {}
	static void HandleContact(ContactEvent contact) {}
	static void DrawLine(Vector2D a, Vector2D b) {}
	static uint64 NowMicros() => 0;

	static void RunSnippets()
	{
		Program.Main(null);
		Snippet3();
		Snippet60();
		Snippet61();
		Snippet4();
		Snippet5();
		Snippet6();
		Snippet7();
		Snippet8();
		Snippet9();
		Snippet10();
		Snippet11();
		Snippet12();
		Snippet13();
		Snippet14();
		Snippet15();
		Snippet16();
		Snippet17();
		Snippet18();
		Snippet19();
		FractureSnippet();
		Snippet20();
		Snippet21();
		Snippet22();
		Snippet23();
		Snippet24();
		Snippet25();
	}

	// Trimmed lines without blanks and usings, so indentation does not matter.
	static void Normalize(StringView text, String normalized)
	{
		normalized.Append('\n');
		for (var line in text.Split('\n'))
		{
			line.Trim();
			if (line.IsEmpty || (line.StartsWith("using ") && line.EndsWith(';')))
				continue;
			normalized.Append(line);
			normalized.Append('\n');
		}
	}

	public static int Run()
	{
		String root = File.Exists("README.md") ? "" : "../";
		String source = scope .();
		if (File.ReadAllText(scope $"{root}Example/src/ReadmeSnippets.bf", source) case .Err)
		{
			Console.WriteLine("FAIL: run from the repository root or Example/");
			return 1;
		}

		String compiled = scope .();
		Normalize(source, compiled);

		int blocks = 0, failures = 0;
		for (StringView name in StringView[?]("README.md", "docs/api-stability.md"))
			CheckDocument(scope $"{root}{name}", compiled, ref blocks, ref failures);

		RunSnippets();
		Console.WriteLine(scope $"{blocks} documentation blocks checked ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// A missing document or one without a block counts as a failure.
	private static void CheckDocument(StringView path, String compiled, ref int blocks, ref int failures)
	{
		String text = scope .();
		if (File.ReadAllText(path, text) case .Err)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: cannot read {path}");
			return;
		}

		int found = 0, lineNumber = 0, blockStart = 0;
		bool inBlock = false;
		String block = scope .();
		for (var line in text.Split('\n'))
		{
			lineNumber++;
			if (!inBlock && line.StartsWith("```beef"))
			{
				inBlock = true;
				blockStart = lineNumber;
				block.Clear();
			}
			else if (inBlock && line.StartsWith("```"))
			{
				inBlock = false;
				found++;
				String wanted = scope .();
				Normalize(block, wanted);
				if (!compiled.Contains(wanted))
				{
					failures++;
					Console.WriteLine(scope $"FAIL: {path} block at line {blockStart} differs from ReadmeSnippets.bf");
				}
			}
			else if (inBlock)
			{
				block.Append(line);
				block.Append('\n');
			}
		}

		blocks += found;
		if (found == 0 || inBlock)
			failures++;
	}
}
