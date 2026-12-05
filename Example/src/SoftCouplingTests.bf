using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Deformables;
using Stampede2D.Globals;

namespace Example;

public static class SoftCouplingTests
{
	private const float Tick = 1.0f / 60.0f;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;
		uint64 hash = DynamicExchange(0, .Zero);
#if !STAMPEDE_NO_THREADS
		Check(hash == DynamicExchange(1, .Zero) && hash == DynamicExchange(4, .Zero), "exact tick and contact stream across workers");
#endif
		DynamicExchange(0, .(0.7f, -0.15f));
		ShapeFixtures();
		KinematicPlatform();
		PinnedBlob();
		OptIn();
		BoundaryLimit();
		Console.WriteLine(scope $"Soft coupling parity hash: {hash:X16}");
		Console.WriteLine(scope $"Soft coupling: {checks - failures}/{checks} checks passed");
		return failures == 0 ? 0 : 1;
	}

	private static void Check(bool condition, String label)
	{
		checks++;
		if (!condition)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {label}");
		}
	}

	private static void Configure(PhysicsWorld world, Vector2D gravity = .Zero)
	{
		world.gravity = gravity;
		world.fixedDeltaTime = Tick;
		world.useWorldBounds = false;
		var settings = world.solverSettings;
		settings.subSteps = 2;
		settings.velocityIterations = 8;
		settings.positionIterations = 3;
		world.SetSolverSettings(settings);
	}

	private static ParticleDef Disk(Vector2D position, Vector2D velocity = .Zero, float radius = 0.05f, float inverseMass = 10)
		=> .{ position = position, velocity = velocity, radius = radius, inverseMass = inverseMass };

	private static uint64 Mix(uint64 hash, float value)
	{
		var value;
		return (hash ^ *(uint32*)&value) &* PhysicsMath.FnvPrime;
	}

	private static uint64 DynamicExchange(int workers, Vector2D offset)
	{
		let world = scope PhysicsWorld((int32)workers);
		Configure(world);
		Rigidbody wall = world.AddBody(-offset, mass: 2);
		wall.angularDamping = 0;
		ShapeId shape = wall.AddBoxShape(0.2f, 1, offset: offset);
		uint32 token = world.GetColliderToken(shape);
		ParticleStorage.CreatePool(1, let pool);
		defer delete pool;
		SoftConstraints.Create(pool, 0, let constraints);
		defer delete constraints;
		SoftRigidCoupling.Create(world, constraints, 1, 1, let coupling);
		defer delete coupling;
		pool.Create(Disk(.(-0.20f, 0.25f), .(2, 0)), let particle);
		bool valid = coupling.RegisterBoundary(token) == .Success;
		float peakLinear = 0, peakAngular = 0, peakDepth = 0;
		int events = 0;
		const float Inertia = 2.0f * (0.2f * 0.2f + 1) / 12;
		uint64 hash = 14695981039346656037;
		for (int tick = 0; tick < 15; tick++)
		{
			valid &= coupling.Step() == .Success && world.GetContactEventCount() == 0;
			pool.TryGet(particle, let state);
			Vector2D center = state.definition.position;
			Vector2D p = state.definition.velocity * 0.1f;
			Vector2D q = wall.velocity * 2;
			Vector2D com = wall.position + offset.Rotate(wall.rotation);
			float angular = Vector2D.Cross(center, p) + Vector2D.Cross(com, q) + wall.angularVelocity * Inertia;
			peakLinear = Math.Max(peakLinear, (p + q - .(0.2f, 0)).Length);
			peakAngular = Math.Max(peakAngular, Math.Abs(angular + 0.05f));
			Vector2D local = (center - com).Rotate(-wall.rotation);
			float dx = Math.Abs(local.x) - 0.1f;
			float dy = Math.Abs(local.y) - 0.5f;
			Vector2D outside = .(Math.Max(0, dx), Math.Max(0, dy));
			float signedDistance = outside.Length + Math.Min(0, Math.Max(dx, dy));
			peakDepth = Math.Max(peakDepth, 0.05f - signedDistance);
			for (float value in float[10](center.x, center.y, p.x, p.y, q.x, q.y, com.x, com.y, wall.angularVelocity, wall.rotation))
			{
				valid &= Math.Abs(value) <= float.MaxValue;
				hash = Mix(hash, value);
			}
			if (coupling.TryGetContact(0, let contact))
			{
				valid &= contact.shapeToken == token && contact.particleToken == particle.token;
				hash = Mix(Mix(hash, contact.impulse.x), contact.impulse.y);
				events++;
			}
			hash = Mix(hash, (float)coupling.ContactCount);
		}
		Check(valid && events > 0 && wall.velocity.x >= 0.01f && wall.angularVelocity <= -0.01f,
			"off-center impact exchanges momentum through the rigid COM without a rigid contact event");
		Check(peakLinear <= 1e-5f && peakAngular <= 0.001f && peakDepth <= 0.01f,
			"frozen dynamic wall exchange linear/angular momentum and penetration gates");
		Console.WriteLine(scope $"Wall exchange workers={workers} offset={offset.x} events={events} vx={wall.velocity.x:F7} omega={wall.angularVelocity:F7} dp={peakLinear:F9} dL={peakAngular:F9} depth={peakDepth:F9}");
		return hash;
	}

	private static void ShapeFixtures()
	{
		for (int kind = 0; kind < 4; kind++)
		{
			let world = scope PhysicsWorld(0);
			Configure(world);
			Rigidbody wall = world.AddBody(.Zero, isStatic: true);
			Vector2D[4] vertices = .( .(-0.01f, -1), .(0.01f, -1), .(0.01f, 1), .(-0.01f, 1));
			ColliderDesc desc = default;
			switch (kind)
			{
			case 0: desc = .Box(0.02f, 2);
			case 1: desc = .Polygon(.(&vertices[0], 4));
			case 2: desc = .Circle(0.01f);
			case 3: desc = .Capsule(1, 0.01f);
			}
			float angle = kind == 3 ? PhysicsMath.Pi / 2 : 0;
			ShapeId id = world.AddCollider(wall.id, desc, .Zero, .(), localAngle: angle);
			ParticleStorage.CreatePool(1, let pool);
			defer delete pool;
			SoftConstraints.Create(pool, 0, let constraints);
			defer delete constraints;
			SoftRigidCoupling.Create(world, constraints, 1, 1, let coupling);
			defer delete coupling;
			pool.Create(Disk(.(-0.05f, 0), .(12, 0), radius: 0.02f), let particle);
			bool valid = coupling.RegisterBoundary(world.GetColliderToken(id)) == .Success;
			valid &= coupling.Step() == .Success;
			pool.TryGet(particle, var state);
			Check(valid && coupling.ContactCount == 1 && Math.Abs(state.definition.position.x + 0.03f) < 0.0001f
				&& state.definition.velocity.Length < 0.0001f, scope $"shape {kind} stops passage through a 0.02 m boundary at 12 m/s");

			pool.Set(particle, Disk(.(0.005f, 0), radius: 0.02f));
			valid &= coupling.Step() == .Success;
			pool.TryGet(particle, out state);
			Check(valid && coupling.ContactCount == 1 && Math.Abs(state.definition.position.x - 0.03f) < 0.0001f
				&& state.definition.velocity == .Zero, scope $"shape {kind} projects an overlapping start without adding velocity");
		}
	}

	private static void KinematicPlatform()
	{
		for (int trial = 0; trial < 4; trial++)
		{
			let world = scope PhysicsWorld(0);
			Configure(world, .(0, -9.81f));
			Rigidbody wall = world.AddBody(.Zero);
			wall.motion = .Kinematic;
			wall.velocity = .(0.5f, 0.1f);
			ShapeId id = wall.AddBoxShape(4, 0.2f, friction: 0.6f);
			if (trial == 2)
				world.SetShapeSensor(id, true);
			if (trial == 3)
				world.SetShapeCollisionFilter(id, .(2, 2));
			ParticleStorage.CreatePool(1, let pool);
			defer delete pool;
			SoftConstraints.Create(pool, 0, let constraints);
			defer delete constraints;
			SoftRigidCoupling.Create(world, constraints, 1, 1, let coupling, friction: trial == 1 ? 0.7f : 0);
			defer delete coupling;
			pool.Create(Disk(.(0, 0.15f)), let particle);
			bool valid = coupling.RegisterBoundary(world.GetColliderToken(id)) == .Success;
			int events = 0;
			float peakDepth = 0;
			for (int i = 0; i < 60; i++)
			{
				valid &= coupling.Step() == .Success;
				pool.TryGet(particle, let state);
				peakDepth = Math.Max(peakDepth, wall.position.y + 0.15f - state.definition.position.y);
				events += coupling.ContactCount;
			}
			pool.TryGet(particle, let final);
			if (trial < 2)
			{
				float expected = trial == 0 ? 0 : 0.5f;
				Check(valid && events > 0 && peakDepth < 0.0001f && wall.velocity == .(0.5f, 0.1f)
					&& Math.Abs(final.definition.velocity.x - expected) < 0.0001f
					&& Math.Abs(final.definition.velocity.y - 0.1f) < 0.0001f,
					scope $"kinematic platform carries through prescribed point velocity, friction trial {trial}");
			}
			else
				Check(valid && events == 0 && final.definition.position.y < -1, scope $"sensor/filter exclusion trial {trial}");
		}
	}

	private static void PinnedBlob()
	{
		let world = scope PhysicsWorld(0);
		Configure(world, .(0, -9.81f));
		Rigidbody floor = world.AddBody(.Zero, isStatic: true);
		ShapeId shape = floor.AddBoxShape(3, 0.2f);
		ParticleStorage.CreatePool(3, let pool);
		defer delete pool;
		SoftConstraints.Create(pool, 4, let constraints);
		defer delete constraints;
		SoftRigidCoupling.Create(world, constraints, 1, 2, let coupling);
		defer delete coupling;
		Vector2D pin = .(-0.25f, 0.25f);
		pool.Create(Disk(pin, inverseMass: 0), let a);
		pool.Create(Disk(.(0.25f, 0.25f)), let b);
		pool.Create(Disk(.(0, 0.65f)), let c);
		bool valid = coupling.RegisterBoundary(world.GetColliderToken(shape)) == .Success;
		valid &= constraints.AddStretch(a, b) == .Success && constraints.AddStretch(b, c) == .Success
			&& constraints.AddStretch(c, a) == .Success && constraints.AddArea(a, b, c) == .Success;
		int events = 0;
		float peakDepth = 0, peakPinDrift = 0;
		for (int tick = 0; tick < 600; tick++)
		{
			valid &= coupling.Step() == .Success;
			pool.TryGet(a, let anchor);
			pool.TryGet(b, let lower);
			pool.TryGet(c, let top);
			Vector2D pb = lower.definition.position;
			Vector2D pc = top.definition.position;
			valid &= Vector2D.Cross(pb - pin, pc - pin) > 0;
			peakDepth = Math.Max(peakDepth, 0.15f - Math.Min(pb.y, pc.y));
			peakPinDrift = Math.Max(peakPinDrift, (anchor.definition.position - pin).Length);
			events += coupling.ContactCount;
		}
		Check(valid && events > 0 && peakPinDrift == 0 && peakDepth <= 0.01f, "pinned soft triangle contacts floor with zero pin drift and no inversion");
		Console.WriteLine(scope $"Pinned blob contacts={events} pin drift={peakPinDrift:F9} depth={peakDepth:F9}");
		pool.Remove(c);
		let tick = world.TickCount;
		Check(coupling.Step() == .InvalidHandle && world.TickCount == tick, "a stale constraint handle rejects before the rigid tick");
	}

	private static void OptIn()
	{
		let world = scope PhysicsWorld(0);
		Configure(world);
		Rigidbody ground = world.AddBody(.Zero, isStatic: true);
		uint32 token = world.GetColliderToken(ground.AddBoxShape(2, 0.2f));
		uint32 unsupported = world.GetColliderToken(ground.AddSegmentShape(.(2, 0), .(3, 0)));
		ParticleStorage.CreatePool(1, let pool);
		defer delete pool;
		SoftConstraints.Create(pool, 0, let constraints);
		defer delete constraints;
		SoftRigidCoupling.Create(world, constraints, 1, 1, let coupling);
		defer delete coupling;
		pool.Create(Disk(.(0, 0.13f)), let particle);
		Check(coupling.RegisterBoundary(unsupported) == .InvalidInput && coupling.RegisterBoundary(token) == .Success,
			"unsupported segments do not consume a registration");
		world.Step();
		pool.TryGet(particle, let before);
		Check(before.definition.position == .(0, 0.13f) && coupling.ContactCount == 0,
			"ordinary rigid ticks leave the opt-in stage idle");
		bool valid = coupling.Step() == .Success && coupling.ContactCount == 1;
		let tick = world.TickCount;
		world.fixedDeltaTime = 0.1f;
		Check(valid && coupling.Step() == .InvalidInput && world.TickCount == tick && coupling.ContactCount == 1,
			"an incompatible substep preserves the completed tick and its contact stream");
	}

	private static void BoundaryLimit()
	{
		let world = scope PhysicsWorld(0);
		Configure(world, .(0, -9.81f));
		ParticleStorage.CreatePool(ParticleStorage.MaxCapacity, let pool);
		defer delete pool;
		SoftConstraints.Create(pool, 0, let constraints);
		defer delete constraints;
		SoftRigidCoupling missing = null;
		Check(SoftRigidCoupling.Create(world, constraints, 129, 1, out missing) == .CapacityExceeded
			&& SoftRigidCoupling.Create(world, constraints, 1, 1025, out missing) == .CapacityExceeded
			&& SoftRigidCoupling.Create(world, constraints, 1, 1, out missing, friction: float.NaN) == .InvalidInput
			&& missing == null, "invalid and over-cap reservations are atomic");
		SoftRigidCoupling.Create(world, constraints, 128, 1024, let coupling);
		defer delete coupling;
		let foreign = scope PhysicsWorld(0);
		uint32 foreignToken = foreign.GetColliderToken(foreign.AddBody(.Zero).AddBoxShape(1, 1));
		Check(coupling.RegisterBoundary(foreignToken) == .InvalidHandle && coupling.RegisterBoundary(0) == .InvalidHandle,
			"foreign and zero tokens are rejected");

		uint32[128] tokens = default;
		Rigidbody ground = world.AddBody(.Zero, isStatic: true);
		Rigidbody other = world.AddBody(.Zero, isStatic: true);
		ShapeId first = ground.AddBoxShape(2, 0.2f);
		tokens[0] = world.GetColliderToken(first);
		// Two coincident static faces provide the same geometric contact. They
		// remain distinct event keys, and the second receives no duplicate impulse.
		tokens[1] = world.GetColliderToken(other.AddBoxShape(2, 0.2f));
		for (int i = 2; i < tokens.Count; i++)
			tokens[i] = world.GetColliderToken(world.AddBody(.(i * 4, 0), isStatic: true).AddBoxShape(2, 0.2f));
		bool valid = true;
		for (int i = tokens.Count - 1; i >= 0; i--)
			valid &= coupling.RegisterBoundary(tokens[i]) == .Success;
		uint32 overflow = world.GetColliderToken(world.AddBody(.(-20, 0), isStatic: true).AddBoxShape(2, 0.2f));
		Check(valid && coupling.RegisterBoundary(tokens[0]) == .Success
			&& coupling.RegisterBoundary(overflow) == .CapacityExceeded, "128 registrations succeed in reverse token order and overflow is rejected");

		for (int i = 0; i < ParticleStorage.MaxCapacity; i++)
			valid &= pool.Create(Disk(.(0, 0.15f)), let particle) == .Success;
		for (int i = 0; i < 120; i++)
			valid &= coupling.Step() == .Success;
		for (int i = 0; i < 1024; i++)
		{
			valid &= coupling.TryGetContact(i, let contact);
			uint64 particleToken = (uint64)(i / 2) + 1;
			bool expectedImpulse = (i % 2 == 0) ? (contact.impulse.y > 0) : (contact.impulse == .Zero);
			valid &= contact.particleToken == particleToken && contact.shapeToken == tokens[i % 2] && expectedImpulse;
		}
		Check(valid && coupling.ContactCount == 1024 && coupling.OmittedContactCount == 3072,
			"contact saturation retains the lowest keys, counts omissions exactly and applies no duplicate impulse");
#if BF_PLATFORM_LINUX
		HeapCounter.Start();
#endif
		for (int i = 0; i < 480; i++)
			valid &= coupling.Step() == .Success;
#if BF_PLATFORM_LINUX
		HeapCounter.Stop();
		Check(HeapCounter.Allocations == 0, "zero allocation calls over 480 warmed ticks at both capacity limits");
		Console.WriteLine(scope $"Coupling capacity allocator calls: {HeapCounter.Allocations}");
#endif
		int reserved = pool.GetStats().reservedBytes + coupling.ReservedBytes;
		Check(valid && reserved < 16777216 && coupling.ContactCount == 1024 && coupling.OmittedContactCount == 3072,
			"bounded reservation and live contacts throughout the capacity run");
		Console.WriteLine(scope $"Coupling capacity reserved bytes: {reserved}");

		world.RemoveShape(first);
		ShapeId replacement = ground.AddBoxShape(2, 0.2f);
		Check(coupling.RegisterBoundary(tokens[0]) == .InvalidHandle
			&& world.GetColliderToken(replacement) != tokens[0] && coupling.Step() == .Success
			&& coupling.OmittedContactCount == 1024 && coupling.UnregisterBoundary(tokens[0])
			&& coupling.RegisterBoundary(overflow) == .Success, "stale registration ignores replacement and its reservation can be reclaimed");

		let sleepWorld = scope PhysicsWorld(0);
		Configure(sleepWorld);
		Rigidbody sleeper = sleepWorld.AddBody(.Zero);
		uint32 sleepingToken = sleepWorld.GetColliderToken(sleeper.AddBoxShape(1, 0.2f));
		sleeper.Sleep();
		ParticleStorage.CreatePool(1, let sleepPool);
		defer delete sleepPool;
		SoftConstraints.Create(sleepPool, 0, let sleepConstraints);
		defer delete sleepConstraints;
		SoftRigidCoupling.Create(sleepWorld, sleepConstraints, 1, 1, let sleepCoupling);
		defer delete sleepCoupling;
		sleepPool.Create(Disk(.(0, 0.12f)), let stationary);
		valid = sleepCoupling.RegisterBoundary(sleepingToken) == .Success && sleepCoupling.Step() == .Success;
		Check(valid && sleeper.IsSleeping && sleepCoupling.ContactCount == 1, "zero-impulse overlap keeps a sleeping rigid body asleep");
		sleepPool.Set(stationary, Disk(.(0, 0.15f), .(0, -1)));
		Check(sleepCoupling.Step() == .Success && !sleeper.IsSleeping && sleeper.velocity.y < 0, "a nonzero impulse wakes a dynamic boundary");
	}
}
