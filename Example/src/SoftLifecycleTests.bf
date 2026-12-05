using System;
using System.Collections;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Deformables;
using Stampede2D.Globals;

namespace Example;

static class SoftLifecycleTests
{
	private const float Tick = 1.0f / 60.0f;
	private const int ReplayTicks = 150;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;
		Lifecycle();
		WakePolicy();
		Rollback();
		Capacity();
		Check(SoftBodySample.Run() == 0, "headless triangle sample");
		Console.WriteLine(scope $"Soft lifecycle: {checks - failures}/{checks} checks passed");
		return failures == 0 ? 0 : 1;
	}

	private static void Check(bool valid, String message)
	{
		checks++;
		if (!valid)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {message}");
		}
	}

	private static ParticleDef Disk(Vector2D point, float inverseMass = 1)
		=> .{ position = point, inverseMass = inverseMass, radius = 0.05f };

	private static void Lifecycle()
	{
		let world = scope PhysicsWorld(0);
		let other = scope PhysicsWorld(0);
		SoftBodySettings settings = .{ particleCapacity = 3, constraintCapacity = 1, boundaryCapacity = 1, contactCapacity = 2 };
		uint64 rigidConfig = world.ComputeConfigFingerprint();
		Check(!world.TryGetSoftBodyStatus(?) && world.GetMemoryStats().softBodyBytes == 0
			&& world.DebugLines(.SoftBodies, default) == 0, "disabled has no extension buffers or geometry");
		Check(world.EnableSoftBodies(SoftBodySettings { particleCapacity = -1 }) == .InvalidInput
			&& world.EnableSoftBodies(SoftBodySettings { particleCapacity = ParticleStorage.MaxCapacity + 1 }) == .CapacityExceeded
			&& world.EnableSoftBodies(SoftBodySettings { friction = float.NaN }) == .InvalidInput
			&& !world.TryGetSoftBodyStatus(?), "invalid reservations are transactional");
		Check(world.EnableSoftBodies(settings) == .Success && other.EnableSoftBodies(settings) == .Success
			&& world.EnableSoftBodies(settings) == .InvalidInput
			&& world.ComputeConfigFingerprint() != rigidConfig
			&& world.ComputeConfigFingerprint() == other.ComputeConfigFingerprint(), "world opt-in affects fingerprint");
		other.DisableSoftBodies();
		settings.friction = 0.25f;
		Check(other.EnableSoftBodies(settings) == .Success && world.ComputeConfigFingerprint() != other.ComputeConfigFingerprint(),
			"coupling tunables affect fingerprint");
		settings.friction = 0;

		let support = world.AddBody(.(1, 2), isStatic: true);
		let supportToken = world.GetBodyToken(support.id);
		let shape = support.AddBoxShape(1, 1);
		let shapeToken = world.GetColliderToken(shape);
		let replacement = world.AddBody(.(4, 3), isStatic: true);
		let replacementToken = world.GetColliderToken(replacement.AddBoxShape(1, 1));
		Check(world.RegisterSoftBoundary(shapeToken) == .Success
			&& world.RegisterSoftBoundary(shapeToken) == .Success
			&& world.RegisterSoftBoundary(replacementToken) == .CapacityExceeded
			&& other.RegisterSoftBoundary(shapeToken) == .InvalidHandle, "boundary registration validates identity and capacity");

		world.CreateSoftParticle(Disk(.(1, 2), 0), let pin);
		world.CreateSoftParticle(Disk(.(2, 2)), let moving);
		other.CreateSoftParticle(Disk(.Zero), let foreign);
		Check(world.SetSoftAnchor(pin, supportToken, .(0.5f, 0)) == .Success
			&& world.SetSoftAnchor(moving, supportToken) == .InvalidInput
			&& world.SetSoftAnchor(foreign, supportToken) == .InvalidHandle
			&& world.SetSoftParticle(pin, Disk(.Zero)) == .InvalidInput
			&& world.AddSoftConstraint(.Stretch, pin, moving, default, 0) == .Success
			&& world.AddSoftConstraint(.Bend, pin, moving, default, 0) == .CapacityExceeded,
			"anchor and row mutations validate pins, identities and capacity");
		DebugLine2D[1] lines = default;
		Check(world.DebugLines(.SoftBodies, lines) == 17 && lines[0].a == .(1.05f, 2),
			"debug geometry counts truncated output and starts in particle token order");
		world.Step(Tick * 2);
		SoftBodyStatus skipped = default;
		Check(world.TickCount == 0 && world.TryGetSoftBodyStatus(out skipped) && !skipped.stepped
			&& skipped.lastResult == .InvalidInput, "incompatible step reports status without advancing");
		world.Step();
		ParticleState anchored = default;
		SoftBodyStatus live = default;
		Check(world.TryGetSoftParticle(pin, out anchored) && anchored.definition.position == .(1.5f, 2)
			&& world.TryGetSoftBodyStatus(out live) && live.stepped && live.lastResult == .Success
			&& live.anchorCount == 1 && live.dynamicParticles == 1, "the world samples the anchor and advances dynamic particles");
		world.RemoveShape(shape);
		SoftBodyStatus removed = default;
		Check(world.TryGetSoftBodyStatus(out removed) && removed.boundaryCount == 0 && removed.anchorCount == 1
			&& world.RegisterSoftBoundary(replacementToken) == .Success, "shape removal releases only the boundary slot");
		support.Destroy();
		world.Step();
		SoftBodyStatus detached = default;
		ParticleState pinned = default;
		Check(world.TryGetSoftBodyStatus(out detached) && detached.anchorCount == 0
			&& world.TryGetSoftParticle(pin, out pinned) && pinned.definition.position == anchored.definition.position,
			"body destruction leaves the last pin position fixed");
		ParticleHandle reused = default;
		Check(world.RemoveSoftParticle(moving) == .Success && !world.TryGetSoftConstraint(0, ?)
			&& world.CreateSoftParticle(Disk(.Zero), out reused) == .Success
			&& reused.index == moving.index && reused.generation != moving.generation
			&& world.AddSoftForce(moving, .(1, 0)) == .InvalidHandle, "particle destruction compacts incident rows and rejects stale slots");

		bool valid = true;
		for (int cycle < 128)
		{
			world.DisableSoftBodies();
			valid &= !world.TryGetSoftParticle(pin, ?) && world.GetMemoryStats().softBodyBytes == 0;
			valid &= world.EnableSoftBodies(settings) == .Success;
			for (int i < 32)
			{
				valid &= world.CreateSoftParticle(Disk(.Zero), let particle) == .Success;
				valid &= world.RemoveSoftParticle(particle) == .Success && !world.TryGetSoftParticle(particle, ?);
			}
			SoftBodyStatus status = default;
			valid &= world.TryGetSoftBodyStatus(out status) && status.particles.count == 0 && status.anchorCount == 0;
		}
		world.DisableSoftBodies();
		Check(valid && world.ComputeConfigFingerprint() == rigidConfig, "128 world lifetimes and 4096 slot reuse cycles");
	}

	private static void WakePolicy()
	{
		let world = scope PhysicsWorld(0);
		world.useWorldBounds = false;
		world.gravity = .Zero;
		let body = world.AddBody(.Zero);
		let token = world.GetColliderToken(body.AddBoxShape(1, 0.2f));
		world.EnableSoftBodies(SoftBodySettings { particleCapacity = 1, boundaryCapacity = 1, contactCapacity = 1 });
		world.RegisterSoftBoundary(token);
		world.CreateSoftParticle(Disk(.(0, 0.12f)), let particle);
		body.Sleep();
		world.Step();
		SoftBoundaryContact overlap = default;
		Check(body.IsSleeping && world.TryGetSoftContact(0, out overlap) && overlap.impulse == .Zero,
			"overlap alone leaves a dynamic boundary asleep");
		world.AddSoftForce(particle, .(0, -60));
		world.Step();
		SoftBoundaryContact impact = default;
		Check(!body.IsSleeping && body.velocity.y < 0 && world.TryGetSoftContact(0, out impact) && impact.impulse.y > 0,
			"active particle applies opposite impulse and wakes dynamic boundary");
		world.Step(Tick * 2);
		SoftBoundaryContact retained = default;
		Check(world.TickCount == 2 && world.TryGetSoftContact(0, out retained) && retained.impulse == impact.impulse
			&& world.RemoveSoftParticle(particle) == .Success && world.UnregisterSoftBoundary(token)
			&& world.TryGetSoftContact(0, out retained) && retained.particleToken == particle.token,
			"rejected steps and edits preserve completed tick contacts");
		world.Step();
		Check(world.TickCount == 3 && !world.TryGetSoftContact(0, ?), "the next valid tick replaces contacts");
	}

	private static void Rollback()
	{
		let world = scope PhysicsWorld(0);
		world.useWorldBounds = false;
		let ground = world.AddBody(.(0, -0.1f), isStatic: true);
		let groundToken = world.GetColliderToken(ground.AddBoxShape(5, 0.2f));
		let support = world.AddBody(.Zero, isStatic: true);
		world.EnableSoftBodies(SoftBodySettings { particleCapacity = 8, constraintCapacity = 3, boundaryCapacity = 1, contactCapacity = 1, friction = 0.25f });
		world.RegisterSoftBoundary(groundToken);
		world.CreateSoftParticle(Disk(.(0, 0.8f), 0), let a);
		world.CreateSoftParticle(Disk(.(0.8f, 1)), let c);
		world.CreateSoftParticle(Disk(.(0.8f, 0.05f)), let b);
		world.CreateSoftParticle(Disk(.Zero), let holeA);
		world.CreateSoftParticle(Disk(.Zero), let holeB);
		world.RemoveSoftParticle(holeB);
		world.RemoveSoftParticle(holeA);
		world.AddSoftConstraint(.Stretch, a, b, default, 0.0001f, 2);
		Check(world.AddSoftConstraint(.Area, a, b, c, 0.0002f) == .Success,
			"counterclockwise area winding can differ from token order");
		world.AddSoftConstraint(.Bend, a, c, default, 0.0003f);
		world.SetSoftAnchor(a, world.GetBodyToken(support.id), .(0, 0.8f));

		let fresh = scope PhysicsWorld(0);
		List<uint8> initial = scope .();
		bool initialRestored = world.TickCount == 0 && world.SaveCheckpoint(initial) == .Ok
			&& fresh.RestoreCheckpoint(initial) == .Ok && fresh.ComputeStateHash() == world.ComputeStateHash();
		world.Step();
		fresh.Step();
		Check(initialRestored && fresh.ComputeStateHash() == world.ComputeStateHash(),
			"checkpoint at tick zero continues with the authored mesh and boundary");
		world.SetSoftParticle(b, Disk(.(0.65f, 0.04f)));
		world.AddSoftForce(b, .(2, -4));
		world.TryGetSoftConstraint(0, let authored);
		world.QueueCommand(PhysicsCommand.SetPosition(support.id, .(0.2f, 0.1f), world.TickCount + 3, 1));
		world.QueueCommand(PhysicsCommand.DestroyBody(ground.id, world.TickCount + 35, 2));
		world.QueueCommand(PhysicsCommand.DestroyBody(support.id, world.TickCount + 50, 3));

		List<uint8> checkpoint = scope .();
		uint64 savedHash = world.ComputeStateHash();
		uint64 config = world.ComputeConfigFingerprint();
		Check(world.SaveCheckpoint(checkpoint) == .Ok, "capture deformed mesh with pending forces and rigid edits");
		uint8[] bytes = scope uint8[world.StateSize];
		Check(world.SaveState(bytes) == bytes.Count, "save provider state");
		List<uint8> capture = scope .();
		Check(world.SaveReplayCapture(capture, Tick, 17) == .Ok, "capture soft state in the debug replay envelope");
		uint64 softHash = world.ComputeSubsystemHashes().softBodies;
		world.AddSoftForce(b, .(1, 0));
		uint8[] changed = scope uint8[world.StateSize];
		world.SaveState(changed);
		String field = scope .();
		Check(world.ComputeSubsystemHashes().softBodies != softHash
			&& PhysicsWorld.DiffState(bytes, changed, field, ?) == .SoftBody && field == "softBodyByte",
			"diagnostics identify a pending soft force difference");
		world.AddSoftForce(b, .(-1, 0));
		world.SaveSnapshot();
		let ring = scope SnapshotRing(2);
		uint64 tick = world.TickCount;
		ring.Save(world);

		uint64[ReplayTicks] trace = default;
		uint64 expected = Trace(world, ref trace, false, b.token);
		Check(expected != 0, "original replay consumes force, collides, moves and destroys rigid references");
		world.DisableSoftBodies();
		Check(world.RestoreSnapshot() && world.ComputeStateHash() == savedHash, "in-memory snapshot reinstates enabled topology");
		world.DisableSoftBodies();
		world.Step();
		ring.Save(world);
		Check(ring.Restore(world, tick) && world.ComputeStateHash() == savedHash, "ring restores across enabled and disabled states");

		ParticleHandle resolved = default;
		ParticleState pending = default;
		SoftConstraintRow row = default;
		SoftConstraintRow area = default;
		SoftBodyStatus restored = default;
		Check(world.RestoreCheckpoint(checkpoint) == .Ok && world.ComputeStateHash() == savedHash
			&& world.ComputeConfigFingerprint() == config && !world.TryGetSoftParticle(b, ?)
			&& world.TryResolveSoftParticle(b.token, out resolved)
			&& world.TryGetSoftParticle(resolved, out pending) && pending.force == .(2, -4)
			&& world.TryGetSoftConstraint(0, out row) && row.restValue == authored.restValue
			&& row.restAxis == authored.restAxis && row.dampingRate == 2
			&& world.TryGetSoftConstraint(1, out area) && area.kind == .Area
			&& area.a.token == a.token && area.b.token == b.token && area.c.token == c.token
			&& world.TryGetSoftBodyStatus(out restored) && !restored.stepped && restored.contactCount == 0,
			"restore replaces handles, preserves authored data and forces, and clears scratch");
		Check(Trace(world, ref trace, true, b.token) == expected, "rollback reproduces every tick and contact");

#if !STAMPEDE_NO_THREADS
		for (int32 workers in int32[2](1, 4))
		{
			let threaded = scope PhysicsWorld(workers);
			Check(threaded.RestoreCheckpoint(checkpoint) == .Ok && Trace(threaded, ref trace, true, b.token) == expected,
				"worker count preserves per-tick state and events");
		}
#endif
		let replay = scope PhysicsWorld(0);
		ReplayCaptureInfo info = default;
		Check(replay.RestoreReplayCapture(capture, out info) == .Ok && info.seed == 17 && info.deltaTime == Tick
			&& Trace(replay, ref trace, true, b.token) == expected, "debug replay restores the same soft and rigid trace");
		Console.WriteLine(scope $"Soft lifecycle parity hash: {expected:X16}");

		ParticleHandle first = default;
		ParticleHandle second = default;
		Check(world.RestoreState(bytes) && world.ComputeStateHash() == savedHash
			&& world.CreateSoftParticle(Disk(.Zero), out first) == .Success
			&& world.CreateSoftParticle(Disk(.Zero), out second) == .Success
			&& first.index == holeA.index && second.index == holeB.index
			&& first.generation == holeA.generation + 1 && first.token == holeB.token + 1,
			"provider restore preserves generations and free-slot order");

		// Keep the checksum valid to exercise the bounded soft parser after rigid restore.
		Span<uint8> tampered = bytes;
		let header = PhysicsWorld.[Friend]StateHeaderSize;
		if (!PhysicsWorld.[Friend]ReadStateSections(tampered.Slice(header), let rigidLength, let softBytes, ?, ?))
		{
			Check(false, "locate the soft payload in the provider envelope");
			return;
		}
		int softStart = header + rigidLength;
		int softEnd = softStart + softBytes.Length;
		uint64 current = world.ComputeStateHash();
		WriteLittle(tampered, softStart, ParticleStorage.MaxCapacity + 1, 4);
		Rechecksum(tampered);
		Check(!world.RestoreState(tampered) && world.ComputeStateHash() == current
			&& world.TryGetSoftParticle(first, ?), "invalid soft reservation rolls back rigid state and keeps old handles live");
		WriteLittle(tampered, softStart, 8, 4);
		WriteLittle(tampered, softEnd - 5, groundToken + 999u, 4);
		Rechecksum(tampered);
		Check(!world.RestoreState(tampered) && world.ComputeStateHash() == current
			&& world.TryGetSoftParticle(second, ?), "unknown boundary token rejects transactional load");

		WriteLittle(tampered, softEnd - 5, groundToken, 4);
		// The last assigned token follows settings (40 bytes) and slot count (4 bytes).
		WriteLittle(tampered, softStart + 44, uint64.MaxValue - 1, 8);
		Rechecksum(tampered);
		ParticleHandle last = default;
		bool reachedLimit = world.RestoreState(tampered)
			&& world.CreateSoftParticle(Disk(.Zero), out last) == .Success && last.token == uint64.MaxValue;
		uint64 exhausted = world.ComputeStateHash();
		Check(reachedLimit && world.CreateSoftParticle(Disk(.Zero), ?) == .IdentityExhausted
			&& world.ComputeStateHash() == exhausted, "restored token counter rejects exhaustion without wrapping");
	}

	private static uint64 Trace(PhysicsWorld world, ref uint64[ReplayTicks] trace, bool compare, uint64 token)
	{
		List<uint8> checkpoint = scope .();
		uint64 digest = PhysicsMath.FnvOffsetBasis;
		int contactTicks = 0;
		bool moved = false;
		ParticleHandle particle = default;
		if (!world.TryResolveSoftParticle(token, out particle))
			return 0;
		for (int i < trace.Count)
		{
			if (compare && (world.TickCount == 60 || world.TickCount == 120))
			{
				if (world.SaveCheckpoint(checkpoint) != .Ok || world.RestoreCheckpoint(checkpoint) != .Ok
					|| !world.TryResolveSoftParticle(token, out particle))
					return 0;
			}
			world.Step();
			ParticleState state = default;
			if (!world.TryGetSoftBodyStatus(let status) || !status.stepped || status.lastResult != .Success
				|| !world.TryGetSoftParticle(particle, out state) || state.force != .Zero)
				return 0;
			if (i == 4 && world.TryGetSoftParticleAt(0, ?, let pin))
				moved = (pin.definition.position - .(0.2f, 0.9f)).Length < 1e-6f;
			uint64 tickHash = PhysicsMath.Fnv1aHash(world.ComputeStateHash(), (uint32)status.omittedContacts);
			for (int j < status.contactCount)
			{
				if (!world.TryGetSoftContact(j, let contact))
					return 0;
				tickHash = PhysicsMath.Fnv1aHash(tickHash, contact.particleToken);
				tickHash = PhysicsMath.Fnv1aHash(tickHash, contact.shapeToken);
				tickHash = PhysicsMath.Fnv1aHash(tickHash, contact.impulse.x);
				tickHash = PhysicsMath.Fnv1aHash(tickHash, contact.impulse.y);
			}
			if (status.contactCount > 0)
				contactTicks++;
			if ((i >= 35 && status.boundaryCount != 0) || (i >= 50 && status.anchorCount != 0)
				|| (compare && trace[i] != tickHash))
				return 0;
			trace[i] = tickHash;
			digest = PhysicsMath.Fnv1aHash(digest, tickHash);
		}
		return moved && contactTicks > 0 ? digest : 0;
	}

	private static void WriteLittle(Span<uint8> bytes, int offset, uint64 value, int length)
	{
		for (int i < length)
			bytes[offset + i] = (uint8)(value >> (8 * i));
	}

	private static void Rechecksum(Span<uint8> bytes)
	{
		uint64 hash = PhysicsMath.FnvOffsetBasis;
		for (uint8 value in bytes.Slice(20))
			hash = (hash ^ value) &* PhysicsMath.FnvPrime;
		WriteLittle(bytes, 12, hash, 8);
	}

	private static void Capacity()
	{
		let world = scope PhysicsWorld(0);
		world.useWorldBounds = false;
		bool valid = world.EnableSoftBodies(SoftBodySettings {
			particleCapacity = ParticleStorage.MaxCapacity, constraintCapacity = SoftConstraints.MaxRows,
			boundaryCapacity = SoftRigidCoupling.MaxBoundaries, contactCapacity = SoftRigidCoupling.MaxContacts
		}) == .Success;
		for (int i < SoftRigidCoupling.MaxBoundaries)
		{
			let body = world.AddBody(.(i * 4, 0), isStatic: true);
			valid &= world.RegisterSoftBoundary(world.GetColliderToken(body.AddBoxShape(2, 0.2f))) == .Success;
		}
		ParticleHandle[ParticleStorage.MaxCapacity] particles = default;
		for (int i < particles.Count)
		{
			let def = i < 129 ? Disk(.(10 + i * 0.05f, 10), 0) : Disk(.(0, 0.15f));
			valid &= world.CreateSoftParticle(def, out particles[i]) == .Success;
		}
		int rows = 0;
		for (int a < 129)
		{
			for (int b = a + 1; b < 129 && rows < SoftConstraints.MaxRows; b++, rows++)
				valid &= world.AddSoftConstraint(.Stretch, particles[a], particles[b], default, 0) == .Success;
		}
		Check(valid && rows == SoftConstraints.MaxRows && world.CreateSoftParticle(Disk(.Zero), ?) == .CapacityExceeded
			&& world.AddSoftConstraint(.Bend, particles[0], particles[1], default, 0) == .CapacityExceeded,
			"world-wide reservations enforce both limits at capacity");
		for (int i < 120)
			world.Step();
		world.TryGetSoftBodyStatus(let warmed);
#if BF_PLATFORM_LINUX
		HeapCounter.Start();
#endif
		for (int i < 480)
			world.Step();
		uint64 beforeDebug = world.ComputeStateHash();
		DebugLine2D[1025] lines = default;
		int lineCount = world.DebugLines(.SoftBodies, lines);
		uint64 afterDebug = world.ComputeStateHash();
#if BF_PLATFORM_LINUX
		HeapCounter.Stop();
		Check(HeapCounter.Allocations == 0, "zero heap calls in 480 warmed steps, state hashing and debug capture");
		Console.WriteLine(scope $"Soft lifecycle allocator calls: {HeapCounter.Allocations}");
#endif
		Check(lineCount == 1024 && lines[1023].a != lines[1023].b && lines[1024].a == .Zero
			&& beforeDebug == afterDebug, "debug records are capped and leave simulation state unchanged");
		world.TryGetSoftBodyStatus(let status);
		Check(status.lastResult == .Success && status.constraintCount == SoftConstraints.MaxRows
			&& status.particles.count == ParticleStorage.MaxCapacity && status.boundaryCount == SoftRigidCoupling.MaxBoundaries
			&& status.contactCount == SoftRigidCoupling.MaxContacts && status.omittedContacts == 2048 - 129 - 1024
			&& status.reservedBytes == warmed.reservedBytes && status.reservedBytes < 16 * 1024 * 1024
			&& status.reservedBytes == world.GetMemoryStats().softBodyBytes, "live rows and saturated contacts stay within memory cap");
		Console.WriteLine(scope $"Soft lifecycle reserved bytes: {status.reservedBytes}");
	}
}
