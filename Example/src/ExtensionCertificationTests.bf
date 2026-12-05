using System;
using System.Collections;
using System.Diagnostics;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Deformables;
using Stampede2D.Fluids;
using Stampede2D.Globals;

namespace Example;

static class ExtensionCertificationTests
{
	private const float Delta = 1.0f / 60.0f;
	private const int Ticks = 180;

	private static void Configure(PhysicsWorld world)
	{
		world.useWorldBounds = false;
		world.gravity = .Zero;
		var solver = world.solverSettings;
		solver.subSteps = 2;
		world.SetSolverSettings(solver);
	}

	private static FluidSettings FluidReservation => .{
		parameters = .{ particleRadius = 0.05f, supportRadius = 0.2f, particleMass = 0.1f, restDensity = 10 },
		particleCapacity = 1, boundaryCapacity = 2, contactCapacity = 4
	};

	private static Rigidbody AddCutSource(PhysicsWorld world, Vector2D position)
	{
		let body = world.AddBody(position, mass: 8);
		Vector2D[4] ring = .(.(-2, -1), .(2, -1), .(2, 1), .(-2, 1));
		body.AddPolygonShape(ring);
		return body;
	}

	private static bool QueueCut(PhysicsWorld world, Rigidbody source)
		=> world.TryQueueFracture(source, .(0.5f, -2), .(0.5f, 2), 1, 1);

	private static ParticleDef ClothVertex(float x, float y, bool pinned = false)
		=> .{ position = .(x, y), radius = 0.025f, inverseMass = pinned ? 0 : 10 };

	private static bool BuildMixed(PhysicsWorld world, out Rigidbody cutSource, out Rigidbody excluded, out uint32 wallToken, out BodyId landingId)
	{
		Configure(world);
		let wall = world.AddBody(.Zero, mass: 2);
		wallToken = world.GetColliderToken(wall.AddBoxShape(0.2f, 1));
		cutSource = AddCutSource(world, .(0, 9));
		excluded = AddCutSource(world, .(0, -8));
		let landing = world.AddBody(.(0, 6), isStatic: true);
		landingId = landing.id;
		landing.AddBoxShape(8, 0.5f);
		cutSource.velocity = .(0, -1);
		let excludedToken = world.GetColliderToken(world.GetColliderShape(excluded.id, 0));
		if (world.EnableSoftBodies(SoftBodySettings { particleCapacity = 9, constraintCapacity = 18, seamCapacity = 1,
			boundaryCapacity = 1, contactCapacity = 4 }) != .Success
			|| world.EnableFluids(FluidReservation) != .Success
			|| world.RegisterSoftBoundary(wallToken) != .Success || world.RegisterFluidBoundary(wallToken) != .Success
			|| world.RegisterFluidBoundary(excludedToken) != .Success
			|| world.CreateSoftParticle(ParticleDef { position = .(-0.2f, 0.25f), velocity = .(2, 0), radius = 0.05f, inverseMass = 10 }, ?) != .Success
			|| world.CreateFluidParticle(.(-0.2f, -0.25f), .(2, 0), ?) != .Success)
			return false;

		ParticleDef[8] vertices = .(ClothVertex(-0.3f, 4, true), ClothVertex(0, 4), ClothVertex(0, 4.3f), ClothVertex(-0.3f, 4.3f, true),
			ClothVertex(0, 4), ClothVertex(0.3f, 4), ClothVertex(0.3f, 4.3f), ClothVertex(0, 4.3f));
		ClothTriangle[4] faces = .(ClothTriangle { a = 0, b = 1, c = 2 }, ClothTriangle { a = 0, b = 2, c = 3 },
			ClothTriangle { a = 4, b = 5, c = 6 }, ClothTriangle { a = 4, b = 6, c = 7 });
		ClothSeamDef[1] seams = .(ClothSeamDef { a = 1, b = 2, copyA = 4, copyB = 7, reactionForce = 0.01f });
		ParticleHandle[8] handles = default;
		uint32[1] seamIds = default;
		return world.BuildCloth(vertices, faces, .Default, handles, seams, seamIds) == .Success;
	}

	private static uint64 Mix(uint64 hash, Vector2D vector)
	{
		return PhysicsMath.Fnv1aHash(PhysicsMath.Fnv1aHash(hash, vector.x), vector.y);
	}

	private static bool TraceTick(PhysicsWorld world, uint32 wallToken, BodyId landing, ref uint64 digest,
		ref int softHits, ref int fluidHits, ref int tears, ref int cuts, ref int rigidImpactTicks, String trace)
	{
		if (!world.TryGetSoftBodyStatus(let soft) || soft.lastResult != .Success || soft.particles.count != 9 || soft.omittedContacts != 0)
			return false;
		if (!world.TryGetFluidStatus(let fluid) || fluid.result != .Success || fluid.particles.count != 1
			|| fluid.lastSubstep.peakPairs != 0 || fluid.omittedContacts != 0)
			return false;

		digest = PhysicsMath.Fnv1aHash(digest, world.ComputeStateHash());
		let rigidContacts = world.GetContactEventCount();
		digest = PhysicsMath.Fnv1aHash(digest, (uint64)rigidContacts);
		bool landingContact = false;
		for (int i = 0; i < rigidContacts; i++)
		{
			if (!world.TryGetContactEvent(i, let contact))
				return false;
			landingContact |= contact.bodyA == landing || contact.bodyB == landing;
			digest = PhysicsMath.Fnv1aHash(digest, contact.pairKey);
			digest = Mix(Mix(digest, contact.normal), contact.point);
		}
		if (world.TickCount > 61 && landingContact)
			rigidImpactTicks++;
		digest = PhysicsMath.Fnv1aHash(digest, (uint64)soft.contactCount);
		for (int i = 0; i < soft.contactCount; i++)
		{
			if (!world.TryGetSoftContact(i, let contact) || contact.shapeToken != wallToken)
				return false;
			digest = Mix(PhysicsMath.Fnv1aHash(digest, contact.particleToken), contact.impulse);
			softHits++;
		}
		digest = PhysicsMath.Fnv1aHash(digest, (uint64)fluid.contactCount);
		for (int i = 0; i < fluid.contactCount; i++)
		{
			if (!world.TryGetFluidContact(i, let contact) || contact.shapeToken != wallToken)
				return false;
			digest = Mix(PhysicsMath.Fnv1aHash(digest, contact.particleToken), contact.impulse);
			fluidHits++;
		}
		if (world.TryGetClothTear(0, let tear))
		{
			if (world.ClothTearCount != 1 || tear.edgeId != 1 || world.TickCount != 61)
				return false;
			digest = PhysicsMath.Fnv1aHash(digest, tear.a);
			digest = PhysicsMath.Fnv1aHash(digest, tear.b);
			digest = PhysicsMath.Fnv1aHash(digest, tear.copyA);
			digest = PhysicsMath.Fnv1aHash(digest, tear.copyB);
			if (trace != null)
				trace.AppendF("tear tokens {} {} {} {}\n", tear.a, tear.b, tear.copyA, tear.copyB);
			tears++;
		}
		FractureEvent[1] events = default;
		if (world.GetFractureEvents(events) > 0)
		{
			let cut = events[0];
			if (world.GetFractureEvents(default) != 1 || cut.tick != 61 || cut.negative.token >= cut.positive.token)
				return false;
			digest = PhysicsMath.Fnv1aHash(digest, cut.negative.body.index);
			digest = PhysicsMath.Fnv1aHash(digest, cut.positive.body.index);
			if (trace != null)
				trace.AppendF("cut tokens {} {} {}\n", cut.source.token, cut.negative.token, cut.positive.token);
			cuts++;
		}
		if (trace != null)
			trace.AppendF("tick {} 0x{:X16}\n", world.TickCount, digest);
		return true;
	}

	public static bool Record(int32 workers, String output, String trace = null, bool restore = true)
	{
		let world = scope PhysicsWorld(workers);
		if (!BuildMixed(world, let cutSource, let excluded, let wallToken, let landing))
			return false;

		int softHits = 0, fluidHits = 0, tears = 0, cuts = 0, rigidImpactTicks = 0, peakBytes = 0;
		uint64 digest = PhysicsMath.FnvOffsetBasis;
		uint64 config = world.ComputeConfigFingerprint();
		let checkpoint = scope List<uint8>();
		for (int tick = 0; tick <= Ticks; tick++)
		{
			if (tick == 60 && (!QueueCut(world, excluded) || !QueueCut(world, cutSource)))
				return false;
			if (tick % 60 == 0)
			{
				let state = world.ComputeStateHash();
				let queue = world.ComputeSubsystemHashes().queue;
				if (restore)
				{
					let saved = world.SaveCheckpoint(checkpoint);
					let restored = saved == .Ok ? world.RestoreCheckpoint(checkpoint) : saved;
					if (restored != .Ok || world.ComputeStateHash() != state || world.ComputeConfigFingerprint() != config
						|| world.ComputeSubsystemHashes().queue != queue || world.GetPendingCommandCount() != (tick == 60 ? 2 : 0))
					{
						Console.WriteLine(scope $"Mixed checkpoint tick {tick}: save={saved}, restore={restored}, state={world.ComputeStateHash() == state}, config={world.ComputeConfigFingerprint() == config}, pending={world.GetPendingCommandCount()}");
						return false;
					}
					if (tick == 60)
					{
						let truncated = world.RestoreCheckpoint(Span<uint8>(checkpoint.Ptr, checkpoint.Count - 1));
						checkpoint[4] = 6;
						if (truncated == .Ok || world.RestoreCheckpoint(checkpoint) != .UnsupportedVersion
							|| world.ComputeStateHash() != state || world.ComputeSubsystemHashes().queue != queue)
							return false;
					}
				}
				output.AppendF("extensions {} 0x{:X16}\n", tick,
					PhysicsMath.Fnv1aHash(PhysicsMath.Fnv1aHash(PhysicsMath.Fnv1aHash(digest, state), config), queue));
			}
			if (tick == Ticks)
				break;
			if (tick >= 58 && tick < 65)
			{
				ParticleHandle first = default, second = default;
				if (!world.TryResolveSoftParticle(7, out first) || !world.TryResolveSoftParticle(8, out second)
					|| world.AddSoftForce(first, .(10, 0)) != .Success || world.AddSoftForce(second, .(10, 0)) != .Success)
					return false;
			}
			world.Step(Delta);
			if (!TraceTick(world, wallToken, landing, ref digest, ref softHits, ref fluidHits, ref tears, ref cuts, ref rigidImpactTicks, trace))
				return false;
			peakBytes = Math.Max(peakBytes, world.GetMemoryStats().ExtensionBytes);
		}
		if (trace != null)
			trace.AppendF("contacts soft={} fluid={} rigidImpactTicks={} tears={} cuts={} peakReservationBytes={}\n",
				softHits, fluidHits, rigidImpactTicks, tears, cuts, peakBytes);
		return softHits > 0 && fluidHits > 0 && rigidImpactTicks > 0 && tears == 1 && cuts == 1
			&& excluded.IsValid && !cutSource.IsValid && peakBytes <= (16 << 20);
	}

	public static int Trace(int32 workers, bool restore)
	{
		String output = scope .();
		String trace = scope .();
		let valid = Record(workers, output, trace, restore);
		Console.Write(output);
		Console.Write(trace);
		return valid ? 0 : 1;
	}

	private static bool SharedReserveRejection()
	{
		let world = scope PhysicsWorld(0);
		Configure(world);
		if (world.EnableSoftBodies(SoftBodySettings { particleCapacity = ParticleStorage.MaxCapacity }) != .Success)
			return false;
		let hash = world.ComputeStateHash();
		let config = world.ComputeConfigFingerprint();
		let memory = world.GetMemoryStats();
		if (world.EnableFluids(FluidReservation) != .CapacityExceeded
			|| world.ComputeStateHash() != hash || world.ComputeConfigFingerprint() != config
			|| world.GetMemoryStats().TotalBytes != memory.TotalBytes || world.TryGetFluidStatus(?))
			return false;

		world.DisableSoftBodies();
		let fluid = FluidReservation;
		if (world.EnableFluids(fluid) != .Success)
			return false;
		SoftBodySettings soft = .{ particleCapacity = 1, contactCapacity = SoftRigidCoupling.MaxContacts - fluid.contactCapacity,
			clothContactCapacity = 1 };
		let atCapacityHash = world.ComputeStateHash();
		let atCapacityBytes = world.GetMemoryStats().ExtensionBytes;
		if (world.EnableSoftBodies(soft) != .CapacityExceeded || world.ComputeStateHash() != atCapacityHash
			|| world.GetMemoryStats().ExtensionBytes != atCapacityBytes || world.TryGetSoftBodyStatus(?))
			return false;
		soft.contactCapacity--;
		return world.EnableSoftBodies(soft) == .Success && world.GetMemoryStats().ExtensionBytes <= (16 << 20);
	}

	private static bool UnsupportedInteractions()
	{
		let world = scope PhysicsWorld(0);
		Configure(world);
		let boundary = AddCutSource(world, .(0, 6));
		let sensor = AddCutSource(world, .(0, -6));
		let boundaryToken = world.GetColliderToken(world.GetColliderShape(boundary.id, 0));
		if (!world.SetShapeSensor(world.GetColliderShape(sensor.id, 0), true)
			|| world.EnableSoftBodies(SoftBodySettings { particleCapacity = 1, boundaryCapacity = 1 }) != .Success
			|| world.EnableFluids(FluidReservation) != .Success || world.RegisterSoftBoundary(boundaryToken) != .Success)
			return false;
		ParticleHandle soft = default, fluid = default;
		if (world.CreateSoftParticle(ParticleDef { radius = 0.05f, inverseMass = 10, velocity = .(1, 0) }, out soft) != .Success
			|| world.CreateFluidParticle(.Zero, .(-1, 0), out fluid) != .Success
			|| !QueueCut(world, boundary) || !QueueCut(world, sensor))
			return false;
		let lastToken = TokenSource.Last;
		world.Step(Delta);
		if (!world.TryGetSoftParticle(soft, let softState))
			return false;
		if (!world.TryGetFluidParticle(fluid, let fluidState))
			return false;
		return world.GetFractureEvents(default) == 0 && world.GetPendingCommandCount() == 0 && boundary.IsValid && sensor.IsValid
			&& TokenSource.Last == lastToken && softState.definition.position == Vector2D(Delta, 0)
			&& fluidState.definition.position == Vector2D(-Delta, 0);
	}

	// Invoke in a dedicated process. The core token source deliberately never rewinds on restore.
	public static int CheckTokenExhaustion()
	{
		let world = scope PhysicsWorld(0);
		Configure(world);
		let rejected = AddCutSource(world, .(0, -6));
		let lastFit = AddCutSource(world, .(0, 6));
		TokenSource.AdvanceTo(uint32.MaxValue - 4);
		if (!QueueCut(world, lastFit) || !QueueCut(world, rejected))
			return 1;
		world.Step(Delta);
		FractureEvent[1] events = default;
		bool valid = world.GetFractureEvents(events) == 1 && !lastFit.IsValid && rejected.IsValid
			&& world.GetShapeCount(rejected.id) == 1 && world.GetPendingCommandCount() == 0
			&& TokenSource.Last == uint32.MaxValue && events[0].negative.token == uint32.MaxValue - 3
			&& events[0].positive.token == uint32.MaxValue - 1;
		Console.WriteLine(scope $"Fracture token exhaustion: last complete reservation and atomic rejection {valid}");
		if (!valid)
			Console.WriteLine(scope $"last={TokenSource.Last}, events={world.GetFractureEvents(events)}, children={events[0].negative.token}/{events[0].positive.token}, parents={lastFit.IsValid}/{rejected.IsValid}, pending={world.GetPendingCommandCount()}");
		return valid ? 0 : 1;
	}

	private static bool CutTick(PhysicsWorld world, Stopwatch watch = null)
	{
		let source = AddCutSource(world, .(2, 3));
		source.rotation = 0.4f;
		source.velocity = .(2, -1);
		source.angularVelocity = 3;
		if (!QueueCut(world, source))
			return false;
		watch?.Start();
		world.Step(Delta);
		watch?.Stop();
		FractureEvent[1] events = default;
		if (world.GetFractureEvents(events) != 1 || source.IsValid)
			return false;
		world.DestroyBody(events[0].negative.body);
		world.DestroyBody(events[0].positive.body);
		return true;
	}

	private static bool FractureRuntime()
	{
		let world = scope PhysicsWorld(0);
		Configure(world);
		world.Reserve(3, 3, 0, 4);
		for (int tick = 0; tick < 120; tick++)
			if (!CutTick(world))
				return false;
		let capacity = world.GetReusableBufferCapacity();
		let reserved = world.GetMemoryStats().TotalBytes;
		let extensionBytes = world.GetMemoryStats().ExtensionBytes;
		double[3] rates = default;
		Stopwatch watch = scope .();
		for (int sample = 0; sample < rates.Count; sample++)
		{
			watch.Reset();
			for (int tick = 0; tick < 480; tick++)
				if (!CutTick(world, watch))
					return false;
			rates[sample] = 480 / watch.Elapsed.TotalSeconds;
		}
		bool live = true;
		int allocations = 0;
#if BF_PLATFORM_LINUX
		HeapCounter.Start();
#endif
		for (int tick = 0; tick < 480; tick++)
			live &= CutTick(world);
#if BF_PLATFORM_LINUX
		HeapCounter.Stop();
		allocations = HeapCounter.Allocations;
#endif
		double median = Math.Max(Math.Min(rates[0], rates[1]), Math.Min(Math.Max(rates[0], rates[1]), rates[2]));
		let growth = world.GetReusableBufferCapacity() - capacity;
		let endBytes = world.GetMemoryStats().TotalBytes;
		Console.WriteLine(scope $"Fracture stream {rates[0]:F1}/{rates[1]:F1}/{rates[2]:F1} steps/s, median {median:F1}, 480 cuts/sample, {allocations} heap calls, {growth} growth, world bytes {reserved}/{endBytes}, fracture bytes {extensionBytes}");
		return live && median >= 240 && growth == 0 && reserved == endBytes && extensionBytes <= (16 << 20) && allocations == 0;
	}

	public static int Run()
	{
		String output = scope .();
		bool mixed = Record(0, output);
		bool pressure = SharedReserveRejection();
		bool exclusions = UnsupportedInteractions();
		bool runtime = FractureRuntime();
		Console.WriteLine(scope $"extension certification: mixed={mixed}, shared reserve rejection={pressure}, exclusions={exclusions}, fracture stream={runtime}");
		return (mixed && pressure && exclusions && runtime) ? 0 : 1;
	}
}
