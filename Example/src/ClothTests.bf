using System;
using System.Collections;
using System.Diagnostics;
using Stampede2D;
using Stampede2D.Deformables;
using Stampede2D.Globals;

namespace Example;

static class ClothTests
{
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;
		TopologyAndFold();
		Drape();
		Seam(2, 0, true);
		Seam(0, 0, false);
		Saturation();
		CollisionFold();
		CandidateLimit();
		CollisionLifecycle();
		Console.WriteLine(scope $"Cloth: {checks - failures}/{checks} checks passed");
		return failures == 0 ? 0 : 1;
	}

	private static void Check(bool passed, StringView label)
	{
		checks++;
		if (!passed)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {label}");
		}
	}

	private static void Configure(PhysicsWorld world, Vector2D gravity)
	{
		world.gravity = gravity;
		world.useWorldBounds = false;
		var settings = world.solverSettings;
		settings.subSteps = 2;
		world.SetSolverSettings(settings);
	}

	private static ParticleDef Vertex(float x, float y, float inverseMass = 10, float radius = 0.02f)
		=> .{ position = .(x, y), inverseMass = inverseMass, radius = radius };

	private static Vector2D Position(PhysicsWorld world, ParticleHandle handle)
	{
		world.TryGetSoftParticle(handle, let particle);
		return particle.definition.position;
	}

	private static float Area(Vector2D a, Vector2D b, Vector2D c) => 0.5f * Vector2D.Cross(b - a, c - a);

	private static void TopologyAndFold()
	{
		let world = scope PhysicsWorld(0);
		Configure(world, .Zero);
		world.EnableSoftBodies(SoftBodySettings { particleCapacity = 4, constraintCapacity = 8 });
		ParticleDef[4] defs = .(Vertex(0, 0, 0), Vertex(1, 0, 0), Vertex(1, 1), Vertex(0, 1, 0));
		ParticleHandle[4] handles = default;
		ClothTriangle[2] triangles = .(ClothTriangle { a = 0, b = 1, c = 2 }, ClothTriangle { a = 0, b = 2, c = 3 });
		ClothTriangle[2] invalid = triangles;
		let initial = world.ComputeStateHash();
		invalid[1].b = 1;
		Check(world.BuildCloth(defs, invalid, .Default, handles) == .InvalidInput, "reject duplicate directed edge");
		invalid[1] = .{ a = 0, b = 3, c = 2 };
		Check(world.BuildCloth(defs, invalid, .Default, handles) == .InvalidInput, "reject clockwise face");
		invalid[1] = .{ a = 0, b = 2, c = 4 };
		Check(world.BuildCloth(defs, invalid, .Default, handles) == .InvalidInput, "reject invalid index");
		let original = defs[2];
		defs[2].position = .(0.5f, 0);
		Check(world.BuildCloth(defs, triangles, .Default, handles) == .InvalidInput
			&& world.ComputeStateHash() == initial && handles[0].token == 0, "reject zero area atomically");
		defs[2] = original;
		let support = world.AddBody(.(0, 1), isStatic: true);
		var material = ClothMaterial.Default;
		material.stretchCompliance = 0.001f;
		material.areaCompliance = 0.001f;
		material.bendCompliance = 0.001f;
		material.dampingRate = 12;
		SoftBodyStatus status = default;
		Check(world.BuildCloth(defs, triangles, material, handles) == .Success && handles[0].token == 1
			&& world.TryGetSoftBodyStatus(out status) && status.constraintCount == 8 && status.particles.count == 4,
			"strip shares five stretch edges, two areas and one bend at capacity");
		let filled = world.ComputeStateHash();
		Check(world.BuildCloth(defs, triangles, .Default, handles) == .CapacityExceeded
			&& world.ComputeStateHash() == filled, "over-capacity build preserves state and output");
		Check(world.SetSoftAnchor(handles[2], world.GetBodyToken(support.id)) == .InvalidInput
			&& world.SetSoftAnchor(handles[3], world.GetBodyToken(support.id)) == .Success,
			"only pinned vertices may follow a body");
		defs[2].position = .(-0.25f, 0.25f);
		world.SetSoftParticle(handles[2], defs[2]);
		let folded = Area(Position(world, handles[0]), Position(world, handles[2]), Position(world, handles[3]));
		for (int i < 60)
			world.Step();
		let unfolded = Position(world, handles[2]);
		Check(folded < 0 && (unfolded - original.position).Length < 0.03f
			&& Position(world, handles[3]) == .(0, 1), "a folded strip recovers signed area around fixed anchors");
		Console.WriteLine(scope $"Cloth fold signed area {folded}, final vertex ({unfolded.x}, {unfolded.y})");
		world.gravity = .(0, -9.81f);
		for (int i < 120)
			world.Step();
		let sag = unfolded.y - Position(world, handles[2]).y;
		Check(sag > 0 && sag < 0.05f && Position(world, handles[0]) == defs[0].position
			&& Position(world, handles[3]) == defs[3].position, "a pinned strip sags under gravity");
		Console.WriteLine(scope $"Cloth pinned strip sag {sag} m");
	}

	private static void Drape()
	{
		let world = scope PhysicsWorld(0);
		Configure(world, .(0, -9.81f));
		world.EnableSoftBodies(SoftBodySettings { particleCapacity = 64, constraintCapacity = 512, boundaryCapacity = 1, contactCapacity = 64, clothContactCapacity = 64 });
		let baseBody = world.AddBody(.(0, 0.9f), isStatic: true);
		world.RegisterSoftBoundary(world.GetColliderToken(baseBody.AddBoxShape(3, 0.2f)));
		ParticleDef[64] defs = default;
		ParticleHandle[64] handles = default;
		ClothTriangle[98] triangles = default;
		for (int j < 8)
		{
			for (int i < 8)
			{
				defs[8 * j + i] = Vertex(((float)i - 3.5f) * 0.15f, 2 - (float)j * 0.15f,
					(j == 0 && (i == 0 || i == 7)) ? 0 : 40);
				if (i < 7 && j < 7)
				{
					int a = 8 * j + i;
					int t = 2 * (7 * j + i);
					triangles[t] = .{ a = a + 8, b = a + 9, c = a + 1 };
					triangles[t + 1] = .{ a = a + 8, b = a + 1, c = a };
				}
			}
		}
		let built = world.BuildCloth(defs, triangles, .Default, handles);
		Check(built == .Success, "build frozen drape mesh");
		if (built != .Success)
			return;
		world.TryGetSoftBodyStatus(let reserved);
#if !STAMPEDE_NO_THREADS
		let checkpoint = scope List<uint8>();
		let one = scope PhysicsWorld(1);
		let four = scope PhysicsWorld(4);
		bool parity = world.SaveCheckpoint(checkpoint) == .Ok && one.RestoreCheckpoint(checkpoint) == .Ok
			&& four.RestoreCheckpoint(checkpoint) == .Ok;
#endif
		uint64 digest = PhysicsMath.FnvOffsetBasis;
		float peakEdge = 0, peakArea = 0, peakDepth = 0;
		int inverted = 0, contacts = 0, peakTick = 0;
		bool finite = true;
		Vector2D[64] positions = default;
		Stopwatch watch = scope .();
		double[3] rates = default;
		for (int tick < 1560)
		{
			int sample = (tick >= 120) ? (tick - 120) / 480 : -1;
			if (sample >= 0)
				watch.Start();
			world.Step();
			if (sample >= 0)
				watch.Stop();
			if (tick >= 120 && (tick - 119) % 480 == 0)
			{
				rates[sample] = 480.0 / watch.Elapsed.TotalSeconds;
				watch.Reset();
			}
			if (tick >= 600)
				continue;
			finite &= world.TryGetSoftBodyStatus(let status) && status.lastResult == .Success;
			contacts = status.contactCount;
			let hash = world.ComputeStateHash();
			digest = PhysicsMath.Fnv1aHash(digest, hash);
#if !STAMPEDE_NO_THREADS
			one.Step();
			four.Step();
			parity &= one.ComputeStateHash() == hash && four.ComputeStateHash() == hash;
#endif
			for (int i < handles.Count)
			{
				let p = Position(world, handles[i]);
				positions[i] = p;
				peakDepth = Math.Max(peakDepth, Math.Max(0, 1.02f - p.y));
				finite &= PhysicsMath.Abs(p.x) <= float.MaxValue && PhysicsMath.Abs(p.y) <= float.MaxValue;
			}
			for (let face in triangles)
			{
				float rest = Area(defs[face.a].position, defs[face.b].position, defs[face.c].position);
				float area = Area(positions[face.a], positions[face.b], positions[face.c]);
				inverted += (area <= 0) ? 1 : 0;
				peakArea = Math.Max(peakArea, PhysicsMath.Abs(area - rest) / rest);
				float error = Math.Max(EdgeError(defs, positions, face.a, face.b), Math.Max(
					EdgeError(defs, positions, face.b, face.c), EdgeError(defs, positions, face.c, face.a)));
				if (error > peakEdge)
				{
					peakEdge = error;
					peakTick = tick + 1;
				}
			}
		}
		Check(finite && peakEdge <= 0.15f && peakArea <= 0.35f && inverted == 0 && peakDepth <= 0.01f && contacts >= 1,
			"frozen drape meets strain, area, inversion, penetration and contact bounds");
		Check(positions[0] == defs[0].position && positions[7] == defs[7].position, "sheet corners stay pinned");
#if !STAMPEDE_NO_THREADS
		Check(parity, "drape state matches every tick with one and four workers");
#endif
		double median = Math.Max(Math.Min(rates[0], rates[1]), Math.Min(Math.Max(rates[0], rates[1]), rates[2]));
		Check(median >= 240, "frozen drape throughput meets 240 steps/s");
#if BF_PLATFORM_LINUX
		HeapCounter.Start();
		for (int i < 480)
			world.Step();
		HeapCounter.Stop();
		Check(HeapCounter.Allocations == 0, "warmed drape steps allocate zero heap calls");
		Console.WriteLine(scope $"Cloth drape allocator calls {HeapCounter.Allocations}");
#endif
		world.TryGetSoftBodyStatus(let live);
		Check(live.lastResult == .Success && live.contactCount > 0 && live.reservedBytes == reserved.reservedBytes
			&& live.reservedBytes <= 16 * 1024 * 1024 && live.particles.count == reserved.particles.count
			&& live.constraintCount == reserved.constraintCount, "live cloth stays within its reserved capacity");
		Console.WriteLine(scope $"Cloth drape edge {peakEdge} at tick {peakTick}, area {peakArea}, depth {peakDepth}, inverted {inverted}, contacts {contacts}");
		Console.WriteLine(scope $"Cloth drape rates {rates[0]}, {rates[1]}, {rates[2]} steps/s, rows {live.constraintCount}, particles {live.particles.count}, bytes {live.reservedBytes}");
		Console.WriteLine(scope $"Cloth drape parity hash {digest:X16}");
	}

	private static float EdgeError(Span<ParticleDef> definitions, Span<Vector2D> current, int a, int b)
	{
		float rest = (definitions[b].position - definitions[a].position).Length;
		return PhysicsMath.Abs((current[b] - current[a]).Length - rest) / rest;
	}

	// The loose end of an in-plane strip is placed on a non-neighbor vertex.
	// High compliance isolates disk contact from the strip's restoring force.
	private static bool BuildFold(PhysicsWorld world, Span<ParticleHandle> handles)
	{
		ParticleDef[8] defs = default;
		ClothTriangle[6] faces = default;
		for (int i < 4)
		{
			defs[i] = Vertex(i, 0, 0, 0.08f);
			defs[i + 4] = Vertex(i, 1, i == 3 ? 10 : 0, 0.08f);
			if (i < 3)
			{
				faces[2 * i] = .{ a = i, b = i + 1, c = i + 5 };
				faces[2 * i + 1] = .{ a = i, b = i + 5, c = i + 4 };
			}
		}
		ClothMaterial material = .{ stretchCompliance = 1000, areaCompliance = 1000, bendCompliance = 1000 };
		return world.BuildCloth(defs, faces, material, handles) == .Success;
	}

	private static void CollisionFold()
	{
		let world = scope PhysicsWorld(0);
		Configure(world, .Zero);
		Check(world.EnableSoftBodies(SoftBodySettings { clothContactCapacity = 1025 }) == .CapacityExceeded
			&& world.EnableSoftBodies(SoftBodySettings { particleCapacity = 8, constraintCapacity = 30,
				clothContactCapacity = 1 }) == .Success, "cloth contact capacity rejects over-limit reservations");
		ParticleHandle[8] handles = default;
		if (!BuildFold(world, handles))
		{
			Check(false, "build fold fixture");
			return;
		}
		world.SetSoftParticle(handles[7], Vertex(2, 1, 10, 0.08f));
		world.Step();
		world.TryGetSoftBodyStatus(let adjacent);
		let before = world.ComputeStateHash();
		world.Step(0.02f);
		Check(adjacent.clothContactCount == 0 && world.ComputeStateHash() == before,
			"adjacent disks are excluded and invalid ticks retain state");
		world.SetSoftParticle(handles[7], Vertex(0, 0.03f, 10, 0.08f));
#if !STAMPEDE_NO_THREADS
		let beforeContact = scope List<uint8>();
		let one = scope PhysicsWorld(1);
		let four = scope PhysicsWorld(4);
		bool workerParity = world.SaveCheckpoint(beforeContact) == .Ok && one.RestoreCheckpoint(beforeContact) == .Ok
			&& four.RestoreCheckpoint(beforeContact) == .Ok;
		one.Step();
		four.Step();
#endif
		world.Step();
#if !STAMPEDE_NO_THREADS
		Check(workerParity && world.ComputeStateHash() == one.ComputeStateHash() && world.ComputeStateHash() == four.ComputeStateHash(),
			"active self-contact matches across inline, one and four workers");
#endif
		let distance = Position(world, handles[7]).Length;
		bool contact = world.TryGetClothSelfContact(0, let hit);
		Check(contact && hit.particleA == handles[0].token && hit.particleB == handles[7].token
			&& hit.depth >= 0.12f && distance >= 0.159f && !world.TryGetClothSelfContact(1, ?),
			"fold separates non-neighbors at the summed radii and reports ordered tokens");
		DebugLine2D[1] lines = default;
		Check(world.DebugLines(.SoftBodies, lines) > 1 && lines[0].a == hit.point,
			"soft debug geometry includes the self-contact normal");

		let checkpoint = scope List<uint8>();
		let replay = scope List<uint8>();
		let peer = scope PhysicsWorld(0);
		world.SaveSnapshot();
		let hash = world.ComputeStateHash();
		ClothSelfContact restoredHit = default;
		bool restored = world.SaveCheckpoint(checkpoint) == .Ok && peer.RestoreCheckpoint(checkpoint) == .Ok
			&& peer.ComputeStateHash() == hash && peer.TryGetClothSelfContact(0, out restoredHit)
			&& restoredHit.particleA == hit.particleA && restoredHit.normal == hit.normal;
		restored &= world.SaveReplayCapture(replay, world.fixedDeltaTime, 31) == .Ok
			&& peer.RestoreReplayCapture(replay, ?) == .Ok && peer.ComputeStateHash() == hash
			&& peer.RestoreReplayCapture(((Span<uint8>)replay).Slice(0, replay.Count - 1), ?) != .Ok
			&& peer.ComputeStateHash() == hash;
		world.Step();
		peer.Step();
		restored &= world.ComputeStateHash() == peer.ComputeStateHash() && world.RestoreSnapshot()
			&& world.ComputeStateHash() == hash && world.TryGetClothSelfContact(0, ?);
		Check(restored, "snapshot and checkpoint restore cloth grouping and published self-contact geometry");
		world.TryResolveSoftParticle(handles[7].token, let restoredEnd);
		ParticleHandle reused = default;
		Check(world.RemoveSoftParticle(handles[7]) == .InvalidHandle
			&& world.RemoveSoftParticle(restoredEnd) == .Success
			&& world.CreateSoftParticle(Vertex(0, 0, 10, 0.08f), out reused) == .Success
			&& reused.index == restoredEnd.index, "restored handles are world-local and freed slots are reusable");
		world.Step();
		world.TryGetSoftBodyStatus(let recycled);
		Check(recycled.clothContactCount == 0 && Position(world, reused) == .Zero,
			"ordinary particles do not inherit cloth membership from a reused slot");

		// Two pinned disks overlap the loose endpoint. A one-event buffer retains
		// the lower key while the solver still processes the other contact.
		world.DisableSoftBodies();
		world.EnableSoftBodies(SoftBodySettings { particleCapacity = 8, constraintCapacity = 30, clothContactCapacity = 1 });
		BuildFold(world, handles);
		world.SetSoftParticle(handles[0], Vertex(0, 0, 0, 0.5f));
		world.SetSoftParticle(handles[1], Vertex(1, 0, 0, 0.5f));
		world.SetSoftParticle(handles[7], Vertex(0.5f, 0.4f, 10, 0.5f));
		world.Step();
		world.TryGetSoftBodyStatus(let limited);
		ClothSelfContact lowest = default;
		Check(limited.clothContactsSaturated && limited.clothContactCount == 1
			&& world.TryGetClothSelfContact(0, out lowest) && lowest.particleA == handles[0].token,
			"self-contact capacity preserves the lowest encountered key and reports saturation");
		Console.WriteLine(scope $"Cloth contact capacity count {limited.clothContactCount}, saturated {limited.clothContactsSaturated}, first key {lowest.particleA}/{lowest.particleB}");
		Console.WriteLine(scope $"Cloth fold separation {distance} m, initial depth {hit.depth} m, reserved {limited.reservedBytes} bytes, hash {hash:X16}");
	}

	private static void CandidateLimit()
	{
		let world = scope PhysicsWorld(0);
		Configure(world, .Zero);
		world.EnableSoftBodies(SoftBodySettings { particleCapacity = 144, constraintCapacity = 640,
			clothContactCapacity = 1 });
		ParticleDef[144] defs = default;
		ClothTriangle[142] faces = default;
		ParticleHandle[144] handles = default;
		for (int i < 72)
		{
			defs[2 * i] = Vertex(0, i, 0, 100);
			defs[2 * i + 1] = Vertex(1, i, 0, 100);
			if (i < 71)
			{
				faces[2 * i] = .{ a = 2 * i, b = 2 * i + 1, c = 2 * i + 3 };
				faces[2 * i + 1] = .{ a = 2 * i, b = 2 * i + 3, c = 2 * i + 2 };
			}
		}
		bool built = world.BuildCloth(defs, faces, .Default, handles) == .Success;
		world.Step();
		world.TryGetSoftBodyStatus(let status);
		Check(built && status.lastResult == .Success && status.clothCandidateLimitReached
			&& !status.clothContactsSaturated && status.clothContactCount == 0,
			"dense sweep reports its work limit independently of event capacity");
		Console.WriteLine(scope $"Cloth sweep limit reached {status.clothCandidateLimitReached}, vertices {status.particles.count}");
	}

	private static void CollisionLifecycle()
	{
		let world = scope PhysicsWorld(0);
		Configure(world, .(0, -9.81f));
		var platform = world.AddBody(.Zero);
		platform.motion = .Kinematic;
		platform.velocity = .(0, 0.03f);
		uint32 floor = world.GetColliderToken(platform.AddBoxShape(8, 0.2f));
		let wall = world.AddBody(.(0.42f, 0.3f), isStatic: true);
		uint32 side = world.GetColliderToken(wall.AddBoxShape(0.2f, 4));
		ParticleHandle[8] handles = default;
		int tears = 0, tearContacts = 0, floorContacts = 0, sideContacts = 0;
		float peakDepth = 0;
		let watch = scope Stopwatch();
		watch.Start();
		int peakBytes = 0;
		bool valid = true, detached = true, excluded = true;
		for (int cycle < 16)
		{
			valid &= world.EnableSoftBodies(SoftBodySettings { particleCapacity = 8, constraintCapacity = 18,
				boundaryCapacity = 2, seamCapacity = 1, contactCapacity = 16, clothContactCapacity = 16 }) == .Success;
			valid &= world.RegisterSoftBoundary(floor) == .Success && world.RegisterSoftBoundary(side) == .Success;
			float y = platform.position.y + 0.12f;
			valid &= BuildSeam(world, y, 0.05f, 0, handles, let edge) == .Success && edge == 1;
			valid &= world.SetSoftAnchor(handles[0], world.GetBodyToken(platform.id), .(-0.3f, 0.12f)) == .Success;
			world.TryGetSoftBodyStatus(let reserved);
			peakBytes = Math.Max(peakBytes, reserved.reservedBytes);
			for (int i < 48)
			{
				if (i == 3)
				{
					detached &= world.SetSoftAnchor(handles[0], 0) == .Success;
					world.TryGetSoftParticle(handles[0], let state);
					var released = state.definition;
					released.inverseMass = 10;
					detached &= world.SetSoftParticle(handles[0], released) == .Success;
				}
				world.AddSoftForce(handles[5], .(8, 0));
				world.AddSoftForce(handles[6], .(8, 0));
				world.Step();
				world.TryGetSoftBodyStatus(let status);
				valid &= status.lastResult == .Success && status.particles.count == 8
					&& status.reservedBytes == reserved.reservedBytes && status.anchorCount == (i < 3 ? 1 : 0);
				tears += world.ClothTearCount;
				if (world.ClothTearCount > 0 && status.contactCount > 0)
					tearContacts++;
				for (int j < status.contactCount)
				{
					world.TryGetSoftContact(j, let rigid);
					floorContacts += rigid.shapeToken == floor ? 1 : 0;
					sideContacts += rigid.shapeToken == side ? 1 : 0;
				}
				for (int j < status.clothContactCount)
				{
					world.TryGetClothSelfContact(j, let self);
					if (i < 2)
						excluded &= !(self.particleA == handles[1].token && self.particleB == handles[4].token)
							&& !(self.particleA == handles[2].token && self.particleB == handles[7].token);
				}
				for (int j < handles.Count)
				{
					if (j == 3 || (j == 0 && i < 3))
						continue;
					let point = Position(world, handles[j]);
					peakDepth = Math.Max(peakDepth, Math.Max(platform.position.y + 0.12f - point.y, point.x - 0.30f));
				}
			}
			world.DisableSoftBodies();
			valid &= !world.TryGetSoftBodyStatus(?) && !world.TryGetClothSelfContact(0, ?);
		}
		Check(valid && excluded && tears == 16 && tearContacts == 16 && peakBytes <= 16777216,
			"repeated create, tear under rigid contact, and destroy preserve seam exclusions and reservations");
		Check(detached && floorContacts > 0 && sideContacts > 0 && peakDepth <= 0.01f,
			"released pin and moving platform resolve against the rigid corner");
		watch.Stop();
		Console.WriteLine(scope $"Cloth lifecycle: tears {tears}, tears under contact {tearContacts}, floor {floorContacts}, wall {sideContacts}, peak depth {peakDepth} m, peak reserved {peakBytes} bytes, elapsed {watch.Elapsed.TotalSeconds} s");
	}

	public static int Sample()
	{
		let world = scope PhysicsWorld(0);
		Configure(world, .Zero);
		if (world.EnableSoftBodies(SoftBodySettings { particleCapacity = 8, constraintCapacity = 30,
			clothContactCapacity = 8 }) != .Success)
			return 1;
		ParticleHandle[8] handles = default;
		if (!BuildFold(world, handles) || world.SetSoftParticle(handles[7], Vertex(0, 0.03f, 10, 0.08f)) != .Success)
			return 1;
		world.Step();
		for (int i < handles.Count)
		{
			let point = Position(world, handles[i]);
			Console.WriteLine(scope $"vertex {i} ({point.x}, {point.y}) m");
		}
		if (!world.TryGetClothSelfContact(0, let hit))
			return 1;
		Console.WriteLine(scope $"contact {hit.particleA}/{hit.particleB}: {hit.depth} m overlap");
		return 0;
	}

	private static ParticleResult BuildSeam(PhysicsWorld world, float y, float reaction, float strain,
		Span<ParticleHandle> handles, out uint32 id)
	{
		ParticleDef[8] defs = .(Vertex(-0.3f, y, 0), Vertex(0, y), Vertex(0, y + 0.3f), Vertex(-0.3f, y + 0.3f, 0),
			Vertex(0, y), Vertex(0.3f, y), Vertex(0.3f, y + 0.3f), Vertex(0, y + 0.3f));
		ClothTriangle[4] faces = .(ClothTriangle { a = 0, b = 1, c = 2 }, ClothTriangle { a = 0, b = 2, c = 3 },
			ClothTriangle { a = 4, b = 5, c = 6 }, ClothTriangle { a = 4, b = 6, c = 7 });
		ClothSeamDef[1] seams = .(ClothSeamDef { a = 1, b = 2, copyA = 4, copyB = 7, reactionForce = reaction, openingStrain = strain });
		uint32[1] ids = default;
		let result = world.BuildCloth(defs, faces, .Default, handles, seams, ids);
		id = ids[0];
		return result;
	}

	private static void Seam(float reaction, float strain, bool enabled)
	{
		let world = scope PhysicsWorld(0);
		Configure(world, .Zero);
		world.EnableSoftBodies(SoftBodySettings { particleCapacity = 8, constraintCapacity = 18, seamCapacity = 1, clothContactCapacity = 16 });
		let support = world.AddBody(.(-0.3f, 1), isStatic: true);
		ParticleHandle[8] handles = default;
		let built = BuildSeam(world, 1, reaction, strain, handles, let id);
		Check(built == .Success && id == 1, "author a pre-split seam at capacity");
		if (built != .Success)
			return;
		let full = world.ComputeStateHash();
		Check(BuildSeam(world, 2, reaction, strain, handles, ?) == .CapacityExceeded
			&& world.ComputeStateHash() == full && world.RemoveSoftParticle(handles[1]) == .InvalidInput,
			"failed builds and deletion of tracked seam endpoints are atomic");
		Check(world.SetSoftAnchor(handles[0], world.GetBodyToken(support.id)) == .Success,
			"anchor a fixed vertex independently of seam ownership");
		int first = 0, events = 0;
		bool valid = true;
		for (int tick = 1; tick <= 240; tick++)
		{
			if (tick <= 180)
			{
				Vector2D force = .((tick <= 120) ? 0.1f : 10, 0);
				world.AddSoftForce(handles[5], force);
				world.AddSoftForce(handles[6], force);
			}
			world.Step();
			valid &= world.TryGetSoftBodyStatus(let status) && status.lastResult == .Success;
			if (world.TryGetClothTear(0, let tear))
			{
				first = tick;
				events += world.ClothTearCount;
				valid &= tear.edgeId == id && tear.a == handles[1].token && tear.copyA == handles[4].token;
			}
		}
		float opening = (Position(world, handles[4]) - Position(world, handles[1])).Length;
		float mass = 0;
		for (let handle in handles)
		{
			valid &= world.TryGetSoftParticle(handle, let state);
			if (state.definition.inverseMass > 0)
				mass += 1 / state.definition.inverseMass;
		}
		SoftBodyStatus final = default;
		Check(valid && world.TryGetSoftBodyStatus(out final) && final.particles.count == 8
			&& mass == 6 * (1.0f / 10.0f), "seam preserves count, identities and exact authored masses");
		Check(enabled ? (events == 1 && first > 120 && first <= 180 && opening >= 0.1f)
			: (events == 0 && opening < 1e-5f), "frozen loaded seam tears once only when enabled");
		Console.WriteLine(scope $"Cloth seam enabled {enabled}, first {first}, events {events}, opening {opening}, mass {mass}");
	}

	private static void Saturation()
	{
		let world = scope PhysicsWorld(0);
		Configure(world, .Zero);
		world.EnableSoftBodies(SoftBodySettings { particleCapacity = 40, constraintCapacity = 90, seamCapacity = 5, clothContactCapacity = 32 });
		ParticleHandle[40] handles = default;
		bool built = true;
		for (int i < 5)
		{
			let result = BuildSeam(world, (float)(2 * i + 1), 0, 0.0001f, Span<ParticleHandle>(&handles[8 * i], 8), let id);
			built &= result == .Success && id == (uint32)(i + 1);
		}
		Check(built, "five strain-triggered seams receive stable ordered IDs");
		if (!built)
			return;
		for (int tick < 2)
		{
			for (int i < 5)
				world.AddSoftForce(handles[8 * i + 4], .(500, 0));
			world.Step();
		}
		let pending = scope List<uint8>();
		Check(world.ClothTearCount == 0 && world.SaveCheckpoint(pending) == .Ok,
			"two above-threshold ticks queue tears for the following boundary");
#if BF_PLATFORM_LINUX
		HeapCounter.Start();
#endif
		world.Step();
#if BF_PLATFORM_LINUX
		HeapCounter.Stop();
		Check(HeapCounter.Allocations == 0, "bounded tear commit allocates zero heap calls");
#endif
		let firstHash = world.ComputeStateHash();
		bool ordered = world.ClothTearCount == 4;
		for (int i < 4)
			ordered &= world.TryGetClothTear(i, let tear) && tear.edgeId == (uint32)(i + 1);
		Check(ordered, "strain ties commit the four smallest edge IDs");
		world.Step(1.0f / 30.0f);
		Check(world.ClothTearCount == 4, "rejected ticks preserve tear events");
		let completed = scope List<uint8>();
		world.SaveCheckpoint(completed);
		world.Step();
		let lastHash = world.ComputeStateHash();
		ClothTear fifth = default;
		Check(world.ClothTearCount == 1 && world.TryGetClothTear(0, out fifth) && fifth.edgeId == 5,
			"excess pending tear commits at the next boundary");
		let peer = scope PhysicsWorld(0);
		Check(peer.RestoreCheckpoint(completed) == .Ok && peer.ClothTearCount == 4
			&& peer.ComputeStateHash() == firstHash && !peer.TryGetSoftParticle(handles[1], ?),
			"checkpoint preserves published tears and rejects foreign handles");
		Check(Continue(peer, pending, firstHash, lastHash), "checkpoint restores pending tears and exact continuation");
#if !STAMPEDE_NO_THREADS
		let one = scope PhysicsWorld(1);
		let four = scope PhysicsWorld(4);
		Check(Continue(one, pending, firstHash, lastHash) && Continue(four, pending, firstHash, lastHash),
			"pending tears are worker-count invariant");
#endif
		let before = peer.ComputeStateHash();
		Check(peer.RestoreCheckpoint(Span<uint8>(pending.Ptr, pending.Count - 1)) != .Ok
			&& peer.ComputeStateHash() == before, "truncated checkpoint rolls back");
		Console.WriteLine(scope $"Cloth tear parity hashes {firstHash:X16} {lastHash:X16}");
	}

	private static bool Continue(PhysicsWorld world, List<uint8> pending, uint64 first, uint64 last)
	{
		if (world.RestoreCheckpoint(pending) != .Ok)
			return false;
		world.Step();
		if (world.ComputeStateHash() != first || world.ClothTearCount != 4)
			return false;
		world.Step();
		return world.ComputeStateHash() == last && world.ClothTearCount == 1;
	}
}
