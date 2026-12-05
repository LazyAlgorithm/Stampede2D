using System;
using System.Collections;
using System.Diagnostics;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Deformables;
using Stampede2D.Fluids;
using Stampede2D.Globals;

namespace Example;

static class FluidGateTests
{
	private const float Tick = 1.0f / 60.0f;
	private const int DamCount = 256;
	private static int checks;
	private static int failures;
#if BF_PLATFORM_LINUX
	private static Object probe;
#endif

	public static int Run()
	{
		checks = failures = 0;
		Exchange();
		Replay();
		Paddle();
		Shapes();
		Viscosity();
		Floating();
		LifecycleAndFailures();
		DamAndRuntime();
		Console.WriteLine(scope $"Fluid gate: {checks - failures}/{checks} checks passed");
		return failures == 0 ? 0 : 1;
	}

	private static bool Check(bool condition, StringView label)
	{
		checks++;
		if (!condition)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {label}");
		}
		return condition;
	}

	private static void Configure(PhysicsWorld world, Vector2D gravity = .Zero)
	{
		world.gravity = gravity;
		world.fixedDeltaTime = Tick;
		world.useWorldBounds = false;
		var settings = world.solverSettings;
		settings.subSteps = 2;
		world.SetSolverSettings(settings);
	}

	private static FluidSettings Settings(int capacity, int boundaries, int contacts, bool water = false)
	{
		FluidParameters parameters = water ? FluidSolverTests.[Friend]Parameters()
			: .{ particleRadius = 0.05f, supportRadius = 0.2f, particleMass = 0.1f, restDensity = 10 };
		return .{ parameters = parameters, particleCapacity = capacity, pairCapacity = FluidStorage.MaxPairCapacity(capacity),
			boundaryCapacity = boundaries, contactCapacity = contacts };
	}

	private static bool Step(PhysicsWorld world, out FluidStatus status)
	{
		world.Step();
		return world.TryGetFluidStatus(out status) && status.stepped && status.result == .Success && status.completedSubsteps == 2;
	}

	private static void Exchange()
	{
		let world = scope PhysicsWorld(0);
		Configure(world);
		let wall = world.AddBody(.Zero, mass: 2);
		wall.angularDamping = 0;
		let token = world.GetColliderToken(wall.AddBoxShape(0.2f, 1));
		if (!Check(world.EnableFluids(Settings(1, 1, 1)) == .Success
			&& world.RegisterFluidBoundary(token) == .Success, "reserve dynamic exchange fixture"))
			return;
		world.CreateFluidParticle(.(-0.20f, 0.25f), .(2, 0), let handle);

		const float Inertia = 2.0f * (0.2f * 0.2f + 1) / 12;
		float peakLinear = 0, peakAngular = 0, peakDepth = 0;
		int contacts = 0;
		bool valid = true;
		for (int i < 15)
		{
			valid &= Step(world, let status) && world.GetContactEventCount() == 0;
			valid &= world.TryGetFluidParticle(handle, let particle);
			let position = particle.definition.position;
			let p = particle.definition.velocity * 0.1f;
			let q = wall.velocity * 2;
			float angular = Vector2D.Cross(position, p) + Vector2D.Cross(wall.position, q) + wall.angularVelocity * Inertia;
			peakLinear = Math.Max(peakLinear, (p + q - .(0.2f, 0)).Length);
			peakAngular = Math.Max(peakAngular, Math.Abs(angular + 0.05f));
			let local = (position - wall.position).Rotate(-wall.rotation);
			float dx = Math.Abs(local.x) - 0.1f, dy = Math.Abs(local.y) - 0.5f;
			Vector2D outside = .(Math.Max(0, dx), Math.Max(0, dy));
			peakDepth = Math.Max(peakDepth, 0.05f - outside.Length - Math.Min(0, Math.Max(dx, dy)));
			if (world.TryGetFluidContact(0, let contact))
			{
				valid &= status.contactCount == 1 && contact.shapeToken == token && contact.particleToken == handle.token;
				contacts++;
			}
		}
		Check(valid && contacts >= 1 && wall.velocity.x >= 0.01f && wall.angularVelocity <= -0.01f,
			"frozen off-center dynamic wall exchanges linear and angular momentum");
		Check(peakLinear <= 1e-5f && peakAngular <= 0.001f && peakDepth <= 0.01f,
			"frozen rigid-fluid linear/angular momentum and penetration budgets");
		Console.WriteLine(scope $"Fluid exchange contacts={contacts} vx={wall.velocity.x:F8} spin={wall.angularVelocity:F8} dp={peakLinear:F9} dL={peakAngular:F9} depth={peakDepth:F9}");
	}

	private static void Paddle()
	{
		for (int trial < 4)
		{
			let world = scope PhysicsWorld(0);
			Configure(world);
			// In one tick the paddle moves completely through the initial center.
			let paddle = world.AddBody(.(-0.3f, 0));
			paddle.motion = .Kinematic;
			paddle.velocity = .(30, 0);
			let shape = paddle.AddBoxShape(0.1f, 1);
			if (trial == 1)
				world.SetShapeSensor(shape, true);
			if (trial == 2)
				world.SetShapeCollisionFilter(shape, .(2, 2));
			if (trial == 3)
				paddle.velocity = .(0.5f, 0);

			world.EnableFluids(Settings(1, 1, 1));
			world.RegisterFluidBoundary(world.GetColliderToken(shape));
			world.CreateFluidParticle(trial == 3 ? .(-0.2f, 0) : .Zero, .Zero, let handle);
			bool valid = Step(world, let status);
			valid &= world.TryGetFluidParticle(handle, let state);
			if (trial == 0 || trial == 3)
				valid &= status.contactCount == 1 && state.definition.position.x >= paddle.position.x + 0.099f
					&& Math.Abs(state.definition.velocity.x - paddle.velocity.x) < 0.0001f;
			else
				valid &= status.contactCount == 0 && state.definition.position == .Zero;
			Check(valid, scope $"moving paddle, sensor and collision filter trial {trial}");
		}
	}

	private static void Shapes()
	{
		for (int kind < 3)
		{
			let world = scope PhysicsWorld(0);
			Configure(world);
			let wall = world.AddBody(.Zero, isStatic: true);
			Vector2D[4] corners = .(.(-0.01f, -1), .(0.01f, -1), .(0.01f, 1), .(-0.01f, 1));
			ColliderDesc desc = default;
			switch (kind)
			{
			case 0: desc = .Circle(0.01f);
			case 1: desc = .Capsule(1, 0.01f);
			case 2: desc = .Polygon(.(&corners[0], 4));
			}
			let id = world.AddCollider(wall.id, desc, .Zero, .(), localAngle: kind == 1 ? PhysicsMath.Pi / 2 : 0);
			world.EnableFluids(Settings(1, 1, 1));
			bool valid = world.RegisterFluidBoundary(world.GetColliderToken(id)) == .Success;
			valid &= world.CreateFluidParticle(.(-0.1f, 0), .(16, 0), let handle) == .Success;
			valid &= Step(world, let status);
			valid &= world.TryGetFluidParticle(handle, let state);
			Check(valid && status.contactCount == 1 && Math.Abs(state.definition.position.x + 0.06f) < 0.001f
				&& Math.Abs(state.definition.velocity.x) < 0.001f, scope $"supported convex boundary kind {kind} sweeps the particle");
		}
	}

	private static void Viscosity()
	{
		double[2] energy = default;
		for (int trial < 2)
		{
			let world = scope PhysicsWorld(0);
			Configure(world);
			var settings = Settings(64, 0, 0, true);
			settings.parameters.viscosity = trial == 0 ? 0 : 0.8f;
			bool valid = world.EnableFluids(settings) == .Success;
			for (int y < 8)
			{
				float speed = (y & 1) == 0 ? 0.4f : -0.4f;
				for (int x < 8)
					valid &= world.CreateFluidParticle(.(0.08f * x, 0.08f * y), .(speed, 0), ?) == .Success;
			}

			double initialAngular = 0, peakLinear = 0, peakAngular = 0;
			for (int tick <= 10)
			{
				if (tick > 0)
					valid &= Step(world, ?);
				double px = 0, py = 0, angular = 0, kinetic = 0;
				for (int i < 64)
				{
					valid &= world.TryGetFluidParticleAt(i, ?, let state);
					let vx = (double)state.definition.velocity.x;
					let vy = (double)state.definition.velocity.y;
					let x = (double)state.definition.position.x - 0.28;
					let y = (double)state.definition.position.y - 0.28;
					let mass = (double)settings.parameters.particleMass;
					px += mass * vx;
					py += mass * vy;
					angular += mass * (x * vy - y * vx);
					kinetic += 0.5 * mass * (vx * vx + vy * vy);
				}
				if (tick == 0)
					initialAngular = angular;
				peakLinear = Math.Max(peakLinear, Math.Sqrt(px * px + py * py));
				peakAngular = Math.Max(peakAngular, Math.Abs(angular - initialAngular));
				energy[trial] = kinetic;
			}
			Check(valid && peakLinear <= 1e-5 && peakAngular <= 1e-4, "world fluid satisfies the frozen shear momentum budgets");
			Console.WriteLine(scope $"World fluid shear viscosity={settings.parameters.viscosity:F1} energy={energy[trial]:F8} J dp={peakLinear:E3} dL={peakAngular:E3}");
		}
		Check(energy[0] > 0 && energy[1] > 0 && energy[1] / energy[0] <= 0.97, "world fluid satisfies the frozen shear viscosity energy ratio");
	}

	private static bool AddTank(PhysicsWorld world, int width, float height)
	{
		let bottom = world.AddBody(.(width * 0.5f, -0.1f), isStatic: true);
		let top = world.AddBody(.(width * 0.5f, height + 0.1f), isStatic: true);
		let left = world.AddBody(.(-0.1f, height * 0.5f), isStatic: true);
		let right = world.AddBody(.(width + 0.1f, height * 0.5f), isStatic: true);
		return world.RegisterFluidBoundary(world.GetColliderToken(bottom.AddBoxShape(width + 0.4f, 0.2f))) == .Success
			&& world.RegisterFluidBoundary(world.GetColliderToken(top.AddBoxShape(width + 0.4f, 0.2f))) == .Success
			&& world.RegisterFluidBoundary(world.GetColliderToken(left.AddBoxShape(0.2f, height))) == .Success
			&& world.RegisterFluidBoundary(world.GetColliderToken(right.AddBoxShape(0.2f, height))) == .Success;
	}

	private static void Floating()
	{
		uint64 dryAndWet = 0, wetOnly = 0;
		for (int trial < 2)
		{
			let world = scope PhysicsWorld(0);
			Configure(world, .(0, -9.81f));
			var settings = Settings(72, 5, 72, true);
			settings.parameters.viscosity = 0.3f;
			world.EnableFluids(settings);
			bool valid = AddTank(world, 1, 1);
			let floatBody = world.AddBody(.(0.5f, 0.55f), mass: 0.02f);
			floatBody.angularDamping = 0;
			let floatToken = world.GetColliderToken(floatBody.AddBoxShape(0.5f, 0.1f));
			valid &= world.RegisterFluidBoundary(floatToken) == .Success;
			if (trial == 1)
			{
				let region = world.AddBody(.(0.5f, 0.5f), isStatic: true);
				let shape = region.AddBoxShape(2, 3);
				world.SetShapeSensor(shape, true);
				valid &= world.SetShapeEffector(shape, .Fluid(2, 4, 1));
			}
			for (int y < 6)
				for (int x < 12)
					valid &= world.CreateFluidParticle(.(0.06f + 0.08f * x, 0.04f + 0.08f * y), .Zero, ?) == .Success;
			double support = 0;
			uint64 trajectory = PhysicsMath.FnvOffsetBasis;
			for (int tick < 120)
			{
				if (!Step(world, let status))
				{
					valid = false;
					break;
				}
				for (int i < status.contactCount)
				{
					if (world.TryGetFluidContact(i, let contact) && contact.shapeToken == floatToken)
						support -= contact.impulse.y;
				}
				trajectory = PhysicsMath.Fnv1aHash(trajectory, PhysicsMath.ScalarBits(floatBody.position.y));
				trajectory = PhysicsMath.Fnv1aHash(trajectory, PhysicsMath.ScalarBits(floatBody.velocity.y));
			}
			if (trial == 0)
				wetOnly = trajectory;
			else
				dryAndWet = trajectory;
			Check(valid && support > 0.1 && floatBody.position.y >= 0.15f && floatBody.position.y <= 0.85f,
				"particle pressure supports the floating body above the floor");
			Console.WriteLine(scope $"Fluid float legacy={trial} y={floatBody.position.y:F6} vy={floatBody.velocity.y:F6} upward impulse={support:F6}");
		}
		Check(wetOnly == dryAndWet, "legacy overlapping buoyancy adds no second load to the particle-fluid body");
	}

	private static uint64 Digest(PhysicsWorld world, FluidStatus status, uint64 seed)
	{
		var hash = seed;
		hash = PhysicsMath.Fnv1aHash(hash, world.ComputeStateHash());
		hash = PhysicsMath.Fnv1aHash(hash, (int32)status.omittedContacts);
		for (int i < status.contactCount)
		{
			world.TryGetFluidContact(i, let contact);
			hash = PhysicsMath.Fnv1aHash(hash, contact.particleToken);
			hash = PhysicsMath.Fnv1aHash(hash, contact.shapeToken);
			hash = PhysicsMath.Fnv1aHash(hash, PhysicsMath.ScalarBits(contact.impulse.x));
			hash = PhysicsMath.Fnv1aHash(hash, PhysicsMath.ScalarBits(contact.impulse.y));
		}
		return hash;
	}

	private static void Replay()
	{
		let source = scope PhysicsWorld(0);
		Configure(source, .(0, -9.81f));
		source.EnableFluids(Settings(4, 4, 8, true));
		// Exercise rigid range dispatch during the fluid replay.
		for (int i < 96)
		{
			let moving = source.AddBody(.(-10 - i, 5));
			moving.AddCircleShape(0.1f);
		}
		bool valid = AddTank(source, 3, 2.5f);
		for (int i < 4)
			valid &= source.CreateFluidParticle(.(0.4f + 0.08f * i, 0.1f), .Zero, ?) == .Success;

		uint64 hash = PhysicsMath.FnvOffsetBasis;
		int contacts = 0;
		for (int segment < 3)
		{
			List<uint8> checkpoint = scope .();
			valid &= source.SaveCheckpoint(checkpoint, (uint64)(segment * 60)) == .Ok;
			let restored = scope PhysicsWorld(0);
#if !STAMPEDE_NO_THREADS
			let workerOne = scope PhysicsWorld(1);
			let workerFour = scope PhysicsWorld(4);
			valid &= workerOne.RestoreCheckpoint(checkpoint) == .Ok && workerFour.RestoreCheckpoint(checkpoint) == .Ok;
#endif
			Span<uint8> bytes = checkpoint;
			valid &= restored.RestoreCheckpoint(bytes) == .Ok && restored.ComputeStateHash() == source.ComputeStateHash()
				&& restored.ComputeConfigFingerprint() == source.ComputeConfigFingerprint();
			let before = restored.ComputeStateHash();
			valid &= restored.RestoreCheckpoint(bytes.Slice(0, bytes.Length - 1)) != .Ok && restored.ComputeStateHash() == before;
			var version = bytes[4];
			bytes[4] = 0;
			valid &= restored.RestoreCheckpoint(bytes) == .UnsupportedVersion && restored.ComputeStateHash() == before;
			bytes[4] = version;
			for (int i < 60)
			{
				valid &= Step(source, let a);
				valid &= Step(restored, let b);
				let expected = Digest(source, a, hash);
				valid &= expected == Digest(restored, b, hash);
#if !STAMPEDE_NO_THREADS
				valid &= Step(workerOne, let c);
				valid &= Step(workerFour, let d);
				valid &= expected == Digest(workerOne, c, hash) && expected == Digest(workerFour, d, hash);
#endif
				hash = expected;
				contacts += a.contactCount;
			}
		}
		Check(valid && contacts > 0, "exact state and ordered contact replay across checkpoints at 0, 60 and 120 and available workers");
		Console.WriteLine(scope $"Fluid gate replay fingerprint {hash:X16}, contacts={contacts}");
	}

	private static void LifecycleAndFailures()
	{
		let world = scope PhysicsWorld(0);
		Configure(world);
		let emptyConfig = world.ComputeConfigFingerprint();
		Check(world.GetMemoryStats().fluidBytes == 0 && !world.TryGetFluidStatus(?), "disabled world owns no fluid buffers");
		var scarce = Settings(3, 1, 1);
		scarce.pairCapacity = 0;
		let wall = world.AddBody(.Zero, mass: 2);
		let shape = wall.AddBoxShape(0.2f, 1);
		let token = world.GetColliderToken(shape);
		Check(world.EnableFluids(scarce) == .Success && world.ComputeConfigFingerprint() != emptyConfig
			&& world.RegisterFluidBoundary(token) == .Success && world.RegisterFluidBoundary(token) == .Success,
			"enable changes config and duplicate boundary registration is idempotent");
		world.CreateFluidParticle(.(-0.15f, 0), .(2, 0), let first);
		world.CreateFluidParticle(.(-0.3f, 0), .Zero, let second);
		world.CreateFluidParticle(.(-0.8f, 0), .Zero, let third);
		Check(world.CreateFluidParticle(.(-1, 0), .Zero, ?) == .CapacityExceeded,
			"creation succeeds at the particle limit and rejects one beyond it");
		let secondWall = world.AddBody(.(-3, 0), isStatic: true);
		let extra = world.GetColliderToken(secondWall.AddCircleShape(0.1f));
		let segment = world.GetColliderToken(secondWall.AddSegmentShape(.Zero, .(1, 0)));
		Check(world.RegisterFluidBoundary(extra) == .CapacityExceeded && world.RegisterFluidBoundary(segment) == .InvalidInput,
			"boundary reservation accepts its limit and rejects unsupported geometry");
		world.TryGetFluidParticle(first, let before);
		world.Step();
		world.TryGetFluidStatus(let failed);
		world.TryGetFluidParticle(first, let after);
		Check(failed.result == .PairCapacityExceeded && failed.completedSubsteps == 0 && failed.contactCount == 0
			&& before.definition.position == after.definition.position && before.definition.velocity == after.definition.velocity
			&& before.previousPosition == after.previousPosition && wall.velocity == .Zero,
			"pair cap discards projected state, rigid impulses and events from the failed substep");

		world.Step(float.NaN);
		world.TryGetFluidStatus(let invalid);
		Check(!invalid.stepped && invalid.result == .InvalidInput, "invalid step replaces status without advancing fluid");
		bool retired = world.RemoveFluidParticle(second) == .Success && world.RemoveFluidParticle(second) == .InvalidHandle
			&& world.RemoveFluidParticle(third) == .Success;
		retired &= world.CreateFluidParticle(.(-2, 0), .Zero, let recycled) == .Success;
		Check(retired && recycled.token > third.token && !world.TryGetFluidParticle(second, ?),
			"stale particle handles and reused slots retain nonrepeating tokens");
		world.DestroyBody(wall);
		world.TryGetFluidStatus(let pruned);
		Check(pruned.boundaryCount == 0 && world.RegisterFluidBoundary(token) == .InvalidHandle,
			"destroying the boundary body prunes the registration");
		world.SaveSnapshot();
		world.DisableFluids();
		bool restored = world.GetMemoryStats().fluidBytes == 0 && world.RestoreSnapshot() && !world.TryGetFluidParticle(first, ?);
		restored &= world.TryResolveFluidParticle(first.token, let current);
		Check(restored && world.TryGetFluidParticle(current, ?),
			"snapshot restores the reservation and tokens with a fresh handle owner");

		uint8[] stateBytes = scope .[world.StateSize];
		world.SaveState(stateBytes);
		Span<uint8> state = stateBytes;
		let header = PhysicsWorld.[Friend]StateHeaderSize;
		let body = state.Slice(header);
		PhysicsWorld.[Friend]ReadStateSections(body, let rigidLength, let softBytes, ?, ?);
		let hashBefore = world.ComputeStateHash();
		// Corrupt the particle reservation and recompute the envelope checksum to exercise rollback after rigid decoding.
		PhysicsWorld.[Friend]WriteLittle(body, rigidLength + softBytes.Length, uint32.MaxValue, 4);
		PhysicsWorld.[Friend]WriteLittle(state, 12, PhysicsWorld.[Friend]Checksum(body), 8);
		Check(!world.RestoreState(state) && world.ComputeStateHash() == hashBefore && world.TryGetFluidParticle(current, ?),
			"well-formed envelope with invalid fluid settings leaves the live owners and state intact");

		let crowded = scope PhysicsWorld(0);
		Configure(crowded);
		crowded.EnableFluids(Settings(50, 0, 0));
		for (int i < 50)
			crowded.CreateFluidParticle(.Zero, .Zero, ?);
		crowded.Step();
		crowded.TryGetFluidStatus(let dense);
		Check(dense.result == .NeighborLimitExceeded && dense.completedSubsteps == 0 && dense.particles.count == 50,
			"geometric neighbor overflow rejects the substep with no particle loss");

		let mixed = scope PhysicsWorld(0);
		Configure(mixed, .(0, -9.81f));
		mixed.EnableFluids(Settings(2, 1, 1));
		Check(mixed.EnableSoftBodies(SoftBodySettings {particleCapacity = ParticleStorage.MaxCapacity}) == .CapacityExceeded
			&& mixed.EnableSoftBodies(SoftBodySettings {particleCapacity = 1}) == .Success,
			"fluid and deformables share the world particle reservation limit");
		let ground = mixed.AddBody(.(0, -0.1f), isStatic: true);
		let groundToken = mixed.GetColliderToken(ground.AddBoxShape(5, 0.2f));
		mixed.RegisterFluidBoundary(groundToken);
		mixed.CreateFluidParticle(.(0, 0.05f), .Zero, let a);
		mixed.CreateFluidParticle(.(1, 0.05f), .Zero, let b);
		mixed.CreateSoftParticle(ParticleDef {position = .(0, 0.05f), radius = 0.05f, inverseMass = 10}, let soft);
		bool valid = Step(mixed, let status);
		valid &= mixed.TryGetSoftParticle(soft, let softState);
		valid &= mixed.TryGetFluidParticle(a, let fluidState);
		valid &= mixed.TryGetFluidParticle(b, ?) && !mixed.TryGetFluidParticle(soft, ?) && !mixed.TryGetSoftParticle(a, ?);
		valid &= mixed.TryGetFluidContact(0, let contact);
		Check(valid && softState.definition.position.y < fluidState.definition.position.y
			&& status.contactCount == 1 && status.omittedContacts == 1
			&& contact.particleToken == a.token && contact.shapeToken == groundToken,
			"soft particles pass independently, and event overflow retains the first ordered key");

		let stationary = scope PhysicsWorld(0);
		Configure(stationary);
		let sleeper = stationary.AddBody(.Zero);
		stationary.EnableFluids(Settings(1, 1, 1));
		stationary.RegisterFluidBoundary(stationary.GetColliderToken(sleeper.AddBoxShape(1, 1)));
		stationary.CreateFluidParticle(.(0, 0.55f), .Zero, ?);
		sleeper.Sleep();
		valid = Step(stationary, ?);
		valid &= stationary.TryGetFluidContact(0, let resting);
		Check(valid && resting.impulse == .Zero && stationary.IsBodySleeping(sleeper.id),
			"zero impulse contacts leave a rigid body asleep");
	}

	private static bool FillDam(PhysicsWorld world)
	{
		Configure(world, .(0, -9.81f));
		if (world.EnableFluids(Settings(DamCount, 4, 1024, true)) != .Success || !AddTank(world, 3, 2.5f))
			return false;
		for (int y < 16)
			for (int x < 16)
				if (world.CreateFluidParticle(.(0.4f + 0.08f * x, 0.04f + 0.08f * y), .Zero, ?) != .Success)
					return false;
		return true;
	}

	private static void DamAndRuntime()
	{
		let world = scope PhysicsWorld(0);
		if (!Check(FillDam(world), "frozen dam uses four registered box walls"))
			return;

		Vector2D[] positions = scope .[DamCount];
		List<double> errors = scope .();
		let parameters = FluidSolverTests.[Friend]Parameters();
		double sum = 0;
		float penetration = 0, span = 0;
		int peak = 0, contactTicks = 0, firstPenetration = 0;
		bool valid = true;
		for (int tick = 1; tick <= 3600; tick++)
		{
			if (!Step(world, let status) || status.particles.count != DamCount)
			{
				world.TryGetFluidStatus(let stopped);
				Console.WriteLine(scope $"Dam stopped at tick {tick}, result={stopped.result}, substeps={stopped.completedSubsteps}, pairs={stopped.lastSubstep.peakPairs}");
				valid = false;
				break;
			}
			peak = Math.Max(peak, status.lastSubstep.peakPairs);
			if (status.contactCount > 0)
				contactTicks++;
			float minX = float.MaxValue, maxX = -float.MaxValue;
			for (int i < DamCount)
			{
				valid &= world.TryGetFluidParticleAt(i, ?, let state);
				let p = state.definition.position;
				positions[i] = p;
				float radius = parameters.particleRadius;
				penetration = Math.Max(penetration, Math.Max(Math.Max(radius - p.x, p.x - (3 - radius)),
					Math.Max(radius - p.y, p.y - (2.5f - radius))));
				if (penetration > 0.01f && firstPenetration == 0)
				{
					firstPenetration = tick;
					Console.WriteLine(scope $"Dam first over-budget penetration tick={tick} particle={i} center=({p.x:F8}, {p.y:F8}) depth={penetration:F8}");
				}
				minX = Math.Min(minX, p.x);
				maxX = Math.Max(maxX, p.x);
			}
			if (tick == 600)
				span = maxX - minX;
			if (tick >= 61 && tick <= 600)
			{
				for (int i < DamCount)
				{
					let p = positions[i];
					let h = parameters.supportRadius;
					if (p.x < h || p.x > 3 - h || p.y < h || p.y > 2.5f - h)
						continue;
					double density = FluidSolverTests.[Friend]Density(parameters, positions, i, let neighbors);
					if (neighbors >= 18)
					{
						double error = Math.Abs(density - parameters.restDensity) / parameters.restDensity;
						errors.Add(error);
						sum += error;
					}
				}
			}
		}
		errors.Sort(scope (a, b) => a < b ? -1 : a > b ? 1 : 0);
		double mean = errors.Count == 0 ? double.PositiveInfinity : sum / errors.Count;
		double p95 = errors.Count == 0 ? double.PositiveInfinity : errors[(int)Math.Ceiling(0.95 * errors.Count) - 1];
		Check(valid && peak > 0 && contactTicks > 0 && penetration <= 0.01f && span >= 2.4f,
			"3600-tick soak preserves mass and wall clearance, including frozen 600-tick dam spread");
		Check(errors.Count >= 400 && mean <= 0.1 && p95 <= 0.25, "frozen dam interior-density sample and error budgets");
		Console.WriteLine(scope $"Rigid tank samples={errors.Count} mean={mean:F6} p95={p95:F6} wall={penetration:F8} m span={span:F6} m peakPairs={peak} contactTicks={contactTicks}");

		double[3] rates = default;
		valid = true;
		for (int sample < rates.Count)
		{
			let timed = scope PhysicsWorld(0);
			if (!Check(FillDam(timed), "reserve runtime dam"))
				return;
			int bytes = timed.GetMemoryStats().fluidBytes;
			for (int i < 120)
				valid &= Step(timed, ?);
			let watch = scope Stopwatch();
			watch.Start();
			for (int i < 480)
				valid &= Step(timed, ?);
			watch.Stop();
			rates[sample] = 480 / watch.Elapsed.TotalSeconds;
			valid &= bytes == timed.GetMemoryStats().fluidBytes && bytes <= (16 << 20);
			Console.WriteLine(scope $"Rigid tank runtime {sample + 1}: {rates[sample]:F1} ticks/s, {bytes} reserved bytes");
			if (sample == 0)
				Audit(timed);
		}
		double median = Math.Max(Math.Min(rates[0], rates[1]), Math.Min(Math.Max(rates[0], rates[1]), rates[2]));
		Check(valid && median >= 120, "frozen rigid tank throughput and reserved memory");
		Console.WriteLine(scope $"Rigid tank median: {median:F1} ticks/s");
	}

	private static void Audit(PhysicsWorld world)
	{
#if BF_PLATFORM_LINUX
		HeapCounter.Start();
		probe = new Object();
		HeapCounter.Stop();
		DeleteAndNullify!(probe);
		Check(HeapCounter.Allocations > 0, "allocator probe observes a heap call");
		HeapCounter.Start();
#endif
		bool valid = true;
		int contactTicks = 0;
		for (int i < 120)
		{
			valid &= Step(world, let status);
			if (status.contactCount > 0)
				contactTicks++;
		}
#if BF_PLATFORM_LINUX
		HeapCounter.Stop();
		Check(HeapCounter.Allocations == 0, "warmed world fluid stages allocate no heap calls");
		Console.WriteLine(scope $"Rigid tank allocation audit {HeapCounter.Allocations} calls / 240 live substeps");
#endif
		Check(valid && contactTicks > 0, "allocator audit advances a live fluid-solid workload");
	}
}
