using System;
using Stampede2D;
using Stampede2D.Colliders;
using Stampede2D.Deformables;
using Stampede2D.Globals;

namespace Example;

public static class ParticleStorageTests
{
	private const float Delta = 1.0f / 64.0f;
	private static int checks;
	private static int failures;
#if BF_PLATFORM_LINUX
	private static Object probe;
#endif

	public static int Run()
	{
		checks = 0;
		failures = 0;
		Lifecycle();
		Validation();
		Integration();
		AllocationBudget();
		Console.WriteLine(scope $"Particle storage: {checks - failures}/{checks} checks passed");
		return failures == 0 ? 0 : 1;
	}

	private static bool Check(bool condition, String label)
	{
		checks++;
		if (!condition)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {label}");
		}
		return condition;
	}

	private static ParticleDef Def(Vector2D position, Vector2D velocity = .Zero, float radius = 0.25f, float inverseMass = 0.5f)
	{
		ParticleDef definition = .();
		definition.position = position;
		definition.velocity = velocity;
		definition.radius = radius;
		definition.inverseMass = inverseMass;
		return definition;
	}

	private static bool Equal(Vector2D a, Vector2D b) => a.x == b.x && a.y == b.y;

	private static void Lifecycle()
	{
		ParticleHandle ignoredHandle;
		ParticleHandle second = default;
		ParticleHandle third = default;
		ParticleState ignoredState;
		AABB ignoredBounds;
		AABB resized = default;
		Check(ParticleStorage.CreatePool(-1, let invalid) == .InvalidInput && invalid == null, "reject negative reservation");
		Check(ParticleStorage.CreatePool(2049, let excess) == .CapacityExceeded && excess == null, "reject reservation above frozen ceiling");
		if (!Check(ParticleStorage.CreatePool(0, let disabled) == .Success, "zero reservation"))
			return;
		defer delete disabled;
		Check(disabled.Create(Def(.Zero), let none) == .CapacityExceeded && none.token == 0 && disabled.GetStats().reservedBytes == 0,
			"zero reservation has no buffer payload and cannot create");
		if (!Check(ParticleStorage.CreatePool(3, let pool) == .Success, "reserve three slots"))
			return;
		defer delete pool;
		if (!Check(ParticleStorage.CreatePool(3, let other) == .Success, "reserve separate owner"))
			return;
		defer delete other;

		Check(!pool.TryGetBounds(out ignoredBounds) && !pool.TryGetAt(0, out ignoredHandle, out ignoredState) && !pool.TryGet(default, out ignoredState), "empty queries");
		Check(pool.Create(Def(.(0, 0)), let a) == .Success && a.token == 1, "create token one");
		Check(other.Create(Def(.Zero), let foreign) == .Success && foreign.token == a.token && foreign.generation == a.generation,
			"independent owners may issue identical local tokens and slots");
		Check(!pool.TryGet(foreign, out ignoredState) && pool.Remove(foreign) == .InvalidHandle
			&& pool.Set(foreign, Def(.Zero)) == .InvalidHandle && pool.AddForce(foreign, .Zero) == .InvalidHandle, "reject foreign handle");
		Check(pool.Create(Def(.(1, 0)), let b) == .Success, "create token two");
		Check(pool.Create(Def(.(2, 0)), let c) == .Success, "fill live limit");
		Check(pool.Create(Def(.Zero), let overflow) == .CapacityExceeded && overflow.token == 0 && pool.GetStats().count == 3,
			"full create fails atomically");
		Check(pool.Resize(2) == .CapacityExceeded && pool.Resize(4) == .CapacityExceeded && pool.Resize(-1) == .InvalidInput,
			"reject shrink below count, growth above reserve and negative limit");
		Check(pool.GetStats().capacity == 3 && pool.GetStats().capacityRejections == 3, "report capacity failures without changing limit");

		Check(pool.Remove(b) == .Success && pool.Remove(a) == .Success, "remove slots");
		Check(!pool.TryGet(a, out ignoredState) && !pool.TryResolve(b.token, out ignoredHandle) && pool.Remove(b) == .InvalidHandle, "retire handle and token immediately");
		Check(pool.Resize(1) == .Success && pool.TryGet(c, out ignoredState) && pool.GetStats().reservedCapacity == 3,
			"shrink preserves a live high slot and reservation");
		Check(pool.Create(Def(.Zero), out ignoredHandle) == .CapacityExceeded && pool.Resize(3) == .Success, "resize exact live limit and restore");
		Check(pool.Create(Def(.(4, 1)), let d) == .Success && d.index == a.index && d.generation == a.generation + 1 && d.token == c.token + 1,
			"LIFO reuse advances generation and failed creates did not advance token");
		Check(pool.Create(Def(.(-2, 3), radius: 0.5f), let e) == .Success && e.index == b.index && e.token == d.token + 1,
			"reuse second retired slot");
		Check(!pool.TryGet(a, out ignoredState) && pool.AddForce(b, .Zero) == .InvalidHandle, "reused slots do not revive stale handles");
		Check(pool.TryGetAt(0, let first, out ignoredState) && pool.TryGetAt(1, out second, out ignoredState) && pool.TryGetAt(2, out third, out ignoredState)
			&& first.token == c.token && second.token == d.token && third.token == e.token && !pool.TryGetAt(3, out ignoredHandle, out ignoredState), "iterate by token across recycled slots");
		Check(pool.TryResolve(d.token, let resolved) && resolved.index == d.index && resolved.generation == d.generation,
			"resolve live token to current handle");
		Check(pool.TryGetBounds(let bounds) && Equal(bounds.min, .(-2.5f, -0.25f)) && Equal(bounds.max, .(4.25f, 3.5f)),
			"aggregate bounds use current disk radii");
		Check(pool.Set(e, Def(.(-1, 1), radius: 0.125f)) == .Success && pool.TryGetBounds(out resized)
			&& Equal(resized.min, .(-1.125f, -0.25f)) && Equal(resized.max, .(4.25f, 1.25f)), "bounds shrink after particle radius and position change");
	}

	private static void Validation()
	{
		ParticleHandle ignoredHandle;
		ParticleState second = default;
		ParticleState recovered = default;
		if (!Check(ParticleStorage.CreatePool(2, let pool) == .Success, "reserve validation pool"))
			return;
		defer delete pool;
		Check(pool.Create(Def(.(float.NaN, 0)), out ignoredHandle) == .InvalidInput
			&& pool.Create(Def(.Zero, .(0, float.PositiveInfinity)), out ignoredHandle) == .InvalidInput
			&& pool.Create(Def(.Zero, radius: 0), out ignoredHandle) == .InvalidInput
			&& pool.Create(Def(.Zero, radius: float.PositiveInfinity), out ignoredHandle) == .InvalidInput
			&& pool.Create(Def(.(float.MaxValue, 0), radius: float.MaxValue), out ignoredHandle) == .InvalidInput
			&& pool.Create(Def(.Zero, inverseMass: -1), out ignoredHandle) == .InvalidInput
			&& pool.Create(Def(.Zero, inverseMass: float.NaN), out ignoredHandle) == .InvalidInput
			&& pool.Create(Def(.Zero, inverseMass: float.PositiveInfinity), out ignoredHandle) == .InvalidInput
			&& pool.GetStats().count == 0, "reject nonfinite or out-of-range descriptors before slot allocation");

		Check(pool.Create(Def(.(1, 2), .(3, 4)), let a) == .Success && a.token == 1, "invalid descriptors did not advance identity");
		Check(pool.Create(Def(.Zero, inverseMass: 2), let b) == .Success, "create second particle for rollback");
		Check(pool.AddForce(a, .(1, 2)) == .Success && pool.AddForce(a, .(float.NaN, 0)) == .InvalidInput
			&& pool.Set(a, Def(.Zero, radius: -1)) == .InvalidInput, "invalid force and replacement reject");
		Check(pool.AddForce(b, .(float.MaxValue, 0)) == .Success
			&& pool.AddForce(b, .(float.MaxValue, 0)) == .InvalidInput, "reject force accumulation overflow");
		Check(pool.Integrate(0, .Zero) == .InvalidInput && pool.Integrate(-Delta, .Zero) == .InvalidInput
			&& pool.Integrate(float.NaN, .Zero) == .InvalidInput && pool.Integrate(0.02f, .Zero) == .InvalidInput
			&& pool.Integrate(Delta, .(0, float.PositiveInfinity)) == .InvalidInput, "reject invalid step and gravity");
		Check(pool.Integrate(Delta, .Zero) == .InvalidInput, "reject a late integration overflow");
		Check(pool.TryGet(a, let first) && Equal(first.definition.position, .(1, 2)) && Equal(first.previousPosition, .(1, 2))
			&& Equal(first.definition.velocity, .(3, 4)) && Equal(first.force, .(1, 2))
			&& pool.TryGet(b, out second) && Equal(second.definition.position, .Zero) && Equal(second.force, .(float.MaxValue, 0)),
			"rejected updates leave every particle and pending force intact");
		Check(pool.Remove(b) == .Success && pool.Integrate(Delta, .Zero) == .Success
			&& pool.TryGet(a, out recovered) && Equal(recovered.definition.velocity, .(3.0078125f, 4.015625f)),
			"retry consumes the original force after removing the overflowing particle");
	}

	private static void Integration()
	{
		ParticleHandle replayHandle = default;
		ParticleHandle ignoredHandle;
		if (!Check(ParticleStorage.CreatePool(2, let pool) == .Success, "reserve integration pool"))
			return;
		defer delete pool;
		if (!Check(ParticleStorage.CreatePool(2, let replay) == .Success, "reserve deterministic replay pool"))
			return;
		defer delete replay;
		ParticleDef definition = Def(.(2, -1), .(1, 2));
		ParticleDef pinned = Def(.(-4, -4), .(8, 9), inverseMass: 0);
		Check(pool.Create(definition, let moving) == .Success && replay.Create(definition, out replayHandle) == .Success, "create matching dynamic particles");
		Check(pool.Create(pinned, let fixedHandle) == .Success && replay.Create(pinned, out ignoredHandle) == .Success, "create pinned particles");
		Check(pool.AddForce(fixedHandle, .(100, 100)) == .Success && pool.AddForce(moving, .(8, 0)) == .Success
			&& replay.AddForce(replayHandle, .(8, 0)) == .Success, "finite force accepted on pinned and dynamic particles");

		bool match = true;
		uint64 fingerprint = PhysicsMath.FnvOffsetBasis;
		for (int tick = 0; tick < 64; tick++)
		{
			bool advanced = pool.Integrate(Delta, .(0, -4)) == .Success && replay.Integrate(Delta, .(0, -4)) == .Success;
			for (int i = 0; i < 2; i++)
			{
				ParticleHandle copyHandle = default;
				ParticleState copy = default;
				bool read = pool.TryGetAt(i, let handle, let state) && replay.TryGetAt(i, out copyHandle, out copy);
				match &= advanced && read && handle.token == copyHandle.token && Equal(state.previousPosition, copy.previousPosition)
					&& Equal(state.definition.position, copy.definition.position) && Equal(state.definition.velocity, copy.definition.velocity)
					&& Equal(state.force, copy.force);
				fingerprint = HashFloat(HashFloat(fingerprint, state.definition.position.x), state.definition.position.y);
				fingerprint = HashFloat(HashFloat(fingerprint, state.definition.velocity.x), state.definition.velocity.y);
				fingerprint = (fingerprint ^ handle.token) &* PhysicsMath.FnvPrime;
			}
			if (tick == 0)
			{
				Check(pool.TryGet(moving, let first) && Equal(first.definition.position, .(2.0166015625f, -0.9697265625f))
					&& Equal(first.definition.velocity, .(1.0625f, 1.9375f)) && Equal(first.previousPosition, .(2, -1))
					&& Equal(first.force, .Zero), "first kick-drift substep and force consumption");
			}
		}
		Check(match, "matching inputs produce identical state and token order at every step");
		Check(pool.TryGet(moving, let finalState) && Equal(finalState.definition.position, .(3.0625f, -1.03125f))
			&& Equal(finalState.definition.velocity, .(1.0625f, -2)), "one-second analytic discrete position and velocity");
		Check(pool.TryGet(fixedHandle, let fixedState) && Equal(fixedState.definition.position, .(-4, -4))
			&& Equal(fixedState.previousPosition, .(-4, -4)) && Equal(fixedState.definition.velocity, .Zero)
			&& Equal(fixedState.force, .Zero), "pinned particle remains fixed under force and gravity");
		Console.WriteLine(scope $"64-tick particle state fingerprint: {fingerprint:X}");
	}

	private static uint64 HashFloat(uint64 hash, float value)
	{
		var value;
		return (hash ^ *(uint32*)&value) &* PhysicsMath.FnvPrime;
	}

	private static void AllocationBudget()
	{
		ParticleHandle ignoredHandle;
		if (!Check(ParticleStorage.CreatePool(2048, let pool) == .Success, "reserve full frozen particle capacity"))
			return;
		defer delete pool;
		ParticleDef definition = Def(.Zero);
		ParticleHandle rotating = default;
		bool valid = true;
		for (int i = 0; i < 2048; i++)
			valid &= pool.Create(definition, out rotating) == .Success;
		Check(valid && pool.GetStats().count == 2048 && pool.Create(definition, out ignoredHandle) == .CapacityExceeded, "accept exactly 2048 live particles");
		int bytes = pool.GetStats().reservedBytes;
		Check(bytes > 0 && bytes <= 16777216, "storage and scratch fit the frozen extension memory cap");

		for (int i = 0; i < 120; i++)
			valid &= Work(pool, definition, ref rotating);
#if BF_PLATFORM_LINUX
		HeapCounter.Start();
		probe = new Object();
		HeapCounter.Stop();
		DeleteAndNullify!(probe);
		Check(HeapCounter.Allocations > 0, "heap counter detects a real allocation");
		HeapCounter.Start();
#endif
		for (int i = 0; i < 480; i++)
			valid &= Work(pool, definition, ref rotating);
#if BF_PLATFORM_LINUX
		HeapCounter.Stop();
		int allocations = HeapCounter.Allocations;
		Check(allocations == 0, "zero warmed heap allocations at capacity, including slot recycling");
		Console.WriteLine(scope $"Warmed heap audit: {allocations} allocations in 480 substeps");
#else
		Console.WriteLine("Heap audit requires the Linux glibc counter");
#endif
		ParticleStorageStats stats = pool.GetStats();
		Check(valid && stats.count == 2048 && stats.reservedCapacity == 2048 && stats.reservedBytes == bytes,
			"measured work stays at capacity without growing storage");
		Console.WriteLine(scope $"Reserved particle buffers: {bytes} bytes at {stats.reservedCapacity} slots");
	}

	private static bool Work(ParticleStorage pool, ParticleDef definition, ref ParticleHandle handle)
	{
		AABB bounds = default;
		ParticleHandle last = default;
		ParticleState state = default;
		return pool.Remove(handle) == .Success && pool.Resize(2047) == .Success && pool.Resize(2048) == .Success
			&& pool.Create(definition, out handle) == .Success && pool.AddForce(handle, .(8, 0)) == .Success
			&& pool.Integrate(Delta, .(0, -4)) == .Success && pool.TryGetBounds(out bounds)
			&& bounds.IsValid && pool.TryGetAt(2047, out last, out state) && last.token == handle.token
			&& state.definition.position.x > 0;
	}
}
