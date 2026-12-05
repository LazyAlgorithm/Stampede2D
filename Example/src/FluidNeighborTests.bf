using System;
using System.Diagnostics;
using Stampede2D;
using Stampede2D.Deformables;
using Stampede2D.Fluids;
using Stampede2D.Globals;

namespace Example;

static class FluidNeighborTests
{
	private static int checks;
	private static int failures;
	private static uint64 fingerprint;
#if BF_PLATFORM_LINUX
	private static Object probe;
#endif

	public static int Run()
	{
		checks = failures = 0;
		fingerprint = PhysicsMath.FnvOffsetBasis;
		Validate();
		ReferenceScenes();
		DamInitialNeighbors();
		Overflow();
		ScalingAndMemory();
		Console.WriteLine(scope $"Fluid neighbor fingerprint {fingerprint:X}");
		Console.WriteLine(scope $"Fluid neighbors: {checks - failures}/{checks} checks passed");
		return failures == 0 ? 0 : 1;
	}

	private static bool Check(bool passed, StringView label)
	{
		checks++;
		if (!passed)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {label}");
		}
		return passed;
	}

	private static FluidParameters Parameters()
	{
		FluidParameters p = .();
		p.particleMass = 0.0064f;
		p.particleRadius = 0.04f;
		p.supportRadius = 1;
		p.restDensity = 1;
		p.viscosity = 0.3f;
		return p;
	}

	private static void Validate()
	{
		let valid = Parameters();
		FluidParameters p = valid;
		p.particleRadius = float.NaN;
		Check(FluidStorage.CreatePool(p, 1, 0, let rejected) == .InvalidInput && rejected == null, "reject nonfinite particle radius");
		p = valid;
		p.supportRadius = 0.02f;
		Check(FluidStorage.CreatePool(p, 1, 0, ?) == .InvalidInput, "support contains the particle radius");
		p = valid;
		p.particleMass = 1e-40f;
		Check(FluidStorage.CreatePool(p, 1, 0, ?) == .InvalidInput, "reject overflowing inverse mass");
		p = valid;
		p.restDensity = float.PositiveInfinity;
		Check(FluidStorage.CreatePool(p, 1, 0, ?) == .InvalidInput, "reject nonfinite density");
		p = valid;
		p.viscosity = -0.1f;
		Check(FluidStorage.CreatePool(p, 1, 0, ?) == .InvalidInput, "reject viscosity below zero");
		p.viscosity = 1.1f;
		Check(FluidStorage.CreatePool(p, 1, 0, ?) == .InvalidInput, "reject viscosity above one");
		p = valid;
		p.useBounds = true;
		p.bounds = .(.(1, 0), .Zero);
		Check(FluidStorage.CreatePool(p, 1, 0, ?) == .InvalidInput, "reject reversed bounds");
		p.bounds = .(.Zero, .(float.PositiveInfinity, 1));
		Check(FluidStorage.CreatePool(p, 1, 0, ?) == .InvalidInput, "reject nonfinite bounds");
		Check(FluidStorage.CreatePool(valid, -1, 0, ?) == .InvalidInput
			&& FluidStorage.CreatePool(valid, 2, -1, ?) == .InvalidInput, "reject negative capacities");
		Check(FluidStorage.CreatePool(valid, ParticleStorage.MaxCapacity + 1, 0, ?) == .CapacityExceeded
			&& FluidStorage.CreatePool(valid, 2, 2, ?) == .CapacityExceeded, "reject reservations above cap");
		if (!Check(FluidStorage.CreatePool(valid, 0, 0, let empty) == .Success, "allow zero reservation"))
			return;
		defer delete empty;
		Check(empty.RebuildNeighbors(let emptyStats) == .Success && emptyStats.requiredPairs == 0 && empty.ReservedBytes == 0
			&& empty.Create(.Zero, .Zero, ?) == .CapacityExceeded && !empty.TryGetNeighborPair(0, ?), "empty reserve has zero payload and pairs");

		p = valid;
		p.useBounds = true;
		p.bounds = .(.(-0.25f, -0.25f), .(0.25f, 0.25f));
		if (!Check(FluidStorage.CreatePool(p, 2, 1, let pool) == .Success, "bounded pool"))
			return;
		defer delete pool;
		Check(pool.Create(.(-0.25f, -0.25f), .Zero, let first) == .Success
			&& pool.Create(.(0.25f, 0.25f), .(1, 2), ?) == .Success, "accept both inclusive center bounds");
		Check(pool.TryGet(first, let state) && state.definition.radius == p.particleRadius
			&& state.definition.inverseMass == 1.0f / p.particleMass, "particle state uses configured units");
		Check(pool.RebuildNeighbors(let before) == .Success && before.publishedPairs == 1, "bounded pair across origin");
		Check(pool.Create(.Zero, .Zero, ?) == .CapacityExceeded
			&& pool.Set(first, .(-0.251f, 0), .Zero) == .InvalidInput
			&& pool.Set(first, .Zero, .(0, float.NaN)) == .InvalidInput
			&& pool.TryGetNeighborPair(0, ?), "failed mutations preserve published pairs");
		Check(pool.TryGet(first, let retained) && retained.definition.position.x == -0.25f, "failed mutation preserves particle state");
		Check(pool.Set(first, .Zero, .Zero) == .Success && !pool.TryGetNeighborPair(0, ?), "successful set invalidates pair ordinals");
		if (!Check(FluidStorage.CreatePool(valid, 1, 0, let other) == .Success, "separate pool"))
			return;
		defer delete other;
		Check(other.Create(.Zero, .Zero, let foreign) == .Success && pool.Remove(foreign) == .InvalidHandle
			&& pool.Set(foreign, .Zero, .Zero) == .InvalidHandle, "reject foreign handle");
		ParticleHandle next = default;
		Check(pool.Remove(first) == .Success && !pool.TryGet(first, ?) && pool.Remove(first) == .InvalidHandle
			&& pool.Create(.Zero, .Zero, out next) == .Success && next.index == first.index && next.token > first.token,
			"recycle slot while retiring old handle");
	}

	private static void ReferenceScenes()
	{
		let p = Parameters();
		if (!Check(FluidStorage.CreatePool(p, 32, FluidStorage.MaxPairCapacity(32), let pool) == .Success, "reference reserve"))
			return;
		defer delete pool;

		Vector2D[12] positions = .(.(-2.25f, -2.25f), .(-1.875f, -1.875f), .(-2, -2), .(0, 0), .(1, 0), .(0, 1),
			.(-1, 0), .(-0.00001f, 0), .(0.00001f, -0.00001f), .(1.99999f, 1.99999f), .(2.00001f, 2.00001f), .(0, 0));
		ParticleHandle[32] handles = .();
		bool valid = true;
		for (int i = 0; i < 32; i++)
			valid &= pool.Create(i < positions.Count ? positions[i] : .(10 + i, 0), .Zero, out handles[i]) == .Success;
		Check(valid && MatchReference(pool), "exact cutoff, diagonals, negative cells, origin and coincident reference pairs");

		uint32 seed = 0x72F85439;
		bool reference = true;
		for (int scene = 0; scene < 40; scene++)
		{
			for (int i = 0; i < 32; i++)
			{
				seed = seed &* 1664525 &+ 1013904223;
				float x = (int)(seed >> 16) / 8192.0f - 4;
				seed = seed &* 1664525 &+ 1013904223;
				float y = (int)(seed >> 16) / 8192.0f - 4;
				valid &= pool.Set(handles[i], .(x, y), .Zero) == .Success;
			}
			int retired = scene % 32;
			valid &= pool.Remove(handles[retired]) == .Success;
			valid &= pool.Create(.(-2, 2), .Zero, out handles[retired]) == .Success;
			reference &= MatchReference(pool);
		}
		Check(valid && reference, "40 seeded scenes match the ordered brute force set after slot recycling");

		Check(pool.Set(handles[0], .(float.MaxValue, 0), .Zero) == .InvalidInput && pool.Set(handles[0], .(float.NaN, 0), .Zero) == .InvalidInput
			&& pool.Set(handles[0], .(67108864, 0), .Zero) == .InvalidInput
			&& pool.Set(handles[0], .(-67108864, 0), .Zero) == .InvalidInput, "reject nonfinite and out-of-grid positions");
		Check(pool.Set(handles[0], .(67108856, 0), .Zero) == .Success && pool.Set(handles[1], .(67108856, 0), .Zero) == .Success
			&& pool.Set(handles[2], .(-67108860, 0), .Zero) == .Success && pool.Set(handles[3], .(-67108860, 0), .Zero) == .Success
			&& MatchReference(pool), "neighbor lookup reaches both supported grid extremes");

		ExtremeScale(1e-30f);
		ExtremeScale(1e30f);
	}

	private static void ExtremeScale(float support)
	{
		FluidParameters p = Parameters();
		p.supportRadius = support;
		p.particleRadius = support * 0.25f;
		if (!Check(FluidStorage.CreatePool(p, 3, 3, let pool) == .Success, "reserve extreme support radius"))
			return;
		defer delete pool;
		Check(pool.Create(.Zero, .Zero, ?) == .Success && pool.Create(.(support, 0), .Zero, ?) == .Success
			&& pool.Create(.(-support * 0.5f, 0), .Zero, ?) == .Success && MatchReference(pool),
			"cutoff works when float squared distances would underflow or overflow");
	}

	private static void DamInitialNeighbors()
	{
		FluidParameters p = Parameters();
		p.supportRadius = 0.20f;
		p.useBounds = true;
		p.bounds = .(.Zero, .(3, 2.5f));
		const int side = 16;
		const int count = side * side;
		if (!Check(FluidStorage.CreatePool(p, count, FluidStorage.MaxPairCapacity(count), let pool) == .Success,
			"reserve the frozen dam initial lattice"))
			return;
		defer delete pool;
		bool valid = true;
		for (int y = 0; y < side; y++)
			for (int x = 0; x < side; x++)
				valid &= pool.Create(.(0.4f + 0.08f * x, 0.04f + 0.08f * y), .Zero, ?) == .Success;
		Check(valid && MatchReference(pool), "256 dam particles match the ordered brute force set");
	}

	private static bool MatchReference(FluidStorage pool)
	{
		if (pool.RebuildNeighbors(let stats) != .Success)
			return false;
		int count = pool.GetParticleStats().count;
		Vector2D[] positions = scope .[count];
		uint64[] tokens = scope .[count];
		int[] degrees = scope .[count];
		for (int i = 0; i < count; i++)
		{
			if (!pool.TryGetAt(i, let handle, let state) || (i > 0 && tokens[i - 1] >= handle.token))
				return false;
			tokens[i] = handle.token;
			positions[i] = state.definition.position;
		}
		int expected = 0;
		int peak = 0;
		for (int a = 0; a < count; a++)
		{
			for (int b = a + 1; b < count; b++)
			{
				double x = ((double)positions[b].x - positions[a].x) / pool.parameters.supportRadius;
				double y = ((double)positions[b].y - positions[a].y) / pool.parameters.supportRadius;
				if (x * x + y * y >= 1)
					continue;
				peak = Math.Max(peak, Math.Max(++degrees[a], ++degrees[b]));
				if (!pool.TryGetNeighborPair(expected++, let pair) || pair.a != a || pair.b != b)
					return false;
				fingerprint = (fingerprint ^ tokens[a]) &* PhysicsMath.FnvPrime;
				fingerprint = (fingerprint ^ tokens[b]) &* PhysicsMath.FnvPrime;
			}
		}
		return stats.requiredPairs == expected && stats.publishedPairs == expected && stats.peakNeighbors == peak
			&& !pool.TryGetNeighborPair(expected, ?) && !pool.TryGetNeighborPair(-1, ?);
	}

	private static void Overflow()
	{
		let p = Parameters();
		if (!Check(FluidStorage.CreatePool(p, 3, 1, let limited) == .Success, "small pair reservation"))
			return;
		defer delete limited;
		FluidNeighborStats one = default;
		Check(limited.Create(.Zero, .Zero, ?) == .Success && limited.Create(.Zero, .Zero, ?) == .Success
			&& limited.RebuildNeighbors(out one) == .Success && one.publishedPairs == 1, "one pair fits exactly");
		Check(limited.Create(.Zero, .Zero, let third) == .Success && !limited.TryGetNeighborPair(0, ?),
			"adding a particle invalidates old pairs");
		Check(limited.RebuildNeighbors(let overflow) == .PairCapacityExceeded && overflow.requiredPairs == 3
			&& overflow.publishedPairs == 0 && overflow.peakNeighbors == 2 && !limited.TryGetNeighborPair(0, ?),
			"pair overflow reports full requirement and exposes no partial list");
		Check(limited.TryGet(third, ?) && limited.Set(third, .(4, 0), .Zero) == .Success
			&& MatchReference(limited), "separating particles recovers after pair overflow");

		const int denseCount = FluidStorage.MaxNeighbors + 1;
		if (!Check(FluidStorage.CreatePool(p, denseCount + 1, FluidStorage.MaxPairCapacity(denseCount + 1), let dense) == .Success,
			"reserve a dense cell"))
			return;
		defer delete dense;
		bool created = true;
		for (int i = 0; i < denseCount; i++)
			created &= dense.Create(.Zero, .Zero, ?) == .Success;
		Check(created && MatchReference(dense), "dense cell succeeds for all 48 neighbors per particle");
		FluidNeighborStats saturated = default;
		Check(dense.Create(.Zero, .Zero, let excess) == .Success && dense.RebuildNeighbors(out saturated) == .NeighborLimitExceeded
			&& saturated.requiredPairs == denseCount * (denseCount + 1) / 2
			&& saturated.peakNeighbors == denseCount && saturated.publishedPairs == 0 && !dense.TryGetNeighborPair(0, ?),
			"49 neighbors reports exact overflow, including when the pair reservation also overflows");
		Check(dense.Remove(excess) == .Success && MatchReference(dense), "dense cell recovers after removal");
	}

	private static void ScalingAndMemory()
	{
		int[3] sizes = .(128, 512, ParticleStorage.MaxCapacity);
		for (int size in sizes)
		{
			if (!Check(FluidStorage.CreatePool(Parameters(), size, FluidStorage.MaxPairCapacity(size), let pool) == .Success, "scaling reserve"))
				return;
			defer delete pool;
			ParticleHandle[] handles = scope .[size];
			bool valid = true;
			for (int i = 0; i < size; i++)
				valid &= pool.Create(.((i / 2 - size / 4) * 6, 0), .Zero, out handles[i]) == .Success;
			let watch = scope Stopwatch();
			valid &= Measure(pool, watch, 64, .Success, size / 2, size / 2, 1);
			double sparseTime = watch.Elapsed.TotalMilliseconds / 64;
			for (int i = 0; i < size; i++)
				valid &= pool.Set(handles[i], .Zero, .Zero) == .Success;
			int allPairs = size * (size - 1) / 2;
			valid &= Measure(pool, watch, 8, .NeighborLimitExceeded, allPairs, allPairs, size - 1);
			double denseTime = watch.Elapsed.TotalMilliseconds / 8;
			Check(valid, "sparse and dense scaling counts match analytic fixtures");
			Console.WriteLine(scope $"Fluid scaling n={size}: sparse {size / 2} checks {sparseTime:F4} ms, dense {allPairs} checks {denseTime:F4} ms per rebuild");

			if (size == ParticleStorage.MaxCapacity)
				AuditMemory(pool, handles);
		}
	}

	private static bool Measure(FluidStorage pool, Stopwatch watch, int repeats, FluidNeighborResult result, int pairs, int candidates, int peak)
	{
		pool.RebuildNeighbors(?);
		bool valid = true;
		watch.Restart();
		for (int i = 0; i < repeats; i++)
			valid &= pool.RebuildNeighbors(let stats) == result && stats.requiredPairs == pairs
				&& stats.candidateChecks == candidates && stats.peakNeighbors == peak
				&& stats.publishedPairs == (result == .Success ? pairs : 0);
		watch.Stop();
		return valid;
	}

	private static void AuditMemory(FluidStorage pool, ParticleHandle[] handles)
	{
		int bytes = pool.ReservedBytes;
		const int groupSize = FluidStorage.MaxNeighbors + 1;
		int expected = 0;
		bool valid = true;
		for (int i = 0; i < handles.Count; i++)
		{
			valid &= pool.Set(handles[i], .((i / groupSize) * 6, 0), .Zero) == .Success;
			expected += i % groupSize;
		}
		for (int i = 0; i < 32; i++)
			valid &= pool.RebuildNeighbors(let stats) == .Success && stats.publishedPairs == expected;
#if BF_PLATFORM_LINUX
		HeapCounter.Start();
		probe = new Object();
		HeapCounter.Stop();
		DeleteAndNullify!(probe);
		Check(HeapCounter.Allocations > 0, "allocator counter detects a probe allocation");
		HeapCounter.Start();
#endif
		for (int i = 0; i < 120; i++)
		{
			FluidNeighborStats separated = default;
			FluidNeighborStats restored = default;
			// Move one particle out of its cluster, then restore it and republish.
			valid &= pool.Set(handles[0], .(-6, 0), .Zero) == .Success
				&& pool.RebuildNeighbors(out separated) == .Success && separated.publishedPairs == expected - FluidStorage.MaxNeighbors;
			valid &= pool.Set(handles[0], .Zero, .Zero) == .Success
				&& pool.RebuildNeighbors(out restored) == .Success && restored.publishedPairs == expected;
		}
#if BF_PLATFORM_LINUX
		HeapCounter.Stop();
		Check(HeapCounter.Allocations == 0, "warmed live rebuilds allocate zero heap calls");
		Console.WriteLine(scope $"Fluid allocator audit: {HeapCounter.Allocations} calls in 240 rebuilds");
#endif
		Check(valid && pool.GetParticleStats().count == handles.Count && bytes == pool.ReservedBytes
			&& bytes > 0 && bytes <= 16777216, "warmed live rebuilds stay within fixed extension memory budget");
		Console.WriteLine(scope $"Fluid reserved payload: {bytes} bytes, {pool.PairCapacity} pairs, {expected} live pairs");
	}
}
