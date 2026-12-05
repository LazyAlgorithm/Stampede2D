using System;
using System.Collections;
using System.Diagnostics;
using Stampede2D;
using Stampede2D.Colliders;
using Stampede2D.Deformables;
using Stampede2D.Fluids;
using Stampede2D.Globals;

namespace Example;

static class FluidSolverTests
{
	private const float Tick = 1.0f / 60.0f;
	private const float Substep = Tick / 2;
	private const int DamCount = 256;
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
		RestAndPressure();
		HydrostaticTrend();
		Viscosity();
		Timestep();
		DenseAndTransactional();
		Continuation();
		Dam();
		Runtime();
		Console.WriteLine(scope $"Fluid solver fingerprint {fingerprint:X}");
		Console.WriteLine(scope $"Fluid solver: {checks - failures}/{checks} checks passed");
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
		=> .() { particleMass = 0.0064f, particleRadius = 0.04f, supportRadius = 0.20f,
			restDensity = 1, viscosity = 0.3f };

	private static FluidStorage MakePool(FluidParameters parameters, int count)
	{
		if (!Check(FluidStorage.CreatePool(parameters, count, FluidStorage.MaxPairCapacity(count), let pool) == .Success,
			"reserve fluid pool"))
			return null;
		return pool;
	}

	private static bool Lattice(FluidStorage pool, int width, int height, Vector2D origin, float shear = 0)
	{
		bool valid = true;
		for (int y = 0; y < height; y++)
			for (int x = 0; x < width; x++)
				valid &= pool.Create(origin + .(0.08f * x, 0.08f * y), .((y & 1) == 0 ? shear : -shear, 0), ?) == .Success;
		return valid;
	}

	private static bool Advance(FluidStorage pool, Vector2D gravity, ref int peakPairs)
	{
		for (int substep = 0; substep < 2; substep++)
		{
			let result = pool.Step(Substep, gravity, let stats);
			if (result != .Success || stats.completedIterations != FluidStorage.DensityIterations
				|| stats.peakNeighbors > FluidStorage.MaxNeighbors)
			{
				Console.WriteLine(scope $"Fluid advance failed: {result}, substep {substep}, iteration {stats.completedIterations}, pairs {stats.peakPairs}, degree {stats.peakNeighbors}");
				return false;
			}
			peakPairs = Math.Max(peakPairs, stats.peakPairs);
		}
		return true;
	}

	private static Vector2D Read(FluidStorage pool, int index)
	{
		pool.TryGetAt(index, ?, let state);
		return state.definition.position;
	}

	private static bool Capture(FluidStorage pool, Vector2D[] positions, bool hash)
	{
		if (pool.GetParticleStats().count != positions.Count)
			return false;
		bool valid = true;
		for (int i = 0; i < positions.Count; i++)
		{
			valid &= pool.TryGetAt(i, let handle, let state);
			positions[i] = state.definition.position;
			let velocity = state.definition.velocity;
			valid &= Finite(positions[i]) && Finite(velocity) && Finite(state.previousPosition);
			if (hash)
			{
				fingerprint = PhysicsMath.Fnv1aHash(fingerprint, handle.token);
				Hash(positions[i]);
				Hash(velocity);
				Hash(state.previousPosition);
			}
		}
		return valid;
	}

	private static void Hash(Vector2D v)
	{
		fingerprint = PhysicsMath.Fnv1aHash(fingerprint, v.x);
		fingerprint = PhysicsMath.Fnv1aHash(fingerprint, v.y);
	}

	private static bool Finite(Vector2D v)
		=> Math.Abs(v.x) <= float.MaxValue && Math.Abs(v.y) <= float.MaxValue;

	// Uncapped all-pairs oracle using a distance ratio and the normalized 2D kernel.
	private static double Density(FluidParameters p, Vector2D[] positions, int ordinal, out int neighbors)
	{
		neighbors = 0;
		double total = 1;
		let center = positions[ordinal];
		for (int j = 0; j < positions.Count; j++)
		{
			if (j == ordinal)
				continue;
			double dx = ((double)positions[j].x - center.x) / p.supportRadius;
			double dy = ((double)positions[j].y - center.y) / p.supportRadius;
			double weight = 1 - dx * dx - dy * dy;
			if (weight <= 0)
				continue;
			neighbors++;
			total += weight * weight * weight;
		}
		return total * p.particleMass * 4.0 / (3.141592653589793 * p.supportRadius * p.supportRadius);
	}

	private static void RestAndPressure()
	{
		let pool = MakePool(Parameters(), 64);
		if (pool == null)
			return;
		defer delete pool;
		bool valid = Lattice(pool, 8, 8, .Zero);
		Vector2D[] positions = scope .[64];
		valid &= Capture(pool, positions, false);
		double initial = Density(pool.parameters, positions, 27, let neighbors);
		int peakPairs = 0;
		for (int i = 0; i < 10; i++)
			valid &= Advance(pool, .Zero, ref peakPairs);
		valid &= Capture(pool, positions, true);
		double final = Density(pool.parameters, positions, 27, ?);
		Check(valid && neighbors >= 18 && Math.Abs(initial - 1) < 0.02 && Math.Abs(final - 1) < 0.02 && peakPairs > 0,
			"rest lattice stays near unit area density");

		FluidParameters p = Parameters();
		p.particleMass = 0.025f;
		p.viscosity = 0;
		let pair = MakePool(p, 2);
		if (pair == null)
			return;
		defer delete pair;
		valid = pair.Create(.(-0.04f, 0), .Zero, let leftHandle) == .Success;
		valid &= pair.Create(.(0.04f, 0), .Zero, let rightHandle) == .Success;
		double q = 0.08 / p.supportRadius;
		double self = 4.0 * p.particleMass / (3.141592653589793 * p.supportRadius * p.supportRadius);
		double w = 1 - q * q;
		double gradient = self * 6 * 0.08 * w * w / ((double)p.supportRadius * p.supportRadius);
		double expectedHalfSpan = 0.04 + 2 * gradient * (self * (1 + w * w * w) - 1) / (2 * gradient * gradient + 1e-6);
		valid &= pair.Step(Substep, .Zero, ?) == .Success;
		let left = Read(pair, 0);
		let right = Read(pair, 1);
		Check(valid && Math.Abs(-left.x - expectedHalfSpan) < 1e-6 && Math.Abs(left.x + right.x) < 1e-7
			&& left.y == 0 && right.y == 0, "compressed pair matches analytic pressure displacement");
		pair.TryGet(leftHandle, let coarse);
		valid = pair.Set(leftHandle, .(-0.04f, 0), .Zero) == .Success
			&& pair.Set(rightHandle, .(0.04f, 0), .Zero) == .Success;
		valid &= pair.Step(Substep / 2, .Zero, ?) == .Success;
		pair.TryGet(leftHandle, let fine);
		Check(valid && SameBits(left, fine.definition.position)
			&& Math.Abs(fine.definition.velocity.x - 2 * coarse.definition.velocity.x) < 1e-6,
			"one pressure projection has fixed displacement and inverse timestep velocity scaling");
		Check(pool.Create(.(3, 3), .Zero, ?) == .CapacityExceeded, "full pool keeps its reservation");
	}

	private static void HydrostaticTrend()
	{
		FluidParameters p = Parameters();
		p.useBounds = true;
		p.bounds = .(.(0.04f, 0.04f), .(0.92f, 1.86f));
		let pool = MakePool(p, 192);
		if (pool == null)
			return;
		defer delete pool;
		bool valid = Lattice(pool, 12, 16, .(0.04f, 0.04f));
		Vector2D[] positions = scope .[192];
		double[6] densitySums = .();
		int[6] sampleCounts = .();
		int peakPairs = 0;
		for (int tick = 1; tick <= 180; tick++)
		{
			valid &= Advance(pool, .(0, -9.81f), ref peakPairs) && Capture(pool, positions, tick % 60 == 0);
			if (!valid || tick <= 60)
				continue;
			for (int i = 0; i < positions.Count; i++)
			{
				let center = positions[i];
				if (center.x < 0.25f || center.x > 0.71f || center.y < 0.22f || center.y >= 1.12f)
					continue;
				int band = (int)(((double)center.y - 0.22) / 0.15);
				densitySums[band] += Density(p, positions, i, ?);
				sampleCounts[band]++;
			}
		}
		for (int band = 0; band < sampleCounts.Count; band++)
			Console.WriteLine(scope $"Fluid column band {band}: {densitySums[band] / Math.Max(1, sampleCounts[band]):F7} ({sampleCounts[band]})");
		double lower = (densitySums[0] + densitySums[1]) / Math.Max(1, sampleCounts[0] + sampleCounts[1]);
		double upper = (densitySums[3] + densitySums[4]) / Math.Max(1, sampleCounts[3] + sampleCounts[4]);
		Check(valid && sampleCounts[0] + sampleCounts[1] >= 100 && sampleCounts[3] + sampleCounts[4] >= 100
			&& lower > upper && lower > 0.9 && lower < 1.15, "gravitating confined column shows higher density at depth");
		Console.WriteLine(scope $"Fluid column density lower={lower:F6} upper={upper:F6} kg/m²");
	}

	private static void Viscosity()
	{
		double inviscid = Shear(0);
		double viscous = Shear(0.8f);
		Check(inviscid > 0 && viscous > 0 && viscous / inviscid <= 0.97, "frozen shear energy ratio at most 0.97");
		Console.WriteLine(scope $"Fluid shear energy ratio {viscous / inviscid:F6}");
	}

	private static double Shear(float viscosity)
	{
		FluidParameters p = Parameters();
		p.viscosity = viscosity;
		let pool = MakePool(p, 64);
		if (pool == null)
			return 0;
		defer delete pool;
		bool valid = Lattice(pool, 8, 8, .Zero, 0.4f);
		double energy = 0;
		double initialAngular = 0;
		double maxLinear = 0;
		double maxAngular = 0;
		int peakPairs = 0;
		Vector2D[] positions = scope .[64];
		for (int tick = 0; tick <= 10; tick++)
		{
			if (tick > 0)
				valid &= Advance(pool, .Zero, ref peakPairs);
			valid &= Capture(pool, positions, true);
			double px = 0;
			double py = 0;
			double angular = 0;
			energy = 0;
			for (int i = 0; i < 64; i++)
			{
				pool.TryGetAt(i, ?, let state);
				let v = state.definition.velocity;
				let x = (double)positions[i].x - 0.28;
				let y = (double)positions[i].y - 0.28;
				px += p.particleMass * (double)v.x;
				py += p.particleMass * (double)v.y;
				angular += p.particleMass * (x * v.y - y * v.x);
				energy += 0.5 * p.particleMass * ((double)v.x * v.x + (double)v.y * v.y);
			}
			if (tick == 0)
				initialAngular = angular;
			maxLinear = Math.Max(maxLinear, Math.Sqrt(px * px + py * py));
			maxAngular = Math.Max(maxAngular, Math.Abs(angular - initialAngular));
		}
		Check(valid && peakPairs > 0 && maxLinear <= 1e-5 && maxAngular <= 1e-4,
			"frozen zero-gravity shear conserves linear and angular momentum");
		Console.WriteLine(scope $"Fluid shear viscosity={viscosity:F1} energy={energy:F8} J linear drift={maxLinear:E3} angular drift={maxAngular:E3}");
		return energy;
	}

	private static void Timestep()
	{
		let pool = MakePool(Parameters(), 1);
		if (pool == null)
			return;
		defer delete pool;
		bool valid = pool.Create(.Zero, .(2, 0), let handle) == .Success;
		double previousError = double.MaxValue;
		for (int subdivisions in scope int[](1, 2, 4))
		{
			valid &= pool.Set(handle, .Zero, .(2, 0)) == .Success;
			for (int step = 0; step < 30 * subdivisions; step++)
				valid &= pool.Step(Tick / subdivisions, .(0, -9.81f), ?) == .Success;
			pool.TryGet(handle, let state);
			let pos = state.definition.position;
			let vel = state.definition.velocity;
			double error = Math.Abs((double)pos.y + 0.5 * 9.81 * 0.5 * 0.5);
			double expected = 0.5 * 9.81 * 0.5 * Tick / subdivisions;
			valid &= Math.Abs(pos.x - 1) < 2e-4 && Math.Abs(vel.y + 4.905) < 2e-4
				&& Math.Abs(error - expected) < 1e-4 && error < previousError;
			previousError = error;
		}
		Check(valid, "gravity follows kick-drift and halves trajectory error at finer timesteps");
	}

	private static void DenseAndTransactional()
	{
		let dense = MakePool(Parameters(), 50);
		if (dense == null)
			return;
		defer delete dense;
		bool valid = true;
		for (int i = 0; i < 49; i++)
			valid &= dense.Create(.Zero, .Zero, ?) == .Success;
		valid &= dense.Step(Substep, .Zero, let atCap) == .Success && atCap.peakPairs == 1176;
		Vector2D[] positions = scope .[49];
		valid &= Capture(dense, positions, true);
		Check(valid && positions[48] == .Zero, "coincident dense start at cap has finite state and no singular direction");
		valid = dense.Create(.Zero, .Zero, let excess) == .Success;
		let overflow = dense.Step(Substep, .Zero, let over);
		valid &= overflow == .NeighborLimitExceeded && over.peakNeighbors == 49
			&& !dense.TryGetNeighborPair(0, ?) && Read(dense, 49) == .Zero;
		Check(valid && dense.Remove(excess) == .Success && dense.Step(Substep, .Zero, ?) == .Success,
			"dense overflow leaves state intact and recovers after removal");

		let compressed = MakePool(Parameters(), 16);
		if (compressed == null)
			return;
		defer delete compressed;
		valid = true;
		for (int i = 0; i < 16; i++)
			valid &= compressed.Create(.((i % 4) * 0.002f, (i / 4) * 0.002f), .Zero, ?) == .Success;
		let first = compressed.Step(Substep, .Zero, let firstStats);
		Vector2D[] compressedPositions = scope .[16];
		valid &= Capture(compressed, compressedPositions, true);
		valid &= (compressedPositions[15] - compressedPositions[0]).LengthSquared > 2 * 0.006f * 0.006f;
		int peakPairs = 0;
		for (int i = 0; i < 30; i++)
			valid &= Advance(compressed, .Zero, ref peakPairs) && Capture(compressed, compressedPositions, false);
		Check(valid && first == .Success && firstStats.peakPairs == 120,
			"strongly compressed noncoincident start remains finite while pressure separates it");

		FluidStorage scarce = null;
		if (!Check(FluidStorage.CreatePool(Parameters(), 3, 1, out scarce) == .Success, "reserve one pair"))
			return;
		defer delete scarce;
		valid = scarce.Create(.Zero, .Zero, ?) == .Success;
		valid &= scarce.Create(.(0.1f, 0), .Zero, ?) == .Success;
		valid &= scarce.Create(.(0.31f, 0), .(-4, 0), let moving) == .Success;
		valid &= scarce.RebuildNeighbors(let start) == .Success;
		valid &= scarce.Step(Substep, .Zero, let stats) == .PairCapacityExceeded;
		valid &= scarce.TryGetNeighborPair(0, let pair);
		valid &= scarce.TryGet(moving, let state);
		valid &= start.publishedPairs == 1 && stats.peakPairs == 2 && pair.a == 0 && pair.b == 1
			&& state.definition.position.x == 0.31f && state.definition.velocity.x == -4;
		Check(valid, "predicted pair overflow rolls back particle state and preserves published list");
		Check(scarce.Step(float.NaN, .Zero, ?) == .InvalidInput && scarce.Step(2 * Tick, .Zero, ?) == .InvalidInput
			&& scarce.Step(Tick, .(float.NaN, 0), ?) == .InvalidInput, "reject invalid solver time and gravity");
		let extreme = scarce.Step(Substep, .(float.MaxValue, 0), ?);
		valid = scarce.TryGet(moving, let after);
		Check(extreme == .InvalidState && valid && SameBits(state.definition.position, after.definition.position)
			&& SameBits(state.definition.velocity, after.definition.velocity) && scarce.TryGetNeighborPair(0, ?),
			"unindexable finite prediction rolls back the entire step");
	}

	private static void Continuation()
	{
		let original = MakePool(Parameters(), 16);
		let resumed = MakePool(Parameters(), 16);
		defer delete original;
		defer delete resumed;
		if (original == null || resumed == null)
			return;

		let gravity = Vector2D(0, -9.81f);
		int peakPairs = 0;
		bool valid = Lattice(original, 4, 4, .Zero, 0.4f);
		for (int tick = 0; tick < 8; tick++)
			valid &= Advance(original, gravity, ref peakPairs);
		for (int i = 0; i < 16; i++)
		{
			valid &= original.TryGetAt(i, let handle, let state);
			valid &= resumed.Create(state.definition.position, state.definition.velocity, let restored) == .Success;
			valid &= restored.token == handle.token;
		}

		for (int tick = 0; tick < 20; tick++)
		{
			valid &= Advance(original, gravity, ref peakPairs) && Advance(resumed, gravity, ref peakPairs);
			for (int i = 0; i < 16; i++)
			{
				valid &= original.TryGetAt(i, ?, let expected);
				valid &= resumed.TryGetAt(i, ?, let actual);
				valid &= SameBits(expected.definition.position, actual.definition.position)
					&& SameBits(expected.definition.velocity, actual.definition.velocity)
					&& SameBits(expected.previousPosition, actual.previousPosition);
			}
		}
		Check(valid && peakPairs > 0, "position and velocity capture continues bit-for-bit with fresh solver scratch");
	}

	private static bool SameBits(Vector2D a, Vector2D b)
		=> PhysicsMath.ScalarBits(a.x) == PhysicsMath.ScalarBits(b.x)
			&& PhysicsMath.ScalarBits(a.y) == PhysicsMath.ScalarBits(b.y);

	private static FluidStorage NewDam()
	{
		FluidParameters p = Parameters();
		p.useBounds = true;
		p.bounds = .(.(p.particleRadius, p.particleRadius), .(3 - p.particleRadius, 2.5f - p.particleRadius));
		let pool = MakePool(p, DamCount);
		if (pool != null)
			Check(Lattice(pool, 16, 16, .(0.4f, 0.04f)), "create frozen dam particles");
		return pool;
	}

	private static void Dam()
	{
		let pool = NewDam();
		if (pool == null)
			return;
		defer delete pool;
		Vector2D[] positions = scope .[DamCount];
		List<double> errors = scope .();
		int peakPairs = 0;
		double errorSum = 0;
		float peakPenetration = 0;
		float span = 0;
		bool valid = true;
		for (int tick = 1; tick <= 600; tick++)
		{
			if (!Advance(pool, .(0, -9.81f), ref peakPairs) || !Capture(pool, positions, true))
			{
				valid = false;
				Console.WriteLine(scope $"Dam invalid at tick {tick}");
				break;
			}
			float minX = float.MaxValue;
			float maxX = -float.MaxValue;
			for (int i = 0; i < positions.Count; i++)
			{
				let v = positions[i];
				minX = Math.Min(minX, v.x);
				maxX = Math.Max(maxX, v.x);
				let p = pool.parameters;
				peakPenetration = Math.Max(peakPenetration, Math.Max(Math.Max(p.bounds.min.x - v.x, v.x - p.bounds.max.x),
					Math.Max(p.bounds.min.y - v.y, v.y - p.bounds.max.y)));
				if (tick < 61 || v.x < p.supportRadius || v.x > 3 - p.supportRadius
					|| v.y < p.supportRadius || v.y > 2.5f - p.supportRadius)
					continue;
				double density = Density(p, positions, i, let neighbors);
				if (neighbors >= 18)
				{
					double error = Math.Abs(density - p.restDensity) / p.restDensity;
					errors.Add(error);
					errorSum += error;
				}
			}
			span = maxX - minX;
		}
		errors.Sort(scope (a, b) => a < b ? -1 : a > b ? 1 : 0);
		double mean = errors.Count == 0 ? double.PositiveInfinity : errorSum / errors.Count;
		double p95 = errors.Count == 0 ? double.PositiveInfinity : errors[(int)Math.Ceiling(0.95 * errors.Count) - 1];
		Check(valid && peakPairs > 0, "dam completes 600 ticks with all particles and zero skipped pairs");
		Check(errors.Count >= 400 && mean <= 0.1 && p95 <= 0.25, "frozen dam interior sample count and density error");
		Check(peakPenetration <= 0.01f && span >= 2.4f, "frozen dam wall clearance and spread");
		Console.WriteLine(scope $"Fluid dam samples={errors.Count} mean={mean:F6} p95={p95:F6} wall={peakPenetration:F6} m span={span:F6} m peakPairs={peakPairs}");
	}

	private static void Runtime()
	{
		double[3] rates = .();
		bool valid = true;
		int peakPairs = 0;
		for (int sample = 0; sample < rates.Count; sample++)
		{
			let pool = NewDam();
			if (pool == null)
				return;
			defer delete pool;
			int bytes = pool.ReservedBytes;
			for (int i = 0; i < 120; i++)
				if (!Advance(pool, .(0, -9.81f), ref peakPairs))
				{
					valid = false;
					break;
				}
			let watch = scope Stopwatch();
			watch.Start();
			for (int i = 0; i < 480; i++)
				if (!Advance(pool, .(0, -9.81f), ref peakPairs))
				{
					valid = false;
					break;
				}
			watch.Stop();
			rates[sample] = 480 / watch.Elapsed.TotalSeconds;
			valid &= bytes == pool.ReservedBytes && bytes <= 16777216 && pool.GetParticleStats().count == DamCount;
			if (sample == 0)
				Audit(pool, ref peakPairs);
			Console.WriteLine(scope $"Fluid dam runtime sample {sample + 1}: {rates[sample]:F1} ticks/s, {bytes} reserved bytes");
		}
		double median = Math.Max(Math.Min(rates[0], rates[1]), Math.Min(Math.Max(rates[0], rates[1]), rates[2]));
		Check(valid && peakPairs > 0 && median >= 120, "frozen dam runtime and memory budgets");
		Console.WriteLine(scope $"Fluid dam runtime median: {median:F1} ticks/s, {DamCount} particles, {peakPairs} peak pairs");
	}

	private static void Audit(FluidStorage pool, ref int peakPairs)
	{
#if BF_PLATFORM_LINUX
		HeapCounter.Start();
		probe = new Object();
		HeapCounter.Stop();
		DeleteAndNullify!(probe);
		Check(HeapCounter.Allocations > 0, "fluid allocator audit detects a probe");
		HeapCounter.Start();
#endif
		bool valid = true;
		for (int i = 0; i < 120; i++)
		{
			if (!Advance(pool, .(0, -9.81f), ref peakPairs))
			{
				valid = false;
				break;
			}
		}
#if BF_PLATFORM_LINUX
		HeapCounter.Stop();
		Check(HeapCounter.Allocations == 0, "warmed fluid substeps allocate no heap calls");
		Console.WriteLine(scope $"Fluid heap audit: {HeapCounter.Allocations} calls in 240 substeps");
#endif
		Check(valid, "fluid audit advances live work");
	}
}
