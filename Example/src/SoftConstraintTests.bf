using System;
using System.Diagnostics;
using Stampede2D;
using Stampede2D.Deformables;
using Stampede2D.Globals;

namespace Example;

public static class SoftConstraintTests
{
	private const float Tick = 1.0f / 60.0f;
	private const float Substep = Tick / 2;
	private static int checks;
	private static int failures;
#if BF_PLATFORM_LINUX
	private static Object probe;
#endif

	public static int Run()
	{
		checks = 0;
		failures = 0;
		Analytical();
		Validation();
		SoftBar();
		Blob();
		Capacity();
		Console.WriteLine(scope $"Soft constraints: {checks - failures}/{checks} checks passed");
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

	private static ParticleDef Def(Vector2D position, float inverseMass = 10, Vector2D velocity = .Zero)
		=> .{ position = position, velocity = velocity, radius = 0.025f, inverseMass = inverseMass };

	private static bool Near(float actual, float expected, float tolerance = 0.00001f)
		=> Math.Abs(actual - expected) <= tolerance;

	private static bool Advance(SoftConstraints solver, Vector2D gravity)
		=> solver.Step(Substep, gravity) == .Success && solver.Step(Substep, gravity) == .Success;

	private static void Analytical()
	{
		ParticleStorage.CreatePool(3, let pool);
		defer delete pool;
		SoftConstraints.Create(pool, 1, let solver);
		defer delete solver;
		pool.Create(Def(.Zero, 0), let a);
		pool.Create(Def(.(1, 0), 0), let b);
		pool.Create(Def(.(0, 1), 1), let c);

		// With two fixed vertices at (0,0) and (1,0), signed area is y/2.
		// A rigid row must move only the third vertex, even from negative area.
		bool valid = solver.AddArea(a, b, c, 0) == .Success;
		valid &= pool.Set(c, Def(.(0.25f, -0.25f), 1)) == .Success;
		valid &= solver.Step(Substep, .Zero) == .Success;
		ParticleState state = default;
		pool.TryGet(c, out state);
		Check(valid && state.definition.position.x == 0.25f && state.definition.position.y == 1
			&& state.previousPosition.y == -0.25f && Near(state.definition.velocity.y * Substep, 1.25f),
			"analytic signed-area correction, inversion and velocity reconstruction");

		solver.Clear();
		pool.Set(c, Def(.(0, 1), 1));
		valid = solver.AddBend(c, a, 0) == .Success;
		pool.Set(c, Def(.Zero, 1));
		valid &= solver.Step(Substep, .Zero) == .Success;
		pool.TryGet(c, out state);
		Check(valid && state.definition.position.x == 0 && state.definition.position.y == 1,
			"bend restores authored diagonal even at coincident endpoints");

		solver.Clear();
		valid = solver.AddStretch(a, b, 0) == .Success && solver.Step(Substep, .(0, -9.81f)) == .Success;
		pool.TryGet(b, out state);
		Check(valid && state.definition.position.x == 1 && state.definition.position.y == 0, "two pinned ends are a no-op");

		// alpha = 1 at one tick and 4 at half a tick. With inverse mass 1 and
		// rest length 1, x=2 projects to 1.5 or 1.8. Reset the authored state
		// and repeat to detect accidental cross-substep warm starting.
		solver.Clear();
		pool.Set(c, Def(.(1, 0), 1));
		valid = solver.AddStretch(a, c, Tick * Tick) == .Success;
		for (int trial = 0; trial < 2; trial++)
		{
			pool.Set(c, Def(.(2, 0), 1));
			valid &= solver.Step(Tick, .Zero) == .Success && pool.TryGet(c, out state)
				&& Near(state.definition.position.x, 1.5f);
			pool.Set(c, Def(.(2, 0), 1));
			valid &= solver.Step(Substep, .Zero) == .Success && pool.TryGet(c, out state)
				&& Near(state.definition.position.x, 1.8f);
		}
		Check(valid, "analytic XPBD compliance at two substeps and multiplier reset");

		// At half a tick alpha=4, so projection retains 4/5 of the predicted
		// radial speed. With h*rate=1 the velocity pass retains half of that.
		solver.Clear();
		pool.Set(c, Def(.(1, 0), 1));
		valid = solver.AddStretch(a, c, Tick * Tick, 1 / Substep) == .Success;
		pool.Set(c, Def(.(1, 0), 1, .(12, 0)));
		valid &= solver.Step(Substep, .Zero) == .Success && pool.TryGet(c, out state);
		Check(valid && Near(state.definition.position.x, 1.08f) && Near(state.definition.velocity.x, 4.8f, 0.00003f),
			"analytic time-scaled radial damping after position solve");

		// With masses 1 and 2, a unit distance error moves the lighter end
		// by +2/3 and the heavier end by -1/3, with zero net momentum.
		solver.Clear();
		pool.Set(a, Def(.Zero, 1));
		pool.Set(c, Def(.(1, 0), 0.5f));
		valid = solver.AddStretch(a, c, 0) == .Success;
		pool.Set(c, Def(.(2, 0), 0.5f));
		valid &= solver.Step(Substep, .Zero) == .Success;
		pool.TryGet(a, let light);
		pool.TryGet(c, let heavy);
		Check(valid && Near(light.definition.position.x, 2.0f / 3.0f) && Near(heavy.definition.position.x, 5.0f / 3.0f)
			&& Near(light.definition.velocity.x + 2 * heavy.definition.velocity.x, 0), "stretch corrects in inverse-mass proportion");
	}

	private static void Validation()
	{
		ParticleStorage.CreatePool(4, let pool);
		defer delete pool;
		ParticleStorage.CreatePool(1, let other);
		defer delete other;
		other.Create(Def(.Zero), let foreign);
		SoftConstraints missing = null;
		Check(SoftConstraints.Create(null, 1, out missing) == .InvalidInput && missing == null
			&& SoftConstraints.Create(pool, -1, out missing) == .InvalidInput && missing == null
			&& SoftConstraints.Create(pool, 8193, out missing) == .CapacityExceeded && missing == null,
			"reject invalid or over-cap reservation");
		SoftConstraints.Create(pool, 0, let empty);
		defer delete empty;
		Check(empty.ReservedBytes == 0 && empty.Count == 0 && empty.Step(Substep, .Zero) == .Success,
			"zero reservation has no buffer payload");
		SoftConstraints.Create(pool, 3, let solver);
		defer delete solver;
		pool.Create(Def(.Zero), let a);
		pool.Create(Def(.(1, 0)), let b);
		pool.Create(Def(.(0, 1)), let c);
		pool.Create(Def(.(2, 0)), let d);
		Check(solver.AddStretch(a, foreign) == .InvalidHandle && solver.AddStretch(a, a) == .InvalidInput
			&& solver.AddArea(a, b, a) == .InvalidInput && solver.AddArea(a, b, d) == .InvalidInput
			&& solver.AddArea(a, c, b) == .InvalidInput && solver.AddBend(a, b, -1) == .InvalidInput
			&& solver.AddBend(a, b, float.NaN) == .InvalidInput
			&& solver.AddBend(a, b, dampingRate: float.PositiveInfinity) == .InvalidInput && solver.Count == 0,
			"reject foreign, repeated, degenerate, clockwise and nonfinite inputs");
		bool valid = solver.AddBend(b, a) == .Success && solver.AddStretch(b, a) == .Success
			&& solver.AddArea(b, c, a) == .Success;
		SoftConstraintRow stretch = default;
		SoftConstraintRow area = default;
		SoftConstraintRow bend = default;
		Check(valid && solver.AddStretch(a, b) == .InvalidInput && solver.AddArea(c, a, b) == .InvalidInput
			&& solver.TryGetAt(0, out stretch) && stretch.kind == .Stretch && stretch.a.token == a.token && stretch.restValue == 1
			&& solver.TryGetAt(1, out area) && area.kind == .Area && area.a.token == a.token && area.restValue == 0.5f
			&& solver.TryGetAt(2, out bend) && bend.kind == .Bend && bend.restAxis.x == 1 && solver.Count == 3,
			"canonical family and vertex order with copied rest state and atomic duplicates");

		ParticleState afterOverflow = default;
		ParticleState afterStale = default;
		ParticleState afterClear = default;
		pool.Set(c, Def(.(0, -1)));
		Check(solver.AddArea(a, c, b) == .InvalidInput && solver.Count == 3,
			"an inverted face cannot be added again under opposite winding");
		pool.AddForce(a, .(2, 3));
		pool.Set(c, Def(.(float.MaxValue, 0)));
		Check(solver.Step(0, .Zero) == .InvalidInput && solver.Step(Substep, .(float.NaN, 0)) == .InvalidInput
			&& solver.Step(Substep, .Zero) == .InvalidInput && pool.TryGet(a, out afterOverflow)
			&& afterOverflow.definition.position.LengthSquared == 0 && afterOverflow.previousPosition.LengthSquared == 0
			&& afterOverflow.definition.velocity.LengthSquared == 0 && afterOverflow.force.x == 2 && afterOverflow.force.y == 3,
			"invalid step and projection overflow leave particle state and forces intact");
		pool.Remove(c);
		pool.Create(Def(.(0, 1)), let replacement);
		Check(replacement.index == c.index && replacement.token != c.token && solver.Step(Substep, .Zero) == .InvalidHandle
			&& pool.TryGet(a, out afterStale) && afterStale.force.x == 2, "recycled slot cannot revive a row or consume forces");
		solver.Clear();
		Check(solver.Count == 0 && solver.Step(Substep, .Zero) == .Success && pool.TryGet(a, out afterClear)
			&& afterClear.force.LengthSquared == 0 && afterClear.definition.position.x > 0, "clear keeps the pool usable");
	}

	private class Bar
	{
		private ParticleStorage pool ~ delete _;
		public SoftConstraints solver ~ delete _;
		private ParticleHandle[8] handles;
		private Vector2D[8] positions;
		public bool valid = true;
		public float edgeError;
		public float areaError;
		public float pinDrift;
		public int inversions;
		public uint64 hash = PhysicsMath.FnvOffsetBasis;

		private const int[26] Edges = .(0,1, 0,2, 0,3, 1,3, 2,3, 2,4, 2,5, 3,5, 4,5, 4,6, 4,7, 5,7, 6,7);
		private const int[18] Faces = .(0,2,3, 0,3,1, 2,4,5, 2,5,3, 4,6,7, 4,7,5);

		public this(bool reverse)
		{
			ParticleStorage.CreatePool(8, out pool);
			SoftConstraints.Create(pool, 19, out solver);
			for (int i = 0; i < handles.Count; i++)
			{
				float y = (i % 2 == 0) ? 1.8f : 2.0f;
				valid &= pool.Create(Def(.((i / 2) * 0.2f, y), i < 2 ? 0 : 10), out handles[i]) == .Success;
			}
			for (int i = 0; i < Edges.Count / 2; i++)
			{
				int index = reverse ? Edges.Count - 2 - i * 2 : i * 2;
				int a = Edges[index];
				int b = Edges[index + 1];
				valid &= solver.AddStretch(handles[reverse ? b : a], handles[reverse ? a : b]) == .Success;
			}
			for (int i = 0; i < Faces.Count / 3; i++)
			{
				int index = reverse ? Faces.Count - 3 - i * 3 : i * 3;
				int a = Faces[index];
				int b = Faces[index + 1];
				int c = Faces[index + 2];
				valid &= reverse ? solver.AddArea(handles[c], handles[a], handles[b]) == .Success
					: solver.AddArea(handles[a], handles[b], handles[c]) == .Success;
			}
		}

		public bool Step() => Advance(solver, .(0, -9.81f));

		public void Measure()
		{
			for (int i = 0; i < handles.Count; i++)
			{
				valid &= pool.TryGet(handles[i], let state);
				positions[i] = state.definition.position;
				valid &= state.definition.position.LengthSquared <= float.MaxValue && state.definition.velocity.LengthSquared <= float.MaxValue;
				hash = HashVector(hash, state.definition.position);
				hash = HashVector(hash, state.definition.velocity);
				hash = HashVector(hash, state.previousPosition);
				hash = (hash ^ handles[i].token) &* PhysicsMath.FnvPrime;
			}
			pinDrift = Math.Max(pinDrift, (positions[0] - .(0, 1.8f)).Length);
			pinDrift = Math.Max(pinDrift, (positions[1] - .(0, 2)).Length);
			for (int i = 0; i < Edges.Count; i += 2)
			{
				int a = Edges[i];
				int b = Edges[i + 1];
				float rest = a % 2 != b % 2 && a / 2 != b / 2 ? 0.282842712f : 0.2f;
				edgeError = Math.Max(edgeError, Math.Abs((positions[b] - positions[a]).Length - rest) / rest);
			}
			for (int i = 0; i < Faces.Count; i += 3)
			{
				float area = SignedArea(positions[Faces[i]], positions[Faces[i + 1]], positions[Faces[i + 2]]);
				areaError = Math.Max(areaError, Math.Abs(area - 0.02f) / 0.02f);
				if (area <= 0)
					inversions++;
			}
		}
	}

	private static void SoftBar()
	{
		Bar inlineBar = scope .(false);
		Bar oneBar = scope .(true);
		Bar quadBar = scope .(true);
		PhysicsWorld inlineWorld = scope .(0);
		PhysicsWorld oneWorld = scope .(1);
		PhysicsWorld quadWorld = scope .(4);
		inlineWorld.useWorldBounds = oneWorld.useWorldBounds = quadWorld.useWorldBounds = false;
#if STAMPEDE_NO_THREADS
		Check(inlineWorld.WorkerCount == 0 && oneWorld.WorkerCount == 0 && quadWorld.WorkerCount == 0, "no-thread worker fallback");
#else
		Check(inlineWorld.WorkerCount == 0 && oneWorld.WorkerCount == 1 && quadWorld.WorkerCount == 4, "threaded worker configurations");
#endif
		bool match = true;
		for (int tick = 0; tick < 600; tick++)
		{
			inlineWorld.Step(Tick);
			oneWorld.Step(Tick);
			quadWorld.Step(Tick);
			match &= inlineBar.Step() && oneBar.Step() && quadBar.Step();
			inlineBar.Measure();
			oneBar.Measure();
			quadBar.Measure();
			match &= inlineBar.hash == oneBar.hash && inlineBar.hash == quadBar.hash;
		}
		Check(match && inlineBar.valid && oneBar.valid && quadBar.valid, "600 exact per-tick bar hashes across worker settings and reversed authoring");
		Check(inlineBar.edgeError <= 0.08f && inlineBar.areaError <= 0.18f && inlineBar.pinDrift == 0
			&& inlineBar.inversions == 0, "soft-bar frozen edge, area, pin and inversion budgets");
		Console.WriteLine(scope $"Soft bar 600-tick fingerprint: {inlineBar.hash:X}");
		Console.WriteLine(scope $"Soft bar: 8 particles, 19 rows, edge error {inlineBar.edgeError:F7}, area error {inlineBar.areaError:F7}, pin drift {inlineBar.pinDrift}, inversions {inlineBar.inversions}");

		Bar timed = scope .(false);
		bool valid = timed.valid;
		for (int i = 0; i < 120; i++)
			valid &= timed.Step();
		Stopwatch watch = scope .();
		double[3] rates = default;
		for (int sample = 0; sample < rates.Count; sample++)
		{
			watch.Restart();
			for (int i = 0; i < 480; i++)
				valid &= timed.Step();
			watch.Stop();
			rates[sample] = 480 * 1000000.0 / watch.ElapsedMicroseconds;
		}
		double median = Math.Max(Math.Min(rates[0], rates[1]), Math.Min(Math.Max(rates[0], rates[1]), rates[2]));
		Check(valid && timed.solver.Count == 19 && median >= 600, "soft-bar frozen throughput over three 480-tick samples");
		Console.WriteLine(scope $"Soft bar ticks/s: {rates[0]:F0}, {rates[1]:F0}, {rates[2]:F0}, median {median:F0}");
	}

	private static void Blob()
	{
		const int Ring = 8;
		ParticleStorage.CreatePool(Ring + 1, let pool);
		defer delete pool;
		SoftConstraints.Create(pool, Ring * 4, let solver);
		defer delete solver;
		ParticleHandle[Ring + 1] handles = default;
		Vector2D[Ring + 1] rest = .(.(0.2f, 0), .(0.14f, 0.14f), .(0, 0.2f), .(-0.14f, 0.14f),
			.(-0.2f, 0), .(-0.14f, -0.14f), .(0, -0.2f), .(0.14f, -0.14f), .Zero);
		ParticleDef[Ring + 1] state = default;
		bool valid = true;
		for (int i = 0; i < handles.Count; i++)
			valid &= pool.Create(Def(rest[i]), out handles[i]) == .Success;
		for (int i = 0; i < Ring; i++)
		{
			valid &= solver.AddStretch(handles[i], handles[(i + 1) % Ring], dampingRate: 18) == .Success;
			valid &= solver.AddStretch(handles[i], handles[Ring], dampingRate: 18) == .Success;
			valid &= solver.AddArea(handles[Ring], handles[i], handles[(i + 1) % Ring], dampingRate: 18) == .Success;
			valid &= solver.AddBend(handles[i], handles[(i + 2) % Ring], dampingRate: 18) == .Success;
		}
		for (int tick = 0; tick < 60; tick++)
		{
			valid &= Advance(solver, .Zero);
			for (int i = 0; i < handles.Count; i++)
			{
				valid &= pool.TryGet(handles[i], let sample) && (sample.definition.position - rest[i]).LengthSquared == 0
					&& sample.definition.velocity.LengthSquared == 0;
			}
		}
		Check(valid, "blob remains at exact rest for 60 ticks with stretch, area and bend active");

		// A prescribed, symmetric 20% compression at zero velocity stores
		// elastic energy without requiring a separate contact solver.
		for (int i = 0; i < handles.Count; i++)
		{
			state[i] = Def(.(rest[i].x * 0.8f, rest[i].y));
			valid &= pool.Set(handles[i], state[i]) == .Success;
		}
		float initialEnergy = BlobEnergy(state, rest, let compressedArea, ?);
		float peakEnergy = initialEnergy;
		float finalEnergy = initialEnergy;
		float finalArea = compressedArea;
		float peakDrift = 0;
		bool noInversions = true;
		for (int tick = 0; tick < 540; tick++)
		{
			valid &= Advance(solver, .Zero);
			Vector2D center = .Zero;
			for (int i = 0; i < handles.Count; i++)
			{
				valid &= pool.TryGet(handles[i], let sample);
				state[i] = sample.definition;
				center += state[i].position;
			}
			peakDrift = Math.Max(peakDrift, center.Length / handles.Count);
			finalEnergy = BlobEnergy(state, rest, out finalArea, let positive);
			noInversions &= positive;
			valid &= finalEnergy >= 0 && finalEnergy <= float.MaxValue;
			peakEnergy = Math.Max(peakEnergy, finalEnergy);
		}
		float restArea = 0.112f;
		Check(valid && Near(compressedArea / restArea, 0.8f) && noInversions
			&& Math.Abs(finalArea - restArea) / restArea <= 0.001f
			&& Near((state[0].position - state[4].position).Length, 0.4f, 0.001f),
			"compressed blob recovers area and width without inversion");
		Check(initialEnergy > 0 && peakEnergy <= initialEnergy * 1.001f && finalEnergy <= initialEnergy * 0.001f
			&& peakDrift <= 0.0001f, "force-free blob energy stays bounded and dissipates with minimal center drift");
		Console.WriteLine(scope $"Blob: area {compressedArea:F7} -> {finalArea:F7}, energy initial {initialEnergy:F7}, peak {peakEnergy:F7}, final {finalEnergy:F7}, COM drift {peakDrift:F7}");
	}

	private static float BlobEnergy(ParticleDef[9] state, Vector2D[9] rest, out float area, out bool positive)
	{
		area = 0;
		positive = true;
		float energy = 0;
		for (int i = 0; i < state.Count; i++)
			energy += 0.05f * state[i].velocity.LengthSquared;
		for (int i = 0; i < 8; i++)
		{
			int next = (i + 1) % 8;
			int bend = (i + 2) % 8;
			float face = SignedArea(state[8].position, state[i].position, state[next].position);
			area += face;
			positive &= face > 0;
			energy += Elastic(face, SignedArea(rest[8], rest[i], rest[next]), 1e-6f);
			energy += Elastic((state[i].position - state[next].position).Length, (rest[i] - rest[next]).Length, 1e-6f);
			energy += Elastic((state[i].position - state[8].position).Length, (rest[i] - rest[8]).Length, 1e-6f);
			energy += Elastic((state[i].position - state[bend].position).Length, (rest[i] - rest[bend]).Length, 1e-5f);
		}
		return energy;
	}

	private static float SignedArea(Vector2D a, Vector2D b, Vector2D c)
		=> ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) * 0.5f;

	private static float Elastic(float current, float rest, float compliance)
	{
		float error = current - rest;
		return error * error / (2 * compliance);
	}

	private static void Capacity()
	{
		ParticleStorage.CreatePool(129, let pool);
		defer delete pool;
		SoftConstraints.Create(pool, 8192, let solver);
		defer delete solver;
		ParticleHandle[129] handles = default;
		bool valid = true;
		for (int i = 0; i < handles.Count; i++)
			valid &= pool.Create(Def(.(i * 0.125f, 0), i == 0 ? 0 : 10), out handles[i]) == .Success;
		int attempted = 0;
		for (int i = 0; i < handles.Count - 1; i++)
		{
			for (int j = i + 1; j < handles.Count; j++)
			{
				ParticleResult result = solver.AddStretch(handles[i], handles[j]);
				valid &= result == (attempted < 8192 ? ParticleResult.Success : .CapacityExceeded);
				attempted++;
			}
		}
		Check(valid && solver.Count == 8192 && solver.AddBend(handles[0], handles[1]) == .CapacityExceeded,
			"8192 unique rows accepted and next row rejected atomically");
		int bytes = solver.ReservedBytes + pool.GetStats().reservedBytes;
		for (int tick = 0; tick < 120; tick++)
			valid &= Advance(solver, .(0, -9.81f));
#if BF_PLATFORM_LINUX
		HeapCounter.Start();
		probe = new Object();
		HeapCounter.Stop();
		DeleteAndNullify!(probe);
		Check(HeapCounter.Allocations > 0, "heap counter detects a real allocation");
		HeapCounter.Start();
#endif
		for (int tick = 0; tick < 480; tick++)
			valid &= Advance(solver, .(0, -9.81f));
#if BF_PLATFORM_LINUX
		HeapCounter.Stop();
		Check(HeapCounter.Allocations == 0, "zero allocations during 480 ticks with 8192 live rows");
		Console.WriteLine(scope $"Soft capacity allocator calls: {HeapCounter.Allocations}");
#endif
		Check(valid && solver.Count == 8192 && solver.Capacity == 8192
			&& solver.ReservedBytes + pool.GetStats().reservedBytes == bytes && bytes <= 16777216,
			"live row work stays at frozen cap without reusable growth");
		Console.WriteLine(scope $"Soft capacity: 8192 rows, 129 particles, {bytes} reserved payload bytes");
	}

	private static uint64 HashVector(uint64 hash, Vector2D value)
	{
		return PhysicsMath.Fnv1aHash(PhysicsMath.Fnv1aHash(hash, value.x), value.y);
	}
}
