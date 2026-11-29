using System;
using System.Collections;
using _2DPhysics.Bodies;

namespace _2DPhysics.Collision;

// Deterministic greedy graph coloring of the solid contact manifolds for the
// per-color parallel velocity and position solvers.
//
// Manifolds are colored in their existing (pair-key) order. Two manifolds that
// share a mutable body (invMass or invInertia non-zero) never share a color, so
// every body is written by at most one manifold per color and a color batch can
// be dispatched across workers without locks. Static bodies are never marked
// busy, which lets every contact against the same floor or wall land in color 0.
//
// The hot path keeps one uint64 "used colors" mask per body slot. A mask only
// fills all 64 bits after a body has met 64 differently colored manifolds; that
// pathological case falls back to per-color bucket lists of body slots, which
// stay deterministic because they are filled in the same manifold order.
//
// All storage is owned and reused: AssignColors() neither allocates in steady
// state nor lets container iteration order influence the result.
public class ConstraintGraph
{
	// Colors below this capacity are tracked in one bitmask per body.
	private const int BitColorCapacity = 64;

	// Per body slot: bit c set when a manifold of color c (c < 64) already uses
	// this mutable body.
	private List<uint64> bodyColorMasks = new .() ~ delete _;

	// Solid manifold indices in color-major order. The manifolds of color c
	// occupy [colorStarts[c], colorStarts[c + 1]).
	private List<int> colorManifolds = new .() ~ delete _;
	private List<int> colorStarts = new .() ~ delete _;

	// Scratch used while assigning: the color chosen for each input manifold and
	// the write cursor of every color during the color-major fill.
	private List<int> manifoldColors = new .() ~ delete _;
	private List<int> colorFill = new .() ~ delete _;

	// Colors >= 64 keep their member body slots here as one flat range per color.
	private List<int> overflowBodies = new .() ~ delete _;
	private List<int> overflowStarts = new .() ~ delete _;
	private List<int> overflowCounts = new .() ~ delete _;

	// Validation scratch, only touched by Validate().
	private List<int> validationBodyStamps = new .() ~ delete _;
	private List<int> validationManifoldStamps = new .() ~ delete _;
	private int validationToken = 0;

	public int ColorCount => colorStarts.Count - 1;
	public int ManifoldCount => colorManifolds.Count;

	public this()
	{
		// An empty graph has zero colors; AssignColors() rebuilds this list.
		colorStarts.Add(0);
	}

	public int GetColorStart(int color) => colorStarts[color];
	public int GetColorEnd(int color) => colorStarts[color + 1];
	public int GetManifoldIndex(int position) => colorManifolds[position];

	// Colors the given solid manifolds. Manifold order is the deterministic input
	// order; scalar fields are read through BodyStorage.TryGetIndex, so stale
	// handles simply contribute no conflict.
	public void AssignColors(BodyStorage storage, List<ContactManifold> manifolds)
	{
		colorManifolds.Clear();
		colorStarts.Clear();
		colorFill.Clear();
		overflowBodies.Clear();
		overflowStarts.Clear();
		overflowCounts.Clear();

		int slotCount = storage.generations.Count;
		bodyColorMasks.Resize(slotCount);
		for (int i = 0; i < slotCount; i++)
			bodyColorMasks[i] = 0;

		manifoldColors.Resize(manifolds.Count);

		int maxColor = -1;
		for (int manifoldIndex = 0; manifoldIndex < manifolds.Count; manifoldIndex++)
		{
			ContactManifold manifold = manifolds[manifoldIndex];

			int indexA;
			int indexB;
			bool validA = storage.TryGetIndex(manifold.bodyA, out indexA);
			bool validB = storage.TryGetIndex(manifold.bodyB, out indexB);
			bool mutableA = validA && IsMutable(storage, indexA);
			bool mutableB = validB && IsMutable(storage, indexB);

			uint64 forbidden = 0;
			if (mutableA)
				forbidden = forbidden | bodyColorMasks[indexA];
			if (mutableB)
				forbidden = forbidden | bodyColorMasks[indexB];

			int color;
			if (forbidden != ~(uint64)0)
			{
				color = 0;
				while ((forbidden & ((uint64)1 << color)) != 0)
					color++;
			}
			else
			{
				// Every color below 64 is taken by one of the two bodies; look in
				// the overflow buckets instead.
				color = FindOverflowColor(mutableA, indexA, mutableB, indexB);
			}

			manifoldColors[manifoldIndex] = color;
			if (color > maxColor)
				maxColor = color;

			if (mutableA)
				MarkBodyColor(indexA, color);
			if (mutableB)
				MarkBodyColor(indexB, color);
		}

		// Colors are assigned from the lowest free index up, so the used colors are
		// exactly [0, maxColor].
		int colorCount = maxColor + 1;
		colorStarts.Resize(colorCount + 1);
		colorFill.Resize(colorCount);
		for (int color = 0; color < colorCount; color++)
			colorFill[color] = 0;
		for (int manifoldIndex = 0; manifoldIndex < manifolds.Count; manifoldIndex++)
			colorFill[manifoldColors[manifoldIndex]]++;

		int total = 0;
		for (int color = 0; color < colorCount; color++)
		{
			colorStarts[color] = total;
			total += colorFill[color];
		}
		colorStarts[colorCount] = total;

		colorManifolds.Resize(total);
		for (int color = 0; color < colorCount; color++)
			colorFill[color] = 0;
		for (int manifoldIndex = 0; manifoldIndex < manifolds.Count; manifoldIndex++)
		{
			int color = manifoldColors[manifoldIndex];
			colorManifolds[colorStarts[color] + colorFill[color]] = manifoldIndex;
			colorFill[color]++;
		}
	}

	// Verifies the coloring invariant for a test: every manifold appears exactly
	// once and no mutable body appears twice within one color batch.
	public bool Validate(BodyStorage storage, List<ContactManifold> manifolds)
	{
		if (manifoldColors.Count != manifolds.Count)
			return false;
		if (ManifoldCount != manifolds.Count)
			return false;

		int slotCount = storage.generations.Count;
		validationBodyStamps.Resize(slotCount);
		validationManifoldStamps.Resize(manifolds.Count);

		int manifoldToken = NextValidationToken();
		for (int color = 0; color < ColorCount; color++)
		{
			// A fresh stamp token per color: bodies may legitimately appear in
			// several colors, just never twice within one color batch.
			int bodyToken = NextValidationToken();
			int start = GetColorStart(color);
			int end = GetColorEnd(color);
			for (int position = start; position < end; position++)
			{
				int manifoldIndex = colorManifolds[position];
				if (manifoldIndex < 0 || manifoldIndex >= manifolds.Count)
					return false;
				if (validationManifoldStamps[manifoldIndex] == manifoldToken)
					return false;
				validationManifoldStamps[manifoldIndex] = manifoldToken;

				ContactManifold manifold = manifolds[manifoldIndex];
				int indexA;
				int indexB;
				bool validA = storage.TryGetIndex(manifold.bodyA, out indexA);
				bool validB = storage.TryGetIndex(manifold.bodyB, out indexB);

				if (validA && IsMutable(storage, indexA))
				{
					if (validationBodyStamps[indexA] == bodyToken)
						return false;
					validationBodyStamps[indexA] = bodyToken;
				}

				if (validB && IsMutable(storage, indexB))
				{
					if (validationBodyStamps[indexB] == bodyToken)
						return false;
					validationBodyStamps[indexB] = bodyToken;
				}
			}
		}

		return true;
	}

	// Stamp tokens avoid clearing the whole stamp lists on every call. On the
	// (practically unreachable) wrap the lists are zeroed and the token restarts.
	private int NextValidationToken()
	{
		validationToken++;
		if (validationToken <= 0)
		{
			for (int i = 0; i < validationBodyStamps.Count; i++)
				validationBodyStamps[i] = 0;
			for (int i = 0; i < validationManifoldStamps.Count; i++)
				validationManifoldStamps[i] = 0;
			validationToken = 1;
		}
		return validationToken;
	}

	public int GetBufferCapacity()
	{
		return bodyColorMasks.Capacity + colorManifolds.Capacity + colorStarts.Capacity
			+ manifoldColors.Capacity + colorFill.Capacity
			+ overflowBodies.Capacity + overflowStarts.Capacity + overflowCounts.Capacity
			+ validationBodyStamps.Capacity + validationManifoldStamps.Capacity;
	}

	private static bool IsMutable(BodyStorage storage, int index)
	{
		return storage.invMasses[index] != 0.0f || storage.invInertias[index] != 0.0f;
	}

	private void MarkBodyColor(int bodyIndex, int color)
	{
		if (color < BitColorCapacity)
		{
			bodyColorMasks[bodyIndex] = bodyColorMasks[bodyIndex] | ((uint64)1 << color);
			return;
		}

		int bucket = color - BitColorCapacity;
		while (overflowCounts.Count <= bucket)
		{
			overflowStarts.Add(overflowBodies.Count);
			overflowCounts.Add(0);
		}

		overflowBodies.Add(bodyIndex);
		overflowCounts[bucket] = overflowCounts[bucket] + 1;
	}

	private int FindOverflowColor(bool mutableA, int indexA, bool mutableB, int indexB)
	{
		int bucket = 0;
		while (bucket < overflowCounts.Count)
		{
			bool conflict = false;
			if (mutableA && OverflowContains(bucket, indexA))
				conflict = true;
			if (!conflict && mutableB && OverflowContains(bucket, indexB))
				conflict = true;

			if (!conflict)
				return BitColorCapacity + bucket;
			bucket++;
		}

		return BitColorCapacity + bucket;
	}

	private bool OverflowContains(int bucket, int bodyIndex)
	{
		int start = overflowStarts[bucket];
		int count = overflowCounts[bucket];
		for (int i = 0; i < count; i++)
		{
			if (overflowBodies[start + i] == bodyIndex)
				return true;
		}
		return false;
	}
}
