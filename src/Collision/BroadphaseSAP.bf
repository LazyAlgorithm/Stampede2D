using System;
using System.Collections;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Stampede2D.Collision;

// One-dimensional sweep-and-prune broadphase. Body AABBs (expanded by
// BroadphaseMargin) are kept in an insertion-sorted list keyed by the interval's
// minimum X. Because positions change little between ticks, the list stays
// almost sorted and each update costs O(n + inversions) instead of a resort.
//
// The sweep walks the sorted list, breaks as soon as a later interval starts
// past the current interval's maximum X, tests Y overlap, applies
// CollisionFilter.ShouldCollide plus the static/sleeping culling rules, and emits
// canonical uint64 pairs with the lower body slot index in the high half. The
// emitted list is insertion-sorted by pair key so the narrowphase input is
// independent of insertion and X order.
//
// Pairs are keyed by slot index rather than BodyId: the caller (PhysicsWorld)
// resolves the handles for the current tick, so pairs never survive a body
// destruction long enough to alias a reused slot.
public class BroadphaseSAP
{
	// Candidate pairs from the last Update(): ascending canonical pair keys.
	public List<uint64> pairs = new .() ~ delete _;

	// Body slot indices currently tracked, sorted by their expanded minX.
	private List<int> order = new .() ~ delete _;

	// Per-slot proxies mirrored from BodyStorage. Indexed by body slot index.
	private List<bool> inOrder = new .() ~ delete _;
	private List<float> minXs = new .() ~ delete _;
	private List<float> maxXs = new .() ~ delete _;
	private List<float> minYs = new .() ~ delete _;
	private List<float> maxYs = new .() ~ delete _;
	private List<bool> bodyStatic = new .() ~ delete _;
	private List<bool> bodySleeping = new .() ~ delete _;
	private List<CollisionFilter> bodyFilters = new .() ~ delete _;

	public int PairCount => pairs.Count;

	// Canonical pair key: lower slot index in the high half, higher in the low
	// half, matching ContactManifold.ComputePairKey's packing.
	public static uint64 MakePairKey(int indexA, int indexB)
	{
		uint32 lowIndex = indexA <= indexB ? (uint32)indexA : (uint32)indexB;
		uint32 highIndex = indexA <= indexB ? (uint32)indexB : (uint32)indexA;
		return ((uint64)lowIndex << 32) | (uint64)highIndex;
	}

	public static int PairLowIndex(uint64 pairKey)
	{
		return (int)(pairKey >> 32);
	}

	public static int PairHighIndex(uint64 pairKey)
	{
		return (int)(pairKey & 0xFFFFFFFF);
	}

	// Rebuilds the sorted interval list from the storage's current AABBs, flags
	// and collision filters, then emits all candidate pairs. Zero steady-state
	// allocations: every list keeps its capacity across ticks.
	public void Update(BodyStorage storage)
	{
		Update(storage, null);
	}

	// With joints, any enabled joint between the two bodies that cleared its
	// CollideConnected flag drops the pair before narrowphase.
	public void Update(BodyStorage storage, JointStorage joints)
	{
		int slotCount = storage.generations.Count;
		EnsureCapacity(slotCount);

		float margin = PhysicsSettings.BroadphaseMargin;

		// 1. Drop entries that were destroyed or lost their last shape.
		int writeIndex = 0;
		for (int readIndex = 0; readIndex < order.Count; readIndex++)
		{
			int index = order[readIndex];
			if (!IsEligible(storage, index))
			{
				inOrder[index] = false;
				continue;
			}

			order[writeIndex] = index;
			writeIndex++;
		}
		order.Resize(writeIndex);

		// 2. Append bodies that became eligible since the previous update.
		for (int index = 0; index < slotCount; index++)
		{
			if (inOrder[index] || !IsEligible(storage, index))
				continue;

			inOrder[index] = true;
			order.Add(index);
		}

		// 3. Refresh the per-body proxies from the storage state.
		for (int i = 0; i < order.Count; i++)
		{
			int index = order[i];
			AABB aabb = storage.bodyAABBs[index];

			minXs[index] = aabb.min.x - margin;
			maxXs[index] = aabb.max.x + margin;
			minYs[index] = aabb.min.y - margin;
			maxYs[index] = aabb.max.y + margin;
			bodyStatic[index] = storage.flags[index].HasFlag(.IsStatic);
			bodySleeping[index] = storage.flags[index].HasFlag(.IsSleeping);
			bodyFilters[index] = storage.GetCollisionFilter(index);
		}

		// 4. Insertion sort by expanded minX. Ties break on slot index so the
		// order is a pure function of the simulation state.
		for (int i = 1; i < order.Count; i++)
		{
			int current = order[i];
			float key = minXs[current];
			int j = i - 1;

			while (j >= 0)
			{
				int other = order[j];
				if (minXs[other] < key || (minXs[other] == key && other < current))
					break;

				order[j + 1] = other;
				j--;
			}

			order[j + 1] = current;
		}

		// 5. Sweep the sorted intervals, cull the impossible pairs, emit the rest.
		pairs.Clear();
		for (int i = 0; i < order.Count; i++)
		{
			int indexA = order[i];
			float maxXA = maxXs[indexA];
			float minYA = minYs[indexA];
			float maxYA = maxYs[indexA];
			bool staticA = bodyStatic[indexA];
			bool sleepingA = bodySleeping[indexA];
			CollisionFilter filterA = bodyFilters[indexA];

			for (int j = i + 1; j < order.Count; j++)
			{
				int indexB = order[j];

				// The list is sorted by minX, so every later interval starts at
				// or after this one and the sweep can stop at the first gap.
				if (minXs[indexB] > maxXA)
					break;

				if (minYA > maxYs[indexB] || maxYA < minYs[indexB])
					continue;

				bool staticB = bodyStatic[indexB];
				bool sleepingB = bodySleeping[indexB];

				// Static bodies never move relative to each other.
				if (staticA && staticB)
					continue;

				// Sleeping bodies only need a pair when an awake dynamic body
				// could touch them; sleeping-vs-sleeping and sleeping-vs-static
				// cannot wake either side.
				if (sleepingA && (sleepingB || staticB))
					continue;
				if (sleepingB && staticA)
					continue;

				if (!filterA.ShouldCollide(bodyFilters[indexB]))
					continue;

				// Joints with collideConnected == false suppress the pair.
				if (joints != null && joints.SuppressesContact(indexA, indexB))
					continue;

				pairs.Add(MakePairKey(indexA, indexB));
			}
		}

		// 6. Deterministic output order for the narrowphase consumer.
		InsertionSortPairs();
	}

	// Sum of the reusable list capacities, used by the zero-allocation check.
	public int GetBufferCapacity()
	{
		return pairs.Capacity + order.Capacity + inOrder.Capacity
			+ minXs.Capacity + maxXs.Capacity + minYs.Capacity + maxYs.Capacity
			+ bodyStatic.Capacity + bodySleeping.Capacity + bodyFilters.Capacity;
	}

	// Clears the broadphase after a snapshot restore so the next Update rebuilds
	// from the restored slots instead of trusting stale sorted entries.
	public void Clear()
	{
		pairs.Clear();
		order.Clear();
		for (int i = 0; i < inOrder.Count; i++)
			inOrder[i] = false;
	}

	private static bool IsEligible(BodyStorage storage, int index)
	{
		return index >= 0 && index < storage.generations.Count
			&& storage.active[index]
			&& storage.colliderTypes[index] != .None
			&& !storage.flags[index].HasFlag(.OutOfWorld);
	}

	private void EnsureCapacity(int slotCount)
	{
		while (inOrder.Count < slotCount)
		{
			inOrder.Add(false);
			minXs.Add(0.0f);
			maxXs.Add(0.0f);
			minYs.Add(0.0f);
			maxYs.Add(0.0f);
			bodyStatic.Add(false);
			bodySleeping.Add(false);
			bodyFilters.Add(CollisionFilter.Default);
		}
	}

	private void InsertionSortPairs()
	{
		for (int i = 1; i < pairs.Count; i++)
		{
			uint64 current = pairs[i];
			int j = i - 1;

			while (j >= 0 && pairs[j] > current)
			{
				pairs[j + 1] = pairs[j];
				j--;
			}

			pairs[j + 1] = current;
		}
	}
}
