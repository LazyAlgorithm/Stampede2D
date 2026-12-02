using System;
using System.Collections;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Stampede2D.Collision;

public enum BroadphaseKind
{
	// One-dimensional sweep-and-prune over every body (BroadphaseSAP).
	SAP,
	// Separate static and dynamic AABB trees (BroadphaseTree).
	Tree
}

// Tree broadphase with the same pair interface as BroadphaseSAP. Bodies live in
// one of two AABBTrees (static / non-static) keyed by body slot; a proxy stores a
// fat AABB (the SAP interval, BroadphaseMargin around the body, plus FatSlack)
// and is only reinserted once the exact interval leaves it. Candidates from the
// tree are re-tested against the exact interval, so the emitted pair set equals
// SAP's, and the final heap sort gives the same ascending canonical pairKey order.
public class BroadphaseTree
{
	// Extra room around the SAP interval before a proxy must be reinserted.
	public const float FatSlack = 0.15f;

	public List<uint64> pairs = new .() ~ delete _;
	public int PairCount => pairs.Count;

	public AABBTree staticTree = new .() ~ delete _;
	public AABBTree dynamicTree = new .() ~ delete _;

	private BodyStorage queryStorage;
	private List<int> proxies = new .() ~ delete _;
	// 0 = not in a tree, 1 = static tree, 2 = dynamic tree.
	private List<uint8> kinds = new .() ~ delete _;
	private List<int> candidates = new .() ~ delete _;
	private List<int> bulkLeaves = new .() ~ delete _;

	public void Update(BodyStorage storage)
	{
		Update(storage, null);
	}

	public void Update(BodyStorage storage, JointStorage joints)
	{
		Sync(storage);
		int slotCount = storage.generations.Count;
		float margin = PhysicsSettings.BroadphaseMargin;

		// 2. Every non-static body asks both trees; slot order x sorted output
		// keeps the result independent of tree shape.
		pairs.Clear();
		for (int slot = 0; slot < slotCount; slot++)
		{
			if (kinds[slot] != 2)
				continue;

			AABB exactA = Exact(storage, slot, margin);
			bool sleepingA = storage.flags[slot].HasFlag(.IsSleeping);
			CollisionFilter filterA = storage.GetCollisionFilter(slot);

			candidates.Clear();
			dynamicTree.QueryAABB(exactA, candidates);
			staticTree.QueryAABB(exactA, candidates);

			for (int other in candidates)
			{
				if (other == slot || !exactA.Overlaps(Exact(storage, other, margin)))
					continue;

				bool otherStatic = kinds[other] == 1;
				// Each dynamic pair is found from both sides; keep the lower slot.
				if (!otherStatic && other < slot)
					continue;

				// Sleeping bodies only pair with an awake non-static partner.
				if (sleepingA && (otherStatic || storage.flags[other].HasFlag(.IsSleeping)))
					continue;

				if (!filterA.ShouldCollide(storage.GetCollisionFilter(other)))
					continue;

				if (joints != null && joints.SuppressesContact(slot, other))
					continue;

				pairs.Add(BroadphaseSAP.MakePairKey(slot, other));
			}
		}

		HeapSort<uint64>(pairs);
	}

	// Brings every proxy in line with its body (storage.bodyAABBs must be current)
	// without generating pairs; queries use this between steps.
	public void Sync(BodyStorage storage)
	{
		queryStorage = storage;
		int slotCount = storage.generations.Count;
		while (proxies.Count < slotCount)
		{
			proxies.Add(-1);
			kinds.Add(0);
		}

		float margin = PhysicsSettings.BroadphaseMargin;

		// A restored snapshot may hold fewer slots than were ever proxied.
		for (int slot = slotCount; slot < proxies.Count; slot++)
			Remove(slot);

		// 1. Bring every proxy in line with its body: add, remove, switch tree,
		// or reinsert when the exact interval escaped the fat bounds.
		bulkLeaves.Clear();
		for (int slot = 0; slot < slotCount; slot++)
		{
			if (!IsEligible(storage, slot))
			{
				Remove(slot);
				continue;
			}

			uint8 want = storage.flags[slot].HasFlag(.IsStatic) ? 1 : 2;
			AABB exact = Exact(storage, slot, margin);
			AABBTree tree = want == 1 ? staticTree : dynamicTree;

			if (kinds[slot] == want)
			{
				if (!tree.GetBounds(proxies[slot]).Contains(exact))
					tree.MoveProxy(proxies[slot], exact.Expanded(FatSlack));
				continue;
			}

			Remove(slot);
			kinds[slot] = want;
			if (want == 1)
			{
				proxies[slot] = tree.AllocateLeaf(exact.Expanded(FatSlack), slot);
				bulkLeaves.Add(proxies[slot]);
			}
			else
			{
				proxies[slot] = tree.CreateProxy(exact.Expanded(FatSlack), slot);
			}
		}
		staticTree.BulkInsert(bulkLeaves);
	}

	// Slots whose tight body AABB overlaps region, ascending. Valid after Update().
	public void QueryAABB(AABB region, List<int> slots)
	{
		slots.Clear();
		dynamicTree.QueryAABB(region, slots);
		staticTree.QueryAABB(region, slots);

		int write = 0;
		for (int read = 0; read < slots.Count; read++)
		{
			if (queryStorage.bodyAABBs[slots[read]].Overlaps(region))
				slots[write++] = slots[read];
		}
		slots.Resize(write);
		HeapSort<int>(slots);
	}

	// Slots whose fat proxy touches the segment (candidates for a ray cast), ascending.
	public void QueryRay(Vector2D start, Vector2D end, List<int> slots)
	{
		slots.Clear();
		dynamicTree.QueryRay(start, end, slots);
		staticTree.QueryRay(start, end, slots);
		HeapSort<int>(slots);
	}

	public int GetBufferCapacity()
	{
		return pairs.Capacity + proxies.Capacity + kinds.Capacity + candidates.Capacity
			+ bulkLeaves.Capacity + staticTree.GetBufferCapacity() + dynamicTree.GetBufferCapacity();
	}

	private static AABB Exact(BodyStorage storage, int slot, float margin)
	{
		AABB aabb = storage.bodyAABBs[slot];
		return .(.(aabb.min.x - margin, aabb.min.y - margin), .(aabb.max.x + margin, aabb.max.y + margin));
	}

	private void Remove(int slot)
	{
		if (kinds[slot] == 0)
			return;

		(kinds[slot] == 1 ? staticTree : dynamicTree).DestroyProxy(proxies[slot]);
		kinds[slot] = 0;
		proxies[slot] = -1;
	}

	private static bool IsEligible(BodyStorage storage, int index)
	{
		return storage.active[index]
			&& storage.colliderTypes[index] != .None
			&& !storage.flags[index].HasFlag(.OutOfWorld);
	}

	// In-place, allocation-free O(n log n) sort.
	public static void HeapSort<T>(List<T> list) where bool : operator T < T
	{
		int count = list.Count;
		for (int start = count / 2 - 1; start >= 0; start--)
			SiftDown<T>(list, start, count);
		for (int end = count - 1; end > 0; end--)
		{
			T temp = list[0];
			list[0] = list[end];
			list[end] = temp;
			SiftDown<T>(list, 0, end);
		}
	}

	private static void SiftDown<T>(List<T> list, int start, int count) where bool : operator T < T
	{
		int root = start;
		while (true)
		{
			int child = root * 2 + 1;
			if (child >= count)
				return;
			if (child + 1 < count && list[child] < list[child + 1])
				child++;
			if (!(list[root] < list[child]))
				return;
			T temp = list[root];
			list[root] = list[child];
			list[child] = temp;
			root = child;
		}
	}
}
