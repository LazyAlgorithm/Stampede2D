using System;
using System.Collections;
using Stampede2D.Bodies;
using Stampede2D.Collision;
using Stampede2D.Colliders;
using Stampede2D.Globals;

namespace Stampede2D;

// Pair transitions. The touching collider pairs are carried from tick to tick
// (snapshotted and hashed); each Step and RefreshContacts diffs the narrowphase
// result against them. A pair the broadphase skips because nothing in it is
// awake stays touching. A fast body that enters and leaves a sensor within one
// tick gives a start and a stop (found by the continuous sweep, so under its
// rules; shortcut: at the start-of-tick orientation, rotation is not swept).
extension PhysicsWorld
{
	private struct SweptSensor
	{
		public PairState pair;
		public float time;
		public int shapeA; // On the sweeping body
		public int shapeB;

		public static bool operator<(SweptSensor a, SweptSensor b) => a.pair < b.pair;
	}

	private List<PairState> pairStates = new .() ~ delete _; // Sorted
	private List<PairState> nextPairStates = new .() ~ delete _;
	private List<PairState> observedPairs = new .() ~ delete _;
	private List<SweptSensor> sweptSensors = new .() ~ delete _;

	// Transitions of the last Step plus any RefreshContacts since; reading does
	// not consume them. Writes the first output.Length and returns the total.
	public int PairEvents(Span<PairEvent> output)
	{
		using (syncMonitor.Enter())
		{
			for (int i = 0; i < Math.Min(eventBuffer.pairEvents.Count, output.Length); i++)
				output[i] = eventBuffer.pairEvents[i];
			return eventBuffer.pairEvents.Count;
		}
	}

	// Whether any collider pair of the two bodies (by token, either order) with
	// this sensor flag is currently carried as touching.
	public bool PairTouching(uint32 bodyA, uint32 bodyB, bool sensor)
	{
		using (syncMonitor.Enter())
		{
			for (let pair in pairStates)
			{
				if (pair.isSensor == sensor && ((pair.tokenA == bodyA && pair.tokenB == bodyB)
					|| (pair.tokenA == bodyB && pair.tokenB == bodyA)))
					return true;
			}
			return false;
		}
	}

	private PairState MakePair(int indexA, int shapeA, int indexB, int shapeB, bool isSensor)
	{
		bool swap = indexA > indexB;
		int low = swap ? indexB : indexA;
		int high = swap ? indexA : indexB;

		PairState pair = .();
		pair.slotA = (uint32)low;
		pair.generationA = storage.generations[low];
		pair.colliderA = (int32)shapes.metas[swap ? shapeB : shapeA].colliderIndex;
		pair.tokenA = storage.tokens[low];
		pair.slotB = (uint32)high;
		pair.generationB = storage.generations[high];
		pair.colliderB = (int32)shapes.metas[swap ? shapeA : shapeB].colliderIndex;
		pair.tokenB = storage.tokens[high];
		pair.isSensor = isSensor;
		return pair;
	}

	// Diffs workerManifolds against the carried pairs. awakeAtMerge must describe
	// the bodies as the broadphase saw them.
	private void UpdatePairStates(int sliceCount)
	{
		observedPairs.Clear();
		for (int slice = 0; slice < sliceCount; slice++)
		{
			for (let manifold in workerManifolds[slice])
			{
				int indexA;
				int indexB;
				if (manifold.pointCount > 0 && !manifold.IsSpeculative && storage.TryGetIndex(manifold.bodyA, out indexA) && storage.TryGetIndex(manifold.bodyB, out indexB))
					observedPairs.Add(MakePair(indexA, manifold.shapeA, indexB, manifold.shapeB, manifold.isSensor));
			}
		}
		BroadphaseTree.HeapSort<PairState>(observedPairs);

		nextPairStates.Clear();
		int old = 0;
		int seen = 0;
		while (old < pairStates.Count || seen < observedPairs.Count)
		{
			// Chain segments repeat their collider pair.
			if (seen > 0 && seen < observedPairs.Count && !(observedPairs[seen - 1] < observedPairs[seen]))
			{
				seen++;
				continue;
			}

			if (seen >= observedPairs.Count || (old < pairStates.Count && pairStates[old] < observedPairs[seen]))
			{
				PairState gone = pairStates[old++];
				bool removed = !PairExists(gone);
				if (!removed && StaysUnexamined(gone))
					nextPairStates.Add(gone);
				else
					AddPairEvent(gone, false, removed);
				continue;
			}

			PairState current = observedPairs[seen++];
			if (old >= pairStates.Count || current < pairStates[old])
				AddPairEvent(current, true, false);
			else if (pairStates[old++].isSensor != current.isSensor)
			{
				AddPairEvent(pairStates[old - 1], false, false);
				AddPairEvent(current, true, false);
			}
			nextPairStates.Add(current);
		}
		Swap!(pairStates, nextPairStates);
	}

	private bool PairExists(PairState pair)
	{
		return BodyColliderExists(pair.slotA, pair.generationA, pair.colliderA)
			&& BodyColliderExists(pair.slotB, pair.generationB, pair.colliderB);
	}

	private bool BodyColliderExists(uint32 slot, uint32 generation, int32 collider)
	{
		int index = (int)slot;
		return index < storage.generations.Count && storage.active[index] && storage.generations[index] == generation
			&& shapes.FindCollider(index, collider).IsValid;
	}

	// Both sides asleep or fixed (but not both fixed): the broadphase did not look.
	private bool StaysUnexamined(PairState pair)
	{
		int a = (int)pair.slotA;
		int b = (int)pair.slotB;
		return !awakeAtMerge[a] && !awakeAtMerge[b] && !NeverCollide(storage, a, b, reportFixedPairs)
			&& storage.bodyAABBs[a].Expanded(PhysicsSettings.BroadphaseMargin).Overlaps(storage.bodyAABBs[b]);
	}

	private void AddPairEvent(PairState pair, bool started, bool removed)
	{
		bool swap = pair.tokenA > pair.tokenB;
		PairEvent event = .();
		event.bodyA = swap ? pair.tokenB : pair.tokenA;
		event.bodyB = swap ? pair.tokenA : pair.tokenB;
		event.colliderA = swap ? pair.colliderB : pair.colliderA;
		event.colliderB = swap ? pair.colliderA : pair.colliderB;
		event.started = started;
		event.removed = removed;
		event.isSensor = pair.isSensor;
		eventBuffer.pairEvents.Add(event);
	}

	// Notes a sensor collider pair the sweep enters from outside; whether it also
	// leaves is decided once every body's travel has been cut.
	private void SweepSensorPair(int indexA, int shapeA, int indexB, int shapeB, float halfWidthA)
	{
		CcdBody a = ccdBodies[indexA];
		CcdBody b = ccdBodies[indexB];
		float first = float.MaxValue;
		ConvexProxy proxyA = default;
		ConvexProxy proxyB = default;
		Vector2D frontA, frontB;
		for (int partA = 0; partA < PartCount(shapeA); partA++)
		{
			for (int partB = 0; partB < PartCount(shapeB); partB++)
			{
				BuildShapeProxyAt(shapeA, partA, .Zero, a.startRotation, ref proxyA, out frontA);
				BuildShapeProxyAt(shapeB, partB, b.start - a.start, b.startRotation, ref proxyB, out frontB);
				if (ConvexDistance.Compute(&proxyA, .Zero, &proxyB).distance <= 0.0f)
					return;

				float time;
				// The distance test rejects an unconverged near miss.
				if (TimeOfImpact(shapeA, partA, a, shapeB, partB, b, halfWidthA, out time)
					&& ConvexDistance.Compute(&proxyA, (a.move - b.move) * time, &proxyB).distance <= 0.0f)
					first = Math.Min(first, time);
			}
		}
		if (first == float.MaxValue)
			return;

		SweptSensor swept = .();
		swept.pair = MakePair(indexA, shapeA, indexB, shapeB, true);
		swept.time = first;
		swept.shapeA = shapeA;
		swept.shapeB = shapeB;
		sweptSensors.Add(swept);
	}

	// After the travel cuts: pairs reached before either body stopped, and left
	// again at the final positions, report a start and a stop.
	private void EmitSweptSensors()
	{
		BroadphaseTree.HeapSort<SweptSensor>(sweptSensors);
		// Both bodies of a dynamic pair may have swept it.
		PairState last = default;
		bool hasLast = false;
		for (let swept in sweptSensors)
		{
			if (hasLast && !(last < swept.pair))
				continue;

			int indexA = shapes.metas[swept.shapeA].bodyIndex;
			int indexB = shapes.metas[swept.shapeB].bodyIndex;
			if ((IsCcdMover(indexA) && swept.time > ccdBodies[indexA].toi)
				|| (IsCcdMover(indexB) && swept.time > ccdBodies[indexB].toi)
				|| IsCarried(swept.pair) || StillOverlaps(indexA, swept.shapeA, indexB, swept.shapeB))
				continue;

			last = swept.pair;
			hasLast = true;
			AddPairEvent(swept.pair, true, false);
			AddPairEvent(swept.pair, false, false);
		}
		sweptSensors.Clear();
	}

	private bool IsCarried(PairState pair)
	{
		int low = 0;
		int high = pairStates.Count;
		while (low < high)
		{
			int middle = (low + high) / 2;
			if (pairStates[middle] < pair)
				low = middle + 1;
			else
				high = middle;
		}
		return low < pairStates.Count && !(pair < pairStates[low]);
	}

	private bool StillOverlaps(int indexA, int shapeA, int indexB, int shapeB)
	{
		CcdBody a = ccdBodies[indexA];
		CcdBody b = ccdBodies[indexB];
		Vector2D travel = (storage.positions[indexA] - a.start) - (storage.positions[indexB] - b.start);
		ConvexProxy proxyA = default;
		ConvexProxy proxyB = default;
		Vector2D frontA, frontB;
		for (int partA = 0; partA < PartCount(shapeA); partA++)
		{
			for (int partB = 0; partB < PartCount(shapeB); partB++)
			{
				BuildShapeProxyAt(shapeA, partA, .Zero, a.startRotation, ref proxyA, out frontA);
				BuildShapeProxyAt(shapeB, partB, b.start - a.start, b.startRotation, ref proxyB, out frontB);
				if (ConvexDistance.Compute(&proxyA, travel, &proxyB).distance <= 0.0f)
					return true;
			}
		}
		return false;
	}
}
