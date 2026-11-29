using System;
using System.Collections;
using _2DPhysics.Bodies;
using _2DPhysics.Globals;

namespace _2DPhysics.Colliders;

// Per-shape metadata shared by every typed pool. Shapes of one body form an
// intrusive singly linked list (firstShapeIndices[bodyIndex] -> nextShapeIndex)
// so a body with several collider pieces costs no per-body allocation.
public struct ShapeMeta
{
	public ColliderType type;
	public CollisionFilter filter;
	public float restitution;
	public float friction;
	public int bodyIndex;
	public int nextShapeIndex;
	public int poolIndex;
	public uint32 generation;
	public bool active;
}

// Structure of Arrays storage for every collider shape in the world. Each shape
// type owns a packed typed pool, while ShapeMeta indexes stay stable for ShapeId
// handles and carry the generation used to invalidate removed shapes.
public class ShapeStorage
{
	public List<CircleShape> circles = new .() ~ delete _;
	public List<BoxShape> boxes = new .() ~ delete _;
	public List<ShapeMeta> metas = new .() ~ delete _;

	// Head of each body's shape list, indexed by body slot.
	public List<int> firstShapeIndices = new .() ~ delete _;

	// Shared vertex pool used by chain shapes (segments are addressed as a range
	// inside this list). Free ranges are coalesced lazily by first-fit reuse.
	public List<nVector2> chainVertices = new .() ~ delete _;

	private List<int> freeMetas = new .() ~ delete _;
	private List<int> freeCircles = new .() ~ delete _;
	private List<int> freeBoxes = new .() ~ delete _;
	private List<int> freeChainStarts = new .() ~ delete _;
	private List<int> freeChainCounts = new .() ~ delete _;

	public void EnsureBodyCapacity(int bodyCount)
	{
		while (firstShapeIndices.Count < bodyCount)
			firstShapeIndices.Add(-1);
	}

	public bool IsShapeValid(ShapeId id)
	{
		int metaIndex;
		return TryGetMeta(id, out metaIndex);
	}

	public bool TryGetMeta(ShapeId id, out int metaIndex)
	{
		metaIndex = (int)id.index;
		if (!id.IsValid || metaIndex < 0 || metaIndex >= metas.Count)
			return false;
		if (!metas[metaIndex].active || metas[metaIndex].generation != id.generation)
			return false;
		return true;
	}

	public int GetFirstShapeIndex(int bodyIndex)
	{
		if (bodyIndex < 0 || bodyIndex >= firstShapeIndices.Count)
			return -1;
		return firstShapeIndices[bodyIndex];
	}

	public int GetNextShapeIndex(int shapeIndex)
	{
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return -1;
		return metas[shapeIndex].nextShapeIndex;
	}

	public ColliderType GetShapeType(int shapeIndex)
	{
		if (shapeIndex < 0 || shapeIndex >= metas.Count || !metas[shapeIndex].active)
			return .None;
		return metas[shapeIndex].type;
	}

	public ColliderType GetFirstShapeType(int bodyIndex)
	{
		return GetShapeType(GetFirstShapeIndex(bodyIndex));
	}

	public ShapeId AddCircle(int bodyIndex, CircleShape shape, CollisionFilter filter)
	{
		int metaIndex = AllocateMeta(.Circle, bodyIndex, filter, shape.restitution, shape.friction);

		int poolIndex;
		if (freeCircles.Count > 0)
			poolIndex = freeCircles.PopBack();
		else
			poolIndex = circles.Count;

		while (circles.Count <= poolIndex)
			circles.Add(CircleShape(0.0f));

		circles[poolIndex] = shape;
		metas[metaIndex].poolIndex = poolIndex;
		LinkShape(bodyIndex, metaIndex);
		return .((uint32)metaIndex, metas[metaIndex].generation);
	}

	public ShapeId AddBox(int bodyIndex, BoxShape shape, CollisionFilter filter)
	{
		int metaIndex = AllocateMeta(.Box, bodyIndex, filter, shape.restitution, shape.friction);

		int poolIndex;
		if (freeBoxes.Count > 0)
			poolIndex = freeBoxes.PopBack();
		else
			poolIndex = boxes.Count;

		while (boxes.Count <= poolIndex)
			boxes.Add(BoxShape(0.0f, 0.0f));

		boxes[poolIndex] = shape;
		metas[metaIndex].poolIndex = poolIndex;
		LinkShape(bodyIndex, metaIndex);
		return .((uint32)metaIndex, metas[metaIndex].generation);
	}

	public bool RemoveShape(ShapeId id)
	{
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
			return false;
		FreeSlot(metaIndex);
		return true;
	}

	public void RemoveShapesOfBody(int bodyIndex)
	{
		if (bodyIndex < 0 || bodyIndex >= firstShapeIndices.Count)
			return;

		int shapeIndex = firstShapeIndices[bodyIndex];
		firstShapeIndices[bodyIndex] = -1;

		while (shapeIndex >= 0)
		{
			int next = metas[shapeIndex].nextShapeIndex;
			FreeSlot(shapeIndex);
			shapeIndex = next;
		}
	}

	public int GetShapeCount(int bodyIndex)
	{
		int count = 0;
		for (int shapeIndex = GetFirstShapeIndex(bodyIndex); shapeIndex >= 0; shapeIndex = GetNextShapeIndex(shapeIndex))
			count++;
		return count;
	}

	public bool TryGetCircleAt(int shapeIndex, out CircleShape shape)
	{
		shape = CircleShape(0.0f);
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return false;
		var meta = ref metas[shapeIndex];
		if (!meta.active || meta.type != .Circle)
			return false;
		shape = circles[meta.poolIndex];
		return true;
	}

	public bool TryGetBoxAt(int shapeIndex, out BoxShape shape)
	{
		shape = BoxShape(0.0f, 0.0f);
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return false;
		var meta = ref metas[shapeIndex];
		if (!meta.active || meta.type != .Box)
			return false;
		shape = boxes[meta.poolIndex];
		return true;
	}

	public bool TryGetCircle(ShapeId id, out CircleShape shape)
	{
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
		{
			shape = CircleShape(0.0f);
			return false;
		}
		return TryGetCircleAt(metaIndex, out shape);
	}

	public bool TryGetBox(ShapeId id, out BoxShape shape)
	{
		int metaIndex;
		if (!TryGetMeta(id, out metaIndex))
		{
			shape = BoxShape(0.0f, 0.0f);
			return false;
		}
		return TryGetBoxAt(metaIndex, out shape);
	}

	// Area of the shape in square meters; unknown/not-yet-implemented types
	// contribute no mass.
	public float GetShapeArea(int shapeIndex)
	{
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return 0.0f;

		var meta = ref metas[shapeIndex];
		switch (meta.type)
		{
		case .Circle:
			{
				CircleShape circle = circles[meta.poolIndex];
				return PhysicsMath.Pi * circle.radius * circle.radius;
			}
		case .Box:
			{
				BoxShape boxShape = boxes[meta.poolIndex];
				return boxShape.Width * boxShape.Height;
			}
		default:
			return 0.0f;
		}
	}

	// Body-local centroid of the shape (offsets are stored unrotated).
	public nVector2 GetShapeCentroid(int shapeIndex)
	{
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return .Zero;

		var meta = ref metas[shapeIndex];
		switch (meta.type)
		{
		case .Circle: return circles[meta.poolIndex].offset;
		case .Box: return boxes[meta.poolIndex].offset;
		default: return .Zero;
		}
	}

	// Inertia about the shape's own centroid for the given shape mass.
	public float GetShapeInertia(int shapeIndex, float shapeMass)
	{
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
			return 0.0f;

		var meta = ref metas[shapeIndex];
		switch (meta.type)
		{
		case .Circle: return circles[meta.poolIndex].ComputeInertia(shapeMass);
		case .Box: return boxes[meta.poolIndex].ComputeInertia(shapeMass);
		default: return 0.0f;
		}
	}

	public bool TryComputeShapeAABB(int shapeIndex, nVector2 bodyPosition, float bodyRotation, out AABB aabb)
	{
		if (shapeIndex < 0 || shapeIndex >= metas.Count)
		{
			aabb = .(bodyPosition, bodyPosition);
			return false;
		}

		var meta = ref metas[shapeIndex];
		switch (meta.type)
		{
		case .Circle:
			aabb = circles[meta.poolIndex].ComputeAABB(bodyPosition, bodyRotation);
			return true;
		case .Box:
			aabb = boxes[meta.poolIndex].ComputeAABB(bodyPosition, bodyRotation);
			return true;
		default:
			aabb = .(bodyPosition, bodyPosition);
			return true;
		}
	}

	public int AllocateChainVertices(Span<nVector2> values)
	{
		int count = values.Length;
		if (count <= 0)
			return -1;

		for (int i = 0; i < freeChainStarts.Count; i++)
		{
			if (freeChainCounts[i] < count)
				continue;

			int start = freeChainStarts[i];
			int remaining = freeChainCounts[i] - count;
			if (remaining > 0)
			{
				freeChainStarts[i] = start + count;
				freeChainCounts[i] = remaining;
			}
			else
			{
				freeChainStarts.RemoveAt(i);
				freeChainCounts.RemoveAt(i);
			}

			for (int v = 0; v < count; v++)
				chainVertices[start + v] = values[v];
			return start;
		}

		int newStart = chainVertices.Count;
		for (int v = 0; v < count; v++)
			chainVertices.Add(values[v]);
		return newStart;
	}

	public void FreeChainVertices(int start, int count)
	{
		if (start < 0 || count <= 0)
			return;
		freeChainStarts.Add(start);
		freeChainCounts.Add(count);
	}

	public nVector2 GetChainVertex(int start, int offset)
	{
		int index = start + offset;
		if (start < 0 || index < 0 || index >= chainVertices.Count)
			return .Zero;
		return chainVertices[index];
	}

	private int AllocateMeta(ColliderType type, int bodyIndex, CollisionFilter filter, float restitution, float friction)
	{
		int metaIndex;
		if (freeMetas.Count > 0)
			metaIndex = freeMetas.PopBack();
		else
			metaIndex = metas.Count;

		while (metas.Count <= metaIndex)
			metas.Add(ShapeMeta());

		var meta = ref metas[metaIndex];
		meta.type = type;
		meta.filter = filter.IsUnset ? CollisionFilter.Default : filter;
		meta.restitution = restitution;
		meta.friction = friction;
		meta.bodyIndex = bodyIndex;
		meta.nextShapeIndex = -1;
		meta.poolIndex = -1;
		meta.active = true;
		meta.generation++;
		if (meta.generation == 0)
			meta.generation = 1;
		return metaIndex;
	}

	// Appends to the body's list so the first shape added stays the primary
	// shape used by the legacy single-shape narrowphase.
	private void LinkShape(int bodyIndex, int metaIndex)
	{
		EnsureBodyCapacity(bodyIndex + 1);
		metas[metaIndex].bodyIndex = bodyIndex;
		metas[metaIndex].nextShapeIndex = -1;

		if (firstShapeIndices[bodyIndex] < 0)
		{
			firstShapeIndices[bodyIndex] = metaIndex;
			return;
		}

		int current = firstShapeIndices[bodyIndex];
		while (metas[current].nextShapeIndex >= 0)
			current = metas[current].nextShapeIndex;
		metas[current].nextShapeIndex = metaIndex;
	}

	private void UnlinkShape(int bodyIndex, int metaIndex)
	{
		if (bodyIndex < 0 || bodyIndex >= firstShapeIndices.Count)
			return;

		if (firstShapeIndices[bodyIndex] == metaIndex)
		{
			firstShapeIndices[bodyIndex] = metas[metaIndex].nextShapeIndex;
			return;
		}

		int current = firstShapeIndices[bodyIndex];
		while (current >= 0)
		{
			int next = metas[current].nextShapeIndex;
			if (next == metaIndex)
			{
				metas[current].nextShapeIndex = metas[metaIndex].nextShapeIndex;
				return;
			}
			current = next;
		}
	}

	private void FreeSlot(int metaIndex)
	{
		var meta = ref metas[metaIndex];
		UnlinkShape(meta.bodyIndex, metaIndex);

		switch (meta.type)
		{
		case .Circle: freeCircles.Add(meta.poolIndex);
		case .Box: freeBoxes.Add(meta.poolIndex);
		default: break;
		}

		meta.type = .None;
		meta.active = false;
		meta.bodyIndex = -1;
		meta.nextShapeIndex = -1;
		meta.poolIndex = -1;
		meta.generation++;
		if (meta.generation == 0)
			meta.generation = 1;

		freeMetas.Add(metaIndex);
	}
}
