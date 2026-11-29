using System;
using System.Collections;
using _2DPhysics.Globals;

namespace _2DPhysics.Colliders;

// A polyline of connected segments. The vertex buffer belongs to ShapeStorage
// (shared by every chain in the world, so a chain costs no per-shape vertex
// memory) and this shape only keeps the range [start, start + count). A loop
// chain closes the last segment back onto the first vertex.
//
// Chains carry no thickness and no mass, so they are massless terrain; the
// narrowphase treats each consecutive pair as a SegmentShape and uses the
// neighbouring vertices as ghost points to keep contacts from snagging seams.
public struct ChainShape
{
	public List<nVector2> vertices;
	public int start;
	public int count;
	public bool loop;
	public float restitution;
	public float friction;

	public this()
	{
		vertices = null;
		start = 0;
		count = 0;
		loop = false;
		restitution = 0.0f;
		friction = 0.0f;
	}

	public this(List<nVector2> vertices, int start, int count, bool loop, float restitution = 0.5f, float friction = 0.4f)
	{
		this.vertices = vertices;
		this.start = start;
		this.count = count;
		this.loop = loop;
		this.restitution = restitution;
		this.friction = friction;
	}

	public int SegmentCount
	{
		get
		{
			if (count < 2)
				return 0;
			return loop ? count : count - 1;
		}
	}

	public nVector2 GetVertex(int index)
	{
		return vertices[start + index];
	}

	public nVector2 GetSegmentStart(int segmentIndex)
	{
		return GetVertex(segmentIndex);
	}

	public nVector2 GetSegmentEnd(int segmentIndex)
	{
		return GetVertex((segmentIndex + 1) % count);
	}

	public float ComputeArea()
	{
		return 0.0f;
	}

	public nVector2 ComputeCentroid()
	{
		if (vertices == null || count <= 0 || start < 0 || start + count > vertices.Count)
			return .Zero;

		nVector2 sum = .Zero;
		for (int i = 0; i < count; i++)
			sum += GetVertex(i);
		return sum / (float)count;
	}

	public float ComputeInertia(float mass)
	{
		return 0.0f;
	}

	public AABB ComputeAABB(nVector2 bodyPosition, float rotation)
	{
		if (vertices == null || count <= 0 || start < 0 || start + count > vertices.Count)
			return .(bodyPosition, bodyPosition);

		float cos = PhysicsMath.Cos(rotation);
		float sin = PhysicsMath.Sin(rotation);

		nVector2 local = GetVertex(0);
		nVector2 first = bodyPosition + .(local.x * cos - local.y * sin, local.x * sin + local.y * cos);
		nVector2 min = first;
		nVector2 max = first;

		for (int i = 1; i < count; i++)
		{
			local = GetVertex(i);
			nVector2 world = bodyPosition + .(local.x * cos - local.y * sin, local.x * sin + local.y * cos);
			min = nVector2.Min(min, world);
			max = nVector2.Max(max, world);
		}

		return .(min, max);
	}
}
