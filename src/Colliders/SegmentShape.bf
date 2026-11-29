using System;
using _2DPhysics.Globals;

namespace _2DPhysics.Colliders;

// A one-sided line segment between two body-local points. Segments carry no
// thickness and no mass, so they behave as massless terrain edges; a body made
// only of segments stays at zero inertia and is normally static.
public struct SegmentShape
{
	public nVector2 p1;
	public nVector2 p2;
	public float restitution;
	public float friction;

	public this()
	{
		p1 = .Zero;
		p2 = .Zero;
		restitution = 0.0f;
		friction = 0.0f;
	}

	public this(nVector2 p1, nVector2 p2, float restitution = 0.5f, float friction = 0.4f)
	{
		this.p1 = p1;
		this.p2 = p2;
		this.restitution = restitution;
		this.friction = friction;
	}

	public float Length => (p2 - p1).Length;

	public nVector2 GetCenter()
	{
		return (p1 + p2) * 0.5f;
	}

	public float ComputeArea()
	{
		return 0.0f;
	}

	public nVector2 ComputeCentroid()
	{
		return GetCenter();
	}

	public float ComputeInertia(float mass)
	{
		return 0.0f;
	}

	public AABB ComputeAABB(nVector2 bodyPosition, float rotation)
	{
		float cos = PhysicsMath.Cos(rotation);
		float sin = PhysicsMath.Sin(rotation);

		nVector2 a = bodyPosition + .(p1.x * cos - p1.y * sin, p1.x * sin + p1.y * cos);
		nVector2 b = bodyPosition + .(p2.x * cos - p2.y * sin, p2.x * sin + p2.y * cos);

		return .(nVector2.Min(a, b), nVector2.Max(a, b));
	}
}
