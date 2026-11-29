using System;

namespace _2DPhysics.Colliders;

public struct CircleShape
{
	public float radius;
	public nVector2 offset;
	public float restitution;
	public float friction;

	public this(float radius, float restitution = 0.6f, float friction = 0.4f, nVector2 offset = .Zero)
	{
		this.radius = radius;
		this.offset = offset;
		this.restitution = restitution;
		this.friction = friction;
	}

	public nVector2 GetCenter(nVector2 bodyPosition)
	{
		return bodyPosition + offset;
	}

	public AABB ComputeAABB(nVector2 bodyPosition)
	{
		nVector2 center = bodyPosition + offset;
		nVector2 extent = .(radius, radius);
		return .(center - extent, center + extent);
	}

	// Solid disk inertia: I = 0.5 * m * r^2
	public float ComputeInertia(float mass)
	{
		return 0.5f * mass * radius * radius;
	}
}
