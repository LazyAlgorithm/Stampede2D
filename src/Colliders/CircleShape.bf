using System;

namespace Stampede2D.Colliders;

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

	// The offset is a body-local vector, so it rotates with the body. The
	// rotation-less overload is kept for unrotated bodies and legacy callers.
	public nVector2 GetCenter(nVector2 bodyPosition)
	{
		return bodyPosition + offset;
	}

	public nVector2 GetCenter(nVector2 bodyPosition, float rotation)
	{
		return bodyPosition + offset.Rotate(rotation);
	}

	public AABB ComputeAABB(nVector2 bodyPosition)
	{
		return ComputeAABB(bodyPosition, 0.0f);
	}

	public AABB ComputeAABB(nVector2 bodyPosition, float rotation)
	{
		nVector2 center = GetCenter(bodyPosition, rotation);
		nVector2 extent = .(radius, radius);
		return .(center - extent, center + extent);
	}

	// Solid disk inertia about the shape center: I = 0.5 * m * r^2
	public float ComputeInertia(float mass)
	{
		return 0.5f * mass * radius * radius;
	}
}
