using System;

namespace _2DPhysics.Colliders;

public struct BoxShape
{
	public nVector2 halfExtents;
	public nVector2 offset;
	public float restitution;
	public float friction;

	public float Width => halfExtents.x * 2.0f;
	public float Height => halfExtents.y * 2.0f;

	public this(float width, float height, float restitution = 0.5f, float friction = 0.4f, nVector2 offset = .Zero)
	{
		this.halfExtents = .(width * 0.5f, height * 0.5f);
		this.offset = offset;
		this.restitution = restitution;
		this.friction = friction;
	}

	public nVector2 GetCenter(nVector2 bodyPosition, float rotation)
	{
		float cos = Math.Cos(rotation);
		float sin = Math.Sin(rotation);
		return bodyPosition + .(
			offset.x * cos - offset.y * sin,
			offset.x * sin + offset.y * cos
		);
	}

	public AABB ComputeAABB(nVector2 bodyPosition, float rotation)
	{
		nVector2 center = GetCenter(bodyPosition, rotation);

		if (Math.Abs(rotation) < 0.0001f)
			return .(center - halfExtents, center + halfExtents);

		float cos = Math.Abs(Math.Cos(rotation));
		float sin = Math.Abs(Math.Sin(rotation));

		float worldHalfX = halfExtents.x * cos + halfExtents.y * sin;
		float worldHalfY = halfExtents.x * sin + halfExtents.y * cos;
		nVector2 rotatedExtent = .(worldHalfX, worldHalfY);

		return .(center - rotatedExtent, center + rotatedExtent);
	}

	// Solid rectangle inertia: I = (1/12) * m * (w^2 + h^2)
	public float ComputeInertia(float mass)
	{
		float w = Width;
		float h = Height;
		return (1.0f / 12.0f) * mass * (w * w + h * h);
	}
}
