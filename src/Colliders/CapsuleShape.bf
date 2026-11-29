using System;
using Stampede2D.Globals;

namespace Stampede2D.Colliders;

// A capsule is the swept disc of the local segment (p1, p2) with the given
// radius. Both endpoints are body-local, so they rotate with the body, and the
// mass centroid is their midpoint. All mass properties are analytic about that
// midpoint; compound bodies add the parallel-axis term themselves.
public struct CapsuleShape
{
	public nVector2 p1;
	public nVector2 p2;
	public float radius;
	public float restitution;
	public float friction;

	public this()
	{
		p1 = .Zero;
		p2 = .Zero;
		radius = 0.0f;
		restitution = 0.0f;
		friction = 0.0f;
	}

	public this(nVector2 p1, nVector2 p2, float radius, float restitution = 0.6f, float friction = 0.4f)
	{
		this.p1 = p1;
		this.p2 = p2;
		this.radius = radius;
		this.restitution = restitution;
		this.friction = friction;
	}

	// Convenience for a capsule aligned with the body-local X axis.
	public static CapsuleShape FromCenterHalfLength(nVector2 center, float halfLength, float radius, float restitution = 0.6f, float friction = 0.4f)
	{
		return .(center - .(halfLength, 0.0f), center + .(halfLength, 0.0f), radius, restitution, friction);
	}

	public float Length => (p2 - p1).Length;
	public float HalfLength => Length * 0.5f;

	public nVector2 GetCenter()
	{
		return (p1 + p2) * 0.5f;
	}

	// 2r * L rectangle plus the two half-disc caps.
	public float ComputeArea()
	{
		float r = Math.Max(radius, 0.0f);
		return 2.0f * r * Length + PhysicsMath.Pi * r * r;
	}

	public nVector2 ComputeCentroid()
	{
		return GetCenter();
	}

	// Inertia about the capsule midpoint. Decomposition: a 2r x L rectangle and
	// two half discs whose centroid sits 4r/(3*pi) from the flat edge.
	public float ComputeInertia(float mass)
	{
		float length = Length;
		float r = Math.Max(radius, 0.0f);
		float area = 2.0f * r * length + PhysicsMath.Pi * r * r;

		if (mass <= 0.0f)
			return 0.0f;

		if (area <= PhysicsMath.Epsilon)
		{
			// Radius zero: a thin rod about its midpoint.
			float half = length * 0.5f;
			return (1.0f / 3.0f) * mass * half * half;
		}

		float h = length * 0.5f;
		float rectArea = 4.0f * h * r;
		float capArea = PhysicsMath.Pi * r * r;
		float rectMass = mass * rectArea / area;
		float capMass = mass * capArea / area;
		float halfDiscCentroid = 4.0f * r / (3.0f * PhysicsMath.Pi);

		float rectInertia = (1.0f / 3.0f) * rectMass * (h * h + r * r);
		float capInertia = capMass * (0.5f * r * r + h * h + 2.0f * h * halfDiscCentroid);
		return rectInertia + capInertia;
	}

	public AABB ComputeAABB(nVector2 bodyPosition, float rotation)
	{
		float cos = PhysicsMath.Cos(rotation);
		float sin = PhysicsMath.Sin(rotation);

		nVector2 a = bodyPosition + .(p1.x * cos - p1.y * sin, p1.x * sin + p1.y * cos);
		nVector2 b = bodyPosition + .(p2.x * cos - p2.y * sin, p2.x * sin + p2.y * cos);
		nVector2 extent = .(Math.Max(radius, 0.0f), Math.Max(radius, 0.0f));

		return .(nVector2.Min(a, b) - extent, nVector2.Max(a, b) + extent);
	}
}
