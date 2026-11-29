using System;
using _2DPhysics.Bodies;
using _2DPhysics.Colliders;

namespace _2DPhysics.Collision;

public static class ImpulseSolver
{
	const float RestThreshold = 0.25f;
	const float Epsilon = 0.00001f;

	public static void ResolveContact(BodyStorage storage, ContactManifold manifold)
	{
		if (manifold.pointCount <= 0)
			return;

		int indexA;
		if (!storage.TryGetIndex(manifold.bodyA, out indexA))
			return;

		int indexB;
		if (!storage.TryGetIndex(manifold.bodyB, out indexB))
			return;

		float totalInvMass = storage.invMasses[indexA] + storage.invMasses[indexB];
		if (totalInvMass <= Epsilon)
			return;

		// 1. Positional separation once per manifold using the deepest point.
		float penetration = manifold.MaxPenetration;
		if (penetration > 0.0f)
		{
			nVector2 correction = manifold.normal * (penetration / totalInvMass);
			nVector2 positionA = storage.positions[indexA] + correction * storage.invMasses[indexA];
			nVector2 positionB = storage.positions[indexB] - correction * storage.invMasses[indexB];
			storage.positions[indexA] = positionA;
			storage.positions[indexB] = positionB;
		}

		// 2. Velocity impulse at every contact point.
		for (int pointIndex = 0; pointIndex < manifold.pointCount; pointIndex++)
			ResolvePoint(storage, manifold, manifold.points[pointIndex], indexA, indexB, totalInvMass);
	}

	private static void ResolvePoint(
		BodyStorage storage,
		ContactManifold manifold,
		ContactPoint point,
		int indexA,
		int indexB,
		float totalInvMass)
	{
		float invMassA = storage.invMasses[indexA];
		float invMassB = storage.invMasses[indexB];
		float invInertiaA = storage.invInertias[indexA];
		float invInertiaB = storage.invInertias[indexB];

		nVector2 positionA = storage.positions[indexA];
		nVector2 positionB = storage.positions[indexB];

		// Relative velocity at this contact point
		nVector2 rA = point.position - positionA;
		nVector2 rB = point.position - positionB;

		nVector2 velocityA = storage.velocities[indexA];
		nVector2 velocityB = storage.velocities[indexB];
		float angularA = storage.angularVelocities[indexA];
		float angularB = storage.angularVelocities[indexB];

		nVector2 contactVelocityA = velocityA + .(-angularA * rA.y, angularA * rA.x);
		nVector2 contactVelocityB = velocityB + .(-angularB * rB.y, angularB * rB.x);
		nVector2 relativeVelocity = contactVelocityA - contactVelocityB;

		float velocityAlongNormal = nVector2.Dot(relativeVelocity, manifold.normal);
		if (velocityAlongNormal > 0.0f)
			return;

		float restitutionA = storage.GetRestitution(indexA);
		float restitutionB = storage.GetRestitution(indexB);
		float e = Math.Min(restitutionA, restitutionB);
		float restitution = (-velocityAlongNormal < RestThreshold) ? 0.0f : e;

		float rACrossN = rA.x * manifold.normal.y - rA.y * manifold.normal.x;
		float rBCrossN = rB.x * manifold.normal.y - rB.y * manifold.normal.x;

		float denominator = totalInvMass
			+ (rACrossN * rACrossN) * invInertiaA
			+ (rBCrossN * rBCrossN) * invInertiaB;

		if (denominator <= Epsilon)
			return;

		// 3. Normal bounce impulse
		float j = -(1.0f + restitution) * velocityAlongNormal / denominator;
		nVector2 impulse = manifold.normal * j;

		velocityA += impulse * invMassA;
		angularA += rACrossN * j * invInertiaA;
		velocityB -= impulse * invMassB;
		angularB -= rBCrossN * j * invInertiaB;

		// 4. Tangential friction impulse
		contactVelocityA = velocityA + .(-angularA * rA.y, angularA * rA.x);
		contactVelocityB = velocityB + .(-angularB * rB.y, angularB * rB.x);
		relativeVelocity = contactVelocityA - contactVelocityB;

		nVector2 tangent = relativeVelocity - manifold.normal * nVector2.Dot(relativeVelocity, manifold.normal);
		float tangentLength = tangent.Length;

		if (tangentLength > 0.0001f)
		{
			tangent /= tangentLength;
			float rACrossT = rA.x * tangent.y - rA.y * tangent.x;
			float rBCrossT = rB.x * tangent.y - rB.y * tangent.x;

			float tangentDenominator = totalInvMass
				+ (rACrossT * rACrossT) * invInertiaA
				+ (rBCrossT * rBCrossT) * invInertiaB;

			if (tangentDenominator > Epsilon)
			{
				float jt = -nVector2.Dot(relativeVelocity, tangent) / tangentDenominator;
				float frictionA = storage.GetFriction(indexA);
				float frictionB = storage.GetFriction(indexB);
				float mu = Math.Sqrt(frictionA * frictionB);
				jt = Math.Clamp(jt, -j * mu, j * mu);

				nVector2 frictionImpulse = tangent * jt;
				velocityA += frictionImpulse * invMassA;
				angularA += rACrossT * jt * invInertiaA;
				velocityB -= frictionImpulse * invMassB;
				angularB -= rBCrossT * jt * invInertiaB;
			}
		}

		storage.velocities[indexA] = velocityA;
		storage.velocities[indexB] = velocityB;
		storage.angularVelocities[indexA] = angularA;
		storage.angularVelocities[indexB] = angularB;
	}

	public static void ResolveWorldBounds(BodyStorage storage, BodyId bodyId, AABB bounds)
	{
		int index;
		if (!storage.TryGetIndex(bodyId, out index))
			return;

		if (storage.flags[index].HasFlag(.IsStatic))
			return;

		if (storage.colliderTypes[index] == .None)
			return;

		AABB aabb = storage.ComputeAABB(index);
		nVector2 position = storage.positions[index];

		if (aabb.min.x < bounds.min.x)
		{
			position.x += bounds.min.x - aabb.min.x;
			storage.positions[index] = position;
			ApplyBoundaryImpulse(storage, index, .(1.0f, 0.0f), .(bounds.min.x, (aabb.min.y + aabb.max.y) * 0.5f));
		}
		else if (aabb.max.x > bounds.max.x)
		{
			position.x -= aabb.max.x - bounds.max.x;
			storage.positions[index] = position;
			ApplyBoundaryImpulse(storage, index, .(-1.0f, 0.0f), .(bounds.max.x, (aabb.min.y + aabb.max.y) * 0.5f));
		}

		if (aabb.min.y < bounds.min.y)
		{
			position.y += bounds.min.y - aabb.min.y;
			storage.positions[index] = position;
			ApplyBoundaryImpulse(storage, index, .(0.0f, 1.0f), .((aabb.min.x + aabb.max.x) * 0.5f, bounds.min.y));
		}
		else if (aabb.max.y > bounds.max.y)
		{
			position.y -= aabb.max.y - bounds.max.y;
			storage.positions[index] = position;
			ApplyBoundaryImpulse(storage, index, .(0.0f, -1.0f), .((aabb.min.x + aabb.max.x) * 0.5f, bounds.max.y));
		}
	}

	private static void ApplyBoundaryImpulse(BodyStorage storage, int index, nVector2 normal, nVector2 contactPoint)
	{
		nVector2 position = storage.positions[index];
		nVector2 velocity = storage.velocities[index];
		float angularVelocity = storage.angularVelocities[index];
		float invMass = storage.invMasses[index];
		float invInertia = storage.invInertias[index];

		nVector2 r = contactPoint - position;
		nVector2 contactVelocity = velocity + .(-angularVelocity * r.y, angularVelocity * r.x);

		float velocityAlongNormal = nVector2.Dot(contactVelocity, normal);
		if (velocityAlongNormal > 0.0f)
			return;

		float restitution = (-velocityAlongNormal < RestThreshold) ? 0.0f : storage.GetRestitution(index);
		float rCrossN = r.x * normal.y - r.y * normal.x;
		float denominator = invMass + (rCrossN * rCrossN) * invInertia;
		if (denominator <= Epsilon)
			return;

		float j = -(1.0f + restitution) * velocityAlongNormal / denominator;
		velocity += normal * (j * invMass);
		angularVelocity += rCrossN * j * invInertia;

		contactVelocity = velocity + .(-angularVelocity * r.y, angularVelocity * r.x);
		nVector2 tangent = contactVelocity - normal * nVector2.Dot(contactVelocity, normal);
		float tangentLength = tangent.Length;

		if (tangentLength > 0.0001f)
		{
			tangent /= tangentLength;
			float rCrossT = r.x * tangent.y - r.y * tangent.x;
			float tangentDenominator = invMass + (rCrossT * rCrossT) * invInertia;

			if (tangentDenominator > Epsilon)
			{
				float jt = -nVector2.Dot(contactVelocity, tangent) / tangentDenominator;
				float mu = storage.GetFriction(index);
				jt = Math.Clamp(jt, -j * mu, j * mu);

				velocity += tangent * (jt * invMass);
				angularVelocity += rCrossT * jt * invInertia;
			}
		}

		storage.velocities[index] = velocity;
		storage.angularVelocities[index] = angularVelocity;
	}
}
