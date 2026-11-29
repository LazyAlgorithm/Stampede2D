using System;
using _2DPhysics.Bodies;
using _2DPhysics.Colliders;

namespace _2DPhysics.Collision;

public static class CollisionDetector
{
	private struct AxisTest
	{
		public bool overlaps;
		public float penetration;
		public nVector2 normal;
	}

	public static bool Detect(BodyStorage storage, BodyId bodyA, BodyId bodyB, out ContactManifold manifold)
	{
		manifold = .();

		int indexA;
		if (!storage.TryGetIndex(bodyA, out indexA))
			return false;

		int indexB;
		if (!storage.TryGetIndex(bodyB, out indexB))
			return false;

		ColliderType typeA = storage.colliderTypes[indexA];
		ColliderType typeB = storage.colliderTypes[indexB];

		if (typeA == .None || typeB == .None)
			return false;

		if (typeA == .Circle && typeB == .Circle)
			return CircleVsCircle(storage, indexA, indexB, out manifold);

		if (typeA == .Circle && typeB == .Box)
			return CircleVsBox(storage, bodyA, bodyB, indexA, indexB, out manifold);

		if (typeA == .Box && typeB == .Circle)
		{
			bool hit = CircleVsBox(storage, bodyB, bodyA, indexB, indexA, out manifold);
			if (hit)
			{
				// CircleVsBox reports its circle first; swap back so normal still points B -> A.
				BodyId previousA = manifold.bodyA;
				manifold.bodyA = manifold.bodyB;
				manifold.bodyB = previousA;
				manifold.normal = -manifold.normal;
			}
			return hit;
		}

		return BoxVsBox(storage, bodyA, bodyB, indexA, indexB, out manifold);
	}

	private static bool CircleVsCircle(BodyStorage storage, int indexA, int indexB, out ContactManifold manifold)
	{
		manifold = .();

		CircleShape circleA;
		if (!storage.TryGetPrimaryCircle(indexA, out circleA))
			return false;

		CircleShape circleB;
		if (!storage.TryGetPrimaryCircle(indexB, out circleB))
			return false;

		nVector2 centerA = circleA.GetCenter(storage.positions[indexA], storage.rotations[indexA]);
		nVector2 centerB = circleB.GetCenter(storage.positions[indexB], storage.rotations[indexB]);
		nVector2 delta = centerA - centerB;

		float radiusSum = circleA.radius + circleB.radius;
		float distSq = delta.LengthSquared;
		if (distSq >= radiusSum * radiusSum)
			return false;

		float dist = Math.Sqrt(distSq);
		nVector2 normal;
		float penetration;

		if (dist > 0.0001f)
		{
			normal = delta / dist;
			penetration = radiusSum - dist;
		}
		else
		{
			// Identical centers: pick a stable fallback direction.
			normal = .(0.0f, 1.0f);
			penetration = radiusSum;
		}

		manifold.bodyA = storage.GetId(indexA);
		manifold.bodyB = storage.GetId(indexB);
		manifold.normal = normal;
		manifold.penetration = penetration;
		manifold.contactPoint = centerB + normal * circleB.radius;
		return true;
	}

	private static bool CircleVsBox(BodyStorage storage, BodyId circleId, BodyId boxId, int circleIndex, int boxIndex, out ContactManifold manifold)
	{
		manifold = .();

		CircleShape circle;
		if (!storage.TryGetPrimaryCircle(circleIndex, out circle))
			return false;

		BoxShape boxShape;
		if (!storage.TryGetPrimaryBox(boxIndex, out boxShape))
			return false;

		float boxRotation = storage.rotations[boxIndex];

		float cos = Math.Cos(boxRotation);
		float sin = Math.Sin(boxRotation);

		nVector2 circleCenter = circle.GetCenter(storage.positions[circleIndex], storage.rotations[circleIndex]);
		nVector2 boxCenter = boxShape.GetCenter(storage.positions[boxIndex], boxRotation);

		nVector2 worldDelta = circleCenter - boxCenter;
		nVector2 localDelta = .(
			worldDelta.x * cos + worldDelta.y * sin,
			-worldDelta.x * sin + worldDelta.y * cos
		);

		nVector2 localClosest = .(
			Math.Clamp(localDelta.x, -boxShape.halfExtents.x, boxShape.halfExtents.x),
			Math.Clamp(localDelta.y, -boxShape.halfExtents.y, boxShape.halfExtents.y)
		);

		nVector2 localDiff = localDelta - localClosest;
		float distSq = localDiff.LengthSquared;
		if (distSq >= circle.radius * circle.radius)
			return false;

		float dist = Math.Sqrt(distSq);
		nVector2 localNormal;
		float penetration;

		if (dist > 0.0001f)
		{
			localNormal = localDiff / dist;
			penetration = circle.radius - dist;
		}
		else
		{
			// Circle center is inside the box: push out through the nearest face.
			float overlapX = boxShape.halfExtents.x - Math.Abs(localDelta.x);
			float overlapY = boxShape.halfExtents.y - Math.Abs(localDelta.y);

			if (overlapX < overlapY)
			{
				localNormal = .(localDelta.x >= 0.0f ? 1.0f : -1.0f, 0.0f);
				penetration = overlapX + circle.radius;
			}
			else
			{
				localNormal = .(0.0f, localDelta.y >= 0.0f ? 1.0f : -1.0f);
				penetration = overlapY + circle.radius;
			}
		}

		nVector2 worldNormal = .(
			localNormal.x * cos - localNormal.y * sin,
			localNormal.x * sin + localNormal.y * cos
		);

		manifold.bodyA = circleId;
		manifold.bodyB = boxId;
		manifold.normal = worldNormal; // Box -> circle
		manifold.penetration = penetration;
		manifold.contactPoint = circleCenter - worldNormal * circle.radius;
		return true;
	}

	private static bool BoxVsBox(BodyStorage storage, BodyId bodyA, BodyId bodyB, int indexA, int indexB, out ContactManifold manifold)
	{
		manifold = .();

		BoxShape boxA;
		if (!storage.TryGetPrimaryBox(indexA, out boxA))
			return false;

		BoxShape boxB;
		if (!storage.TryGetPrimaryBox(indexB, out boxB))
			return false;

		float rotationA = storage.rotations[indexA];
		float rotationB = storage.rotations[indexB];

		float cosA = Math.Cos(rotationA);
		float sinA = Math.Sin(rotationA);
		float cosB = Math.Cos(rotationB);
		float sinB = Math.Sin(rotationB);

		nVector2 axisXA = .(cosA, sinA);
		nVector2 axisYA = .(-sinA, cosA);
		nVector2 axisXB = .(cosB, sinB);
		nVector2 axisYB = .(-sinB, cosB);

		nVector2 centerA = boxA.GetCenter(storage.positions[indexA], rotationA);
		nVector2 centerB = boxB.GetCenter(storage.positions[indexB], rotationB);
		nVector2 centerDelta = centerA - centerB;

		float bestPenetration = float.MaxValue;
		nVector2 bestNormal = .Zero;
		int bestSource = 0;

		AxisTest test = TestAxis(axisXA, centerDelta, axisXA, axisYA, boxA.halfExtents, axisXB, axisYB, boxB.halfExtents);
		if (!test.overlaps)
			return false;
		bestPenetration = test.penetration;
		bestNormal = test.normal;
		bestSource = 0;

		test = TestAxis(axisYA, centerDelta, axisXA, axisYA, boxA.halfExtents, axisXB, axisYB, boxB.halfExtents);
		if (!test.overlaps)
			return false;
		if (test.penetration < bestPenetration)
		{
			bestPenetration = test.penetration;
			bestNormal = test.normal;
			bestSource = 1;
		}

		test = TestAxis(axisXB, centerDelta, axisXA, axisYA, boxA.halfExtents, axisXB, axisYB, boxB.halfExtents);
		if (!test.overlaps)
			return false;
		if (test.penetration < bestPenetration)
		{
			bestPenetration = test.penetration;
			bestNormal = test.normal;
			bestSource = 2;
		}

		test = TestAxis(axisYB, centerDelta, axisXA, axisYA, boxA.halfExtents, axisXB, axisYB, boxB.halfExtents);
		if (!test.overlaps)
			return false;
		if (test.penetration < bestPenetration)
		{
			bestPenetration = test.penetration;
			bestNormal = test.normal;
			bestSource = 3;
		}

		// Contact point from clipping the incident edge against the reference face.
		// This keeps face contacts centered while off-center corners still produce torque.
		nVector2 tangent = .(-bestNormal.y, bestNormal.x);
		nVector2 referenceFaceCenter;
		nVector2 incidentFaceCenter;
		float referenceHalfWidth;
		float incidentHalfWidth;

		if (bestSource < 2)
		{
			// A's face is the reference, B's face is the incident edge.
			referenceFaceCenter = centerA - bestNormal * GetProjectedRadius(axisXA, axisYA, boxA.halfExtents, bestNormal);
			referenceHalfWidth = GetProjectedRadius(axisXA, axisYA, boxA.halfExtents, tangent);
			incidentFaceCenter = centerB + bestNormal * GetProjectedRadius(axisXB, axisYB, boxB.halfExtents, bestNormal);
			incidentHalfWidth = GetProjectedRadius(axisXB, axisYB, boxB.halfExtents, tangent);
		}
		else
		{
			// B's face is the reference, A's face is the incident edge.
			referenceFaceCenter = centerB + bestNormal * GetProjectedRadius(axisXB, axisYB, boxB.halfExtents, bestNormal);
			referenceHalfWidth = GetProjectedRadius(axisXB, axisYB, boxB.halfExtents, tangent);
			incidentFaceCenter = centerA - bestNormal * GetProjectedRadius(axisXA, axisYA, boxA.halfExtents, bestNormal);
			incidentHalfWidth = GetProjectedRadius(axisXA, axisYA, boxA.halfExtents, tangent);
		}

		nVector2 incidentStart = incidentFaceCenter - tangent * incidentHalfWidth;
		nVector2 incidentEnd = incidentFaceCenter + tangent * incidentHalfWidth;

		float referenceCoordinate = nVector2.Dot(referenceFaceCenter, tangent);
		float faceMin = referenceCoordinate - referenceHalfWidth;
		float faceMax = referenceCoordinate + referenceHalfWidth;

		float startCoordinate = Math.Clamp(nVector2.Dot(incidentStart, tangent), faceMin, faceMax);
		float endCoordinate = Math.Clamp(nVector2.Dot(incidentEnd, tangent), faceMin, faceMax);

		nVector2 clippedStart = referenceFaceCenter + tangent * (startCoordinate - referenceCoordinate);
		nVector2 clippedEnd = referenceFaceCenter + tangent * (endCoordinate - referenceCoordinate);
		nVector2 contactPoint = (clippedStart + clippedEnd) * 0.5f;

		manifold.bodyA = bodyA;
		manifold.bodyB = bodyB;
		manifold.normal = bestNormal;
		manifold.penetration = bestPenetration;
		manifold.contactPoint = contactPoint;
		return true;
	}

	private static AxisTest TestAxis(
		nVector2 axis, nVector2 centerDelta,
		nVector2 axisXA, nVector2 axisYA, nVector2 halfExtentsA,
		nVector2 axisXB, nVector2 axisYB, nVector2 halfExtentsB)
	{
		AxisTest result = .();

		float radiusA = GetProjectedRadius(axisXA, axisYA, halfExtentsA, axis);
		float radiusB = GetProjectedRadius(axisXB, axisYB, halfExtentsB, axis);
		float distance = nVector2.Dot(centerDelta, axis);
		float penetration = radiusA + radiusB - Math.Abs(distance);

		if (penetration <= 0.0f)
			return result;

		result.overlaps = true;
		result.penetration = penetration;
		result.normal = distance >= 0.0f ? axis : -axis;
		return result;
	}

	private static float GetProjectedRadius(nVector2 axisX, nVector2 axisY, nVector2 halfExtents, nVector2 axis)
	{
		return Math.Abs(nVector2.Dot(axis, axisX)) * halfExtents.x
			+ Math.Abs(nVector2.Dot(axis, axisY)) * halfExtents.y;
	}
}
