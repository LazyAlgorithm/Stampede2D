using System;
using _2DPhysics.Bodies;
using _2DPhysics.Colliders;
using _2DPhysics.Globals;

namespace _2DPhysics.Collision;

// Narrowphase for the Circle, Box and Capsule primitives. Every pair is
// dispatched in a canonical order (typeA <= typeB, then body index) and the
// result is mirrored back to the caller's order afterwards, so Detect(A, B) and
// Detect(B, A) run exactly the same arithmetic and differ only by swapped body
// handles and a negated normal. The manifold normal always points from bodyB
// toward bodyA.
public static class CollisionDetector
{
	private const float Epsilon = 0.00001f;
	private const float ParallelTolerance = 0.0001f;

	// Feature slots used to build stable contact feature ids.
	private const uint32 FeaturePoint = 0;

	private struct AxisTest
	{
		public bool overlaps;
		public float penetration;
		public nVector2 normal;
	}

	// Orthonormal box frame used by the box-box and box-capsule routines.
	private struct OBB
	{
		public nVector2 center;
		public nVector2 axisX;
		public nVector2 axisY;
		public nVector2 halfExtents;

		public static OBB Create(nVector2 center, float rotation, nVector2 halfExtents)
		{
			float cos = Math.Cos(rotation);
			float sin = Math.Sin(rotation);

			OBB result;
			result.center = center;
			result.axisX = .(cos, sin);
			result.axisY = .(-sin, cos);
			result.halfExtents = halfExtents;
			return result;
		}

		public float ProjectRadius(nVector2 direction)
		{
			return Math.Abs(nVector2.Dot(direction, axisX)) * halfExtents.x
				+ Math.Abs(nVector2.Dot(direction, axisY)) * halfExtents.y;
		}

		public nVector2 ToLocal(nVector2 world)
		{
			nVector2 delta = world - center;
			return .(nVector2.Dot(delta, axisX), nVector2.Dot(delta, axisY));
		}

		public nVector2 ToWorld(nVector2 local)
		{
			return center + axisX * local.x + axisY * local.y;
		}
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

		// Canonical dispatch: order by type first, then by body index so equal
		// types are not sensitive to the caller's argument order.
		BodyId canonicalA = bodyA;
		BodyId canonicalB = bodyB;
		bool swapped = false;
		if (typeA > typeB || (typeA == typeB && indexA > indexB))
		{
			int previousIndex = indexA;
			indexA = indexB;
			indexB = previousIndex;

			ColliderType previousType = typeA;
			typeA = typeB;
			typeB = previousType;

			BodyId previousBody = canonicalA;
			canonicalA = canonicalB;
			canonicalB = previousBody;

			swapped = true;
		}

		uint64 pairKey = ContactManifold.ComputePairKey(bodyA, bodyB);
		bool hit = false;

		switch (typeA)
		{
		case .Circle:
			switch (typeB)
			{
			case .Circle:
				hit = CircleVsCircle(storage, indexA, indexB, out manifold);
			case .Box:
				hit = CircleVsBox(storage, indexA, indexB, out manifold);
			case .Capsule:
				hit = CircleVsCapsule(storage, indexA, indexB, out manifold);
			default:
				hit = false;
			}
		case .Box:
			switch (typeB)
			{
			case .Box:
				hit = BoxVsBox(storage, indexA, indexB, out manifold);
			case .Capsule:
				hit = BoxVsCapsule(storage, indexA, indexB, out manifold);
			default:
				hit = false;
			}
		case .Capsule:
			if (typeB == .Capsule)
				hit = CapsuleVsCapsule(storage, indexA, indexB, out manifold);
			else
				hit = false;
		default:
			hit = false;
		}

		if (!hit || manifold.pointCount == 0)
		{
			manifold = .();
			return false;
		}

		manifold.bodyA = canonicalA;
		manifold.bodyB = canonicalB;
		manifold.typeA = typeA;
		manifold.typeB = typeB;
		manifold.pairKey = pairKey;
		// Sensor state is attached to shapes in P3b; until then every contact is solid.
		manifold.isSensor = false;
		manifold.color = (uint32)(PhysicsMath.MixBits(pairKey) >> 32);

		if (swapped)
			manifold.SwapBodies();

		return true;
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

		if (dist > Epsilon)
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

		// Midpoint of the two overlapping surfaces.
		nVector2 contact = centerB + normal * (circleB.radius - penetration * 0.5f);

		manifold.normal = normal;
		manifold.AddPoint(contact, penetration, FeaturePoint);
		return true;
	}

	private static bool CircleVsBox(BodyStorage storage, int circleIndex, int boxIndex, out ContactManifold manifold)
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

		if (dist > Epsilon)
		{
			localNormal = localDiff / dist;
			penetration = circle.radius - dist;
		}
		else
		{
			// Circle center is inside the shape: push out through the nearest face.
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

		nVector2 contact = circleCenter - worldNormal * circle.radius;

		manifold.normal = worldNormal; // shape -> circle, which is bodyB -> bodyA
		manifold.AddPoint(contact, penetration, FeaturePoint);
		return true;
	}

	private static bool CircleVsCapsule(BodyStorage storage, int circleIndex, int capsuleIndex, out ContactManifold manifold)
	{
		manifold = .();

		CircleShape circle;
		if (!storage.TryGetPrimaryCircle(circleIndex, out circle))
			return false;

		CapsuleShape capsule;
		if (!storage.TryGetPrimaryCapsule(capsuleIndex, out capsule))
			return false;

		nVector2 circleCenter = circle.GetCenter(storage.positions[circleIndex], storage.rotations[circleIndex]);
		nVector2 p1, p2;
		GetCapsuleEndpoints(storage, capsuleIndex, capsule, out p1, out p2);

		nVector2 closest = ClosestPointOnSegment(circleCenter, p1, p2);
		nVector2 delta = circleCenter - closest;

		float radiusSum = circle.radius + capsule.radius;
		float distSq = delta.LengthSquared;
		if (distSq >= radiusSum * radiusSum)
			return false;

		float dist = Math.Sqrt(distSq);
		nVector2 normal;
		float penetration;

		if (dist > Epsilon)
		{
			normal = delta / dist;
			penetration = radiusSum - dist;
		}
		else
		{
			nVector2 capsuleCenter = (p1 + p2) * 0.5f;
			nVector2 fallback = circleCenter - capsuleCenter;
			if (fallback.LengthSquared > Epsilon * Epsilon)
				normal = fallback.Normalized;
			else
			{
				nVector2 direction = p2 - p1;
				if (direction.LengthSquared > Epsilon * Epsilon)
					normal = direction.Normalized.Perp;
				else
					normal = .(0.0f, 1.0f);
			}
			penetration = radiusSum - dist;
		}

		// Midpoint of the two overlapping surfaces.
		nVector2 contact = closest + normal * (capsule.radius - penetration * 0.5f);

		manifold.normal = normal;
		manifold.AddPoint(contact, penetration, FeaturePoint);
		return true;
	}

	private static bool BoxVsBox(BodyStorage storage, int indexA, int indexB, out ContactManifold manifold)
	{
		manifold = .();

		BoxShape shapeA;
		if (!storage.TryGetPrimaryBox(indexA, out shapeA))
			return false;

		BoxShape shapeB;
		if (!storage.TryGetPrimaryBox(indexB, out shapeB))
			return false;

		float rotationA = storage.rotations[indexA];
		float rotationB = storage.rotations[indexB];

		OBB obbA = OBB.Create(shapeA.GetCenter(storage.positions[indexA], rotationA), rotationA, shapeA.halfExtents);
		OBB obbB = OBB.Create(shapeB.GetCenter(storage.positions[indexB], rotationB), rotationB, shapeB.halfExtents);

		nVector2 centerDelta = obbA.center - obbB.center; // shapeB -> shapeA

		float bestPenetration = float.MaxValue;
		nVector2 bestNormal = .Zero;
		int bestSource = 0;

		AxisTest test = TestBoxAxis(obbA, obbB, obbA.axisX, centerDelta);
		if (!test.overlaps)
			return false;
		bestPenetration = test.penetration;
		bestNormal = test.normal;
		bestSource = 0;

		test = TestBoxAxis(obbA, obbB, obbA.axisY, centerDelta);
		if (!test.overlaps)
			return false;
		if (test.penetration < bestPenetration)
		{
			bestPenetration = test.penetration;
			bestNormal = test.normal;
			bestSource = 1;
		}

		test = TestBoxAxis(obbA, obbB, obbB.axisX, centerDelta);
		if (!test.overlaps)
			return false;
		if (test.penetration < bestPenetration)
		{
			bestPenetration = test.penetration;
			bestNormal = test.normal;
			bestSource = 2;
		}

		test = TestBoxAxis(obbA, obbB, obbB.axisY, centerDelta);
		if (!test.overlaps)
			return false;
		if (test.penetration < bestPenetration)
		{
			bestPenetration = test.penetration;
			bestNormal = test.normal;
			bestSource = 3;
		}

		// Reference face belongs to the shape that won the minimum-penetration
		// axis. Its outward normal points from the reference shape toward the
		// incident shape.
		OBB reference;
		OBB incident;
		nVector2 referenceOutward;
		if (bestSource < 2)
		{
			reference = obbA;
			incident = obbB;
			referenceOutward = -bestNormal; // shapeA face toward shapeB
		}
		else
		{
			reference = obbB;
			incident = obbA;
			referenceOutward = bestNormal; // shapeB face toward shapeA
		}

		nVector2 referenceFaceCenter = reference.center + referenceOutward * reference.ProjectRadius(referenceOutward);
		nVector2 referenceTangent = referenceOutward.Perp;
		float referenceHalfWidth = reference.ProjectRadius(referenceTangent);
		float referenceCoordinate = nVector2.Dot(referenceFaceCenter, referenceTangent);

		// Incident face: the face of the incident shape whose outward normal is
		// most opposed to the reference face normal.
		nVector2 incidentDirection = -referenceOutward;
		float dotX = nVector2.Dot(incident.axisX, incidentDirection);
		float dotY = nVector2.Dot(incident.axisY, incidentDirection);

		nVector2 incidentOutward;
		nVector2 incidentTangent;
		float incidentHalfWidth;
		int incidentSource;
		if (Math.Abs(dotX) >= Math.Abs(dotY))
		{
			incidentOutward = dotX >= 0.0f ? incident.axisX : -incident.axisX;
			incidentTangent = incident.axisY;
			incidentHalfWidth = incident.halfExtents.y;
			incidentSource = dotX >= 0.0f ? 0 : 1;
		}
		else
		{
			incidentOutward = dotY >= 0.0f ? incident.axisY : -incident.axisY;
			incidentTangent = incident.axisX;
			incidentHalfWidth = incident.halfExtents.x;
			incidentSource = dotY >= 0.0f ? 2 : 3;
		}

		nVector2 incidentFaceCenter = incident.center + incidentOutward * incident.ProjectRadius(incidentOutward);
		nVector2 incidentStart = incidentFaceCenter - incidentTangent * incidentHalfWidth;
		nVector2 incidentEnd = incidentFaceCenter + incidentTangent * incidentHalfWidth;

		// Sutherland-Hodgman clipping of the incident edge against the two side
		// planes of the reference face keeps both endpoints for a face contact.
		nVector2 clippedStart, clippedEnd;
		int clippedCount = ClipSegmentToSlab(
			incidentStart, incidentEnd, referenceTangent,
			referenceCoordinate - referenceHalfWidth, referenceCoordinate + referenceHalfWidth,
			out clippedStart, out clippedEnd);

		for (int i = 0; i < clippedCount; i++)
		{
			nVector2 point = i == 0 ? clippedStart : clippedEnd;
			float separation = nVector2.Dot(point - referenceFaceCenter, referenceOutward);
			if (separation > 0.0f)
				continue;

			uint32 featureId = MakeFeatureId(bestSource, incidentSource, i);
			manifold.AddPoint(point, -separation, featureId);
		}

		if (manifold.pointCount == 0)
			return false;

		OrderPointsAlongTangent(ref manifold, referenceTangent);

		manifold.normal = bestNormal;
		return true;
	}

	private static bool BoxVsCapsule(BodyStorage storage, int boxIndex, int capsuleIndex, out ContactManifold manifold)
	{
		manifold = .();

		BoxShape boxShape;
		if (!storage.TryGetPrimaryBox(boxIndex, out boxShape))
			return false;

		CapsuleShape capsule;
		if (!storage.TryGetPrimaryCapsule(capsuleIndex, out capsule))
			return false;

		float boxRotation = storage.rotations[boxIndex];
		OBB obb = OBB.Create(boxShape.GetCenter(storage.positions[boxIndex], boxRotation), boxRotation, boxShape.halfExtents);

		nVector2 p1, p2;
		GetCapsuleEndpoints(storage, capsuleIndex, capsule, out p1, out p2);

		nVector2 segmentDelta = p2 - p1;
		float segmentLength = segmentDelta.Length;
		nVector2 segmentAxis = segmentLength > Epsilon ? segmentDelta / segmentLength : .Zero;
		nVector2 capsuleCenter = (p1 + p2) * 0.5f;

		// SAT against the two face normals of the shape plus the capsule side
		// normal. The axis is oriented from the shape toward the capsule.
		float bestPenetration = float.MaxValue;
		nVector2 bestOutward = .Zero;
		int bestSource = -1;

		if (!TestCapsuleAxis(obb, capsuleCenter, segmentDelta, capsule.radius, obb.axisX, 0,
			ref bestPenetration, ref bestOutward, ref bestSource))
			return false;

		if (!TestCapsuleAxis(obb, capsuleCenter, segmentDelta, capsule.radius, obb.axisY, 1,
			ref bestPenetration, ref bestOutward, ref bestSource))
			return false;

		if (segmentLength > Epsilon)
		{
			if (!TestCapsuleAxis(obb, capsuleCenter, segmentDelta, capsule.radius, segmentAxis.Perp, 2,
				ref bestPenetration, ref bestOutward, ref bestSource))
				return false;
		}

		// Face contact with the capsule side lying parallel to the nearest face:
		// clip the capsule's side line to the face and emit both endpoints.
		if (bestSource < 2 && segmentLength > Epsilon)
		{
			nVector2 faceTangent = bestOutward.Perp;
			float alignment = Math.Abs(nVector2.Dot(segmentAxis, faceTangent));
			if (alignment > 1.0f - ParallelTolerance)
			{
				nVector2 faceCenter = obb.center + bestOutward * obb.ProjectRadius(bestOutward);
				float faceHalfWidth = obb.ProjectRadius(faceTangent);
				float faceCoordinate = nVector2.Dot(faceCenter, faceTangent);

				// Shift the core segment to the capsule's surface facing the shape.
				nVector2 sideStart = p1 - bestOutward * capsule.radius;
				nVector2 sideEnd = p2 - bestOutward * capsule.radius;

				nVector2 clippedStart, clippedEnd;
				int clippedCount = ClipSegmentToSlab(
					sideStart, sideEnd, faceTangent,
					faceCoordinate - faceHalfWidth, faceCoordinate + faceHalfWidth,
					out clippedStart, out clippedEnd);

				for (int i = 0; i < clippedCount; i++)
				{
					nVector2 point = i == 0 ? clippedStart : clippedEnd;
					float separation = nVector2.Dot(point - faceCenter, bestOutward);
					if (separation > 0.0f)
						continue;

					uint32 featureId = MakeFeatureId(bestSource, 0, i);
					manifold.AddPoint(point, -separation, featureId);
				}

				if (manifold.pointCount > 0)
				{
					OrderPointsAlongTangent(ref manifold, faceTangent);
					manifold.normal = -bestOutward; // capsule -> shape (bodyB -> bodyA)
					return true;
				}
			}
		}

		// Rounded cap or corner contact: use the closest point pair, which is the
		// authoritative distance for the capsule's circular ends.
		nVector2 capsulePoint, boxPoint;
		float distanceSq = ClosestSegmentToOBB(obb, p1, p2, out capsulePoint, out boxPoint);
		float distance = Math.Sqrt(distanceSq);
		if (distance > capsule.radius)
			return false;

		nVector2 direction; // shape -> capsule
		float penetration;
		if (distance > Epsilon)
		{
			direction = (capsulePoint - boxPoint) / distance;
			penetration = capsule.radius - distance;
		}
		else
		{
			direction = bestOutward;
			if (direction.LengthSquared <= Epsilon * Epsilon)
				direction = .(0.0f, 1.0f);
			penetration = bestPenetration;
		}

		nVector2 contact = capsulePoint - direction * capsule.radius;
		manifold.normal = -direction; // capsule -> shape (bodyB -> bodyA)
		manifold.AddPoint(contact, penetration, FeaturePoint);
		return true;
	}

	private static bool CapsuleVsCapsule(BodyStorage storage, int indexA, int indexB, out ContactManifold manifold)
	{
		manifold = .();

		CapsuleShape capsuleA;
		if (!storage.TryGetPrimaryCapsule(indexA, out capsuleA))
			return false;

		CapsuleShape capsuleB;
		if (!storage.TryGetPrimaryCapsule(indexB, out capsuleB))
			return false;

		nVector2 p1A, p2A, p1B, p2B;
		GetCapsuleEndpoints(storage, indexA, capsuleA, out p1A, out p2A);
		GetCapsuleEndpoints(storage, indexB, capsuleB, out p1B, out p2B);

		nVector2 closestA, closestB;
		float distanceSq = ClosestPointsBetweenSegments(p1A, p2A, p1B, p2B, out closestA, out closestB);
		float distance = Math.Sqrt(distanceSq);

		float radiusSum = capsuleA.radius + capsuleB.radius;
		if (distance >= radiusSum)
			return false;

		nVector2 segmentA = p2A - p1A;
		nVector2 segmentB = p2B - p1B;
		float lengthA = segmentA.Length;
		float lengthB = segmentB.Length;

		// Parallel overlap: the two straight sides face each other, so both ends
		// of the shared projection interval become contact points.
		if (lengthA > Epsilon && lengthB > Epsilon)
		{
			nVector2 directionA = segmentA / lengthA;
			nVector2 directionB = segmentB / lengthB;
			if (Math.Abs(nVector2.Cross(directionA, directionB)) < ParallelTolerance)
			{
				nVector2 normal = directionA.Perp;
				nVector2 centerDelta = (p1A + p2A) * 0.5f - (p1B + p2B) * 0.5f;
				if (nVector2.Dot(centerDelta, normal) < 0.0f)
					normal = -normal;

				float perpendicularDistance = nVector2.Dot(centerDelta, normal);
				float penetration = radiusSum - perpendicularDistance;

				float minA = Math.Min(nVector2.Dot(p1A, directionA), nVector2.Dot(p2A, directionA));
				float maxA = Math.Max(nVector2.Dot(p1A, directionA), nVector2.Dot(p2A, directionA));
				float minB = Math.Min(nVector2.Dot(p1B, directionA), nVector2.Dot(p2B, directionA));
				float maxB = Math.Max(nVector2.Dot(p1B, directionA), nVector2.Dot(p2B, directionA));

				float overlapStart = Math.Max(minA, minB);
				float overlapEnd = Math.Min(maxA, maxB);

				if (penetration > 0.0f && overlapEnd > overlapStart + Epsilon)
				{
					nVector2 surfaceOffset = normal * (capsuleB.radius - penetration * 0.5f);
					nVector2 pointStart = ProjectOntoLine(p1B, directionA, overlapStart) + surfaceOffset;
					nVector2 pointEnd = ProjectOntoLine(p1B, directionA, overlapEnd) + surfaceOffset;

					manifold.normal = normal;
					manifold.AddPoint(pointStart, penetration, MakeFeatureId(0, 0, 0));
					manifold.AddPoint(pointEnd, penetration, MakeFeatureId(0, 0, 1));
					return true;
				}
			}
		}

		nVector2 contactNormal;
		float contactPenetration = radiusSum - distance;
		if (distance > Epsilon)
			contactNormal = (closestA - closestB) / distance;
		else
		{
			nVector2 centerDelta = (p1A + p2A) * 0.5f - (p1B + p2B) * 0.5f;
			if (centerDelta.LengthSquared > Epsilon * Epsilon)
				contactNormal = centerDelta.Normalized;
			else if (lengthA > Epsilon)
				contactNormal = segmentA.Perp.Normalized;
			else
				contactNormal = .(0.0f, 1.0f);
		}

		// Midpoint of the two overlapping surfaces.
		nVector2 contact = closestB + contactNormal * (capsuleB.radius - contactPenetration * 0.5f);

		manifold.normal = contactNormal;
		manifold.AddPoint(contact, contactPenetration, FeaturePoint);
		return true;
	}

	private static AxisTest TestBoxAxis(OBB obbA, OBB obbB, nVector2 axis, nVector2 centerDelta)
	{
		AxisTest result = .();

		float radiusA = obbA.ProjectRadius(axis);
		float radiusB = obbB.ProjectRadius(axis);
		float distance = nVector2.Dot(centerDelta, axis);
		float penetration = radiusA + radiusB - Math.Abs(distance);

		if (penetration <= 0.0f)
			return result;

		result.overlaps = true;
		result.penetration = penetration;
		result.normal = distance >= 0.0f ? axis : -axis; // bodyB -> bodyA
		return result;
	}

	private static bool TestCapsuleAxis(
		OBB obb, nVector2 capsuleCenter, nVector2 segmentDelta, float radius,
		nVector2 axis, int source,
		ref float bestPenetration, ref nVector2 bestOutward, ref int bestSource)
	{
		float radiusBox = obb.ProjectRadius(axis);
		float radiusCapsule = Math.Abs(nVector2.Dot(segmentDelta, axis)) * 0.5f + radius;
		float distance = nVector2.Dot(capsuleCenter - obb.center, axis);
		float penetration = radiusBox + radiusCapsule - Math.Abs(distance);

		if (penetration <= 0.0f)
			return false;

		if (penetration < bestPenetration || bestSource < 0)
		{
			bestPenetration = penetration;
			bestOutward = distance >= 0.0f ? axis : -axis; // shape -> capsule
			bestSource = source;
		}

		return true;
	}

	private static void GetCapsuleEndpoints(BodyStorage storage, int index, CapsuleShape capsule, out nVector2 p1, out nVector2 p2)
	{
		nVector2 position = storage.positions[index];
		float rotation = storage.rotations[index];
		p1 = position + capsule.p1.Rotate(rotation);
		p2 = position + capsule.p2.Rotate(rotation);
	}

	private static nVector2 ClosestPointOnSegment(nVector2 point, nVector2 p1, nVector2 p2)
	{
		nVector2 segment = p2 - p1;
		float lengthSq = segment.LengthSquared;
		if (lengthSq <= Epsilon * Epsilon)
			return p1;

		float t = Math.Clamp(nVector2.Dot(point - p1, segment) / lengthSq, 0.0f, 1.0f);
		return p1 + segment * t;
	}

	// Closest point pair between two 2D segments, returning the squared distance.
	// This is the standard parametric solution with all four endpoint clamping
	// cases handled explicitly.
	private static float ClosestPointsBetweenSegments(
		nVector2 p1, nVector2 q1, nVector2 p2, nVector2 q2,
		out nVector2 closest1, out nVector2 closest2)
	{
		nVector2 d1 = q1 - p1;
		nVector2 d2 = q2 - p2;
		nVector2 r = p1 - p2;

		float a = nVector2.Dot(d1, d1);
		float e = nVector2.Dot(d2, d2);
		float f = nVector2.Dot(d2, r);

		float s = 0.0f;
		float t = 0.0f;
		float epsilonSq = Epsilon * Epsilon;

		if (a <= epsilonSq && e <= epsilonSq)
		{
			s = 0.0f;
			t = 0.0f;
		}
		else if (a <= epsilonSq)
		{
			s = 0.0f;
			t = Math.Clamp(f / e, 0.0f, 1.0f);
		}
		else
		{
			float c = nVector2.Dot(d1, r);
			if (e <= epsilonSq)
			{
				t = 0.0f;
				s = Math.Clamp(-c / a, 0.0f, 1.0f);
			}
			else
			{
				float b = nVector2.Dot(d1, d2);
				float denominator = a * e - b * b;

				if (denominator > epsilonSq)
					s = Math.Clamp((b * f - c * e) / denominator, 0.0f, 1.0f);
				else
					s = 0.0f;

				t = (b * s + f) / e;

				if (t < 0.0f)
				{
					t = 0.0f;
					s = Math.Clamp(-c / a, 0.0f, 1.0f);
				}
				else if (t > 1.0f)
				{
					t = 1.0f;
					s = Math.Clamp((b - c) / a, 0.0f, 1.0f);
				}
			}
		}

		closest1 = p1 + d1 * s;
		closest2 = p2 + d2 * t;
		return (closest1 - closest2).LengthSquared;
	}

	// Closest point pair between a segment and an orthonormal box in its local
	// space. The closest features between a segment and an axis-aligned rectangle
	// are covered by testing the four rectangle edges plus the inside cases.
	private static float ClosestSegmentToOBB(OBB obb, nVector2 p1, nVector2 p2, out nVector2 segmentPoint, out nVector2 boxPoint)
	{
		nVector2 localP1 = obb.ToLocal(p1);
		nVector2 localP2 = obb.ToLocal(p2);
		nVector2 halfExtents = obb.halfExtents;

		if (Math.Abs(localP1.x) <= halfExtents.x && Math.Abs(localP1.y) <= halfExtents.y)
		{
			segmentPoint = p1;
			boxPoint = p1;
			return 0.0f;
		}

		if (Math.Abs(localP2.x) <= halfExtents.x && Math.Abs(localP2.y) <= halfExtents.y)
		{
			segmentPoint = p2;
			boxPoint = p2;
			return 0.0f;
		}

		float bestDistanceSq = float.MaxValue;
		nVector2 bestSegment = localP1;
		nVector2 bestBox = localP1;

		for (int edge = 0; edge < 4; edge++)
		{
			nVector2 edgeStart;
			nVector2 edgeEnd;
			switch (edge)
			{
			case 0:
				edgeStart = .(-halfExtents.x, -halfExtents.y);
				edgeEnd = .(halfExtents.x, -halfExtents.y);
			case 1:
				edgeStart = .(halfExtents.x, -halfExtents.y);
				edgeEnd = .(halfExtents.x, halfExtents.y);
			case 2:
				edgeStart = .(halfExtents.x, halfExtents.y);
				edgeEnd = .(-halfExtents.x, halfExtents.y);
			default:
				edgeStart = .(-halfExtents.x, halfExtents.y);
				edgeEnd = .(-halfExtents.x, -halfExtents.y);
			}

			nVector2 edgeClosestSegment, edgeClosestBox;
			float distanceSq = ClosestPointsBetweenSegments(localP1, localP2, edgeStart, edgeEnd, out edgeClosestSegment, out edgeClosestBox);
			if (distanceSq < bestDistanceSq)
			{
				bestDistanceSq = distanceSq;
				bestSegment = edgeClosestSegment;
				bestBox = edgeClosestBox;
			}
		}

		segmentPoint = obb.ToWorld(bestSegment);
		boxPoint = obb.ToWorld(bestBox);
		return bestDistanceSq;
	}

	// Clips a segment to the slab [minCoord, maxCoord] along the tangent axis.
	// Returns 0, 1 or 2 points in the out parameters.
	private static int ClipSegmentToSlab(
		nVector2 p0, nVector2 p1, nVector2 tangent, float minCoord, float maxCoord,
		out nVector2 clipped0, out nVector2 clipped1)
	{
		clipped0 = p0;
		clipped1 = p1;

		float t0 = nVector2.Dot(p0, tangent);
		float t1 = nVector2.Dot(p1, tangent);
		float delta = t1 - t0;

		float startFraction = 0.0f;
		float endFraction = 1.0f;

		if (Math.Abs(delta) <= Epsilon)
		{
			if (t0 < minCoord || t0 > maxCoord)
				return 0;
		}
		else
		{
			float minFraction = (minCoord - t0) / delta;
			float maxFraction = (maxCoord - t0) / delta;

			float enterFraction = Math.Min(minFraction, maxFraction);
			float exitFraction = Math.Max(minFraction, maxFraction);

			startFraction = Math.Max(0.0f, enterFraction);
			endFraction = Math.Min(1.0f, exitFraction);

			if (startFraction > endFraction)
				return 0;
		}

		nVector2 direction = p1 - p0;
		clipped0 = p0 + direction * startFraction;
		clipped1 = p0 + direction * endFraction;

		if (endFraction - startFraction <= Epsilon)
			return 1;

		return 2;
	}

	private static void OrderPointsAlongTangent(ref ContactManifold manifold, nVector2 tangent)
	{
		if (manifold.pointCount != 2)
			return;

		float coordinate0 = nVector2.Dot(manifold.points[0].position, tangent);
		float coordinate1 = nVector2.Dot(manifold.points[1].position, tangent);
		if (coordinate0 <= coordinate1)
			return;

		ContactPoint swap = manifold.points[0];
		manifold.points[0] = manifold.points[1];
		manifold.points[1] = swap;
	}

	private static uint32 MakeFeatureId(int referenceSource, int incidentSource, int pointIndex)
	{
		return ((uint32)referenceSource << 8) | ((uint32)incidentSource << 4) | (uint32)pointIndex;
	}

	private static nVector2 ProjectOntoLine(nVector2 linePoint, nVector2 direction, float coordinate)
	{
		return linePoint + direction * (coordinate - nVector2.Dot(linePoint, direction));
	}
}
