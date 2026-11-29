using System;
using System.Collections;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Globals;

namespace Stampede2D.Collision;

// Narrowphase for every solid collider primitive. Every pair is dispatched in a
// canonical order (typeA <= typeB, then body index) and the result is mirrored
// back to the caller's order afterwards, so Detect(A, B) and Detect(B, A) run
// exactly the same arithmetic and differ only by swapped body handles and a
// negated normal. The manifold normal always points from bodyB toward bodyA.
//
// Chain bodies are decomposed into AABB-filtered segment sub-manifolds, each
// stamped with a deterministic (shapeIndex, segmentIndex) subKey and using the
// adjacent chain vertices as ghost neighbours so contact normals never snag on
// an internal seam.
public static class CollisionDetector
{
	private const float Epsilon = 0.00001f;
	private const float ParallelTolerance = 0.0001f;

	// Capsules need a wider parallelism margin than exact geometry. Two capsule
	// sides that are within a couple of degrees are a line contact in practice,
	// and emitting both endpoints stops them rocking forever between the 2-point
	// parallel branch and the 1-point closest-feature branch (which otherwise
	// keeps settled capsule piles permanently above the sleep tolerance).
	private const float CapsuleSideTolerance = 0.05f;
	private const float CapsuleFaceTolerance = 0.05f;
	private const float NormalTieTolerance = 0.00001f;
	private const float GhostTolerance = 0.0001f;

	// Feature slots used to build stable contact feature ids.
	private const uint32 FeaturePoint = 0;

	// Canonical pair after the type/body-index ordering swap. The dispatch
	// routines always work on (indexA, typeA) <= (indexB, typeB) and the saved
	// caller order is restored on the finished manifold.
	private struct CanonicalPair
	{
		public BodyId canonicalA;
		public BodyId canonicalB;
		public int indexA;
		public int indexB;
		public ColliderType typeA;
		public ColliderType typeB;
		public bool swapped;
		public uint64 pairKey;
	}

	// Convex polygon in world space, used by the polygon SAT and by the segment
	// routines (a box is converted to the same representation).
	private struct WorldPolygon
	{
		public int count;
		public nVector2 center;
		public nVector2[PolygonShape.MaxVertices] vertices;
		public nVector2[PolygonShape.MaxVertices] normals;

		public static WorldPolygon FromPolygon(PolygonShape shape, nVector2 bodyPosition, float rotation)
		{
			WorldPolygon result = .();
			if (!shape.IsValid())
				return result;

			result.count = shape.count;
			nVector2 sum = .Zero;
			for (int i = 0; i < shape.count; i++)
			{
				nVector2 world = bodyPosition + shape.vertices[i].Rotate(rotation);
				result.vertices[i] = world;
				result.normals[i] = shape.normals[i].Rotate(rotation);
				sum += world;
			}
			result.center = sum / (float)shape.count;
			return result;
		}

		public static WorldPolygon FromOrientedBox(nVector2 center, float rotation, nVector2 halfExtents)
		{
			WorldPolygon result = .();
			result.count = 4;

			float cos = Math.Cos(rotation);
			float sin = Math.Sin(rotation);
			nVector2 axisX = .(cos, sin);
			nVector2 axisY = .(-sin, cos);
			nVector2 extentX = axisX * halfExtents.x;
			nVector2 extentY = axisY * halfExtents.y;

			result.vertices[0] = center - extentX - extentY;
			result.vertices[1] = center + extentX - extentY;
			result.vertices[2] = center + extentX + extentY;
			result.vertices[3] = center - extentX + extentY;
			result.center = center;

			for (int i = 0; i < 4; i++)
			{
				nVector2 edge = result.vertices[(i + 1) % 4] - result.vertices[i];
				result.normals[i] = .(edge.y, -edge.x).Normalized;
			}
			return result;
		}

		public float ProjectRadius(nVector2 axis)
		{
			float result = -float.MaxValue;
			for (int i = 0; i < count; i++)
			{
				float projection = nVector2.Dot(vertices[i] - center, axis);
				if (projection > result)
					result = projection;
			}
			return result;
		}
	}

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

		CanonicalPair pair;
		if (!Canonicalize(storage, bodyA, bodyB, out pair))
			return false;

		// Canonical ordering makes Chain (the largest type) body B, so a chain
		// pair always decomposes on the B side.
		if (pair.typeB == .Chain)
		{
			ContactManifold best;
			if (!DetectChain(storage, pair, null, out best))
				return false;
			manifold = best;
			return true;
		}

		if (pair.typeA == .Chain || !DispatchSingle(storage, pair, out manifold))
			return false;

		FinalizeManifold(storage, pair, ref manifold, 0);
		return true;
	}

	// Appends one manifold per colliding sub-shape: chains can emit several (one
	// per AABB-overlapping segment), every other pair emits at most one. The
	// caller owns the list and may reuse it across calls; this routine only
	// appends and never allocates it.
	public static int DetectAll(BodyStorage storage, BodyId bodyA, BodyId bodyB, List<ContactManifold> manifolds)
	{
		CanonicalPair pair;
		if (!Canonicalize(storage, bodyA, bodyB, out pair))
			return 0;

		int startCount = manifolds.Count;

		if (pair.typeB == .Chain)
		{
			ContactManifold best;
			DetectChain(storage, pair, manifolds, out best);
			return manifolds.Count - startCount;
		}

		if (pair.typeA == .Chain)
			return 0;

		ContactManifold manifold;
		if (!DispatchSingle(storage, pair, out manifold))
			return 0;

		FinalizeManifold(storage, pair, ref manifold, 0);
		manifolds.Add(manifold);
		return 1;
	}

	// Orders the pair by type first, then by body index so equal types are not
	// sensitive to the caller's argument order. The caller order is kept so the
	// finished manifold can be mirrored back.
	private static bool Canonicalize(BodyStorage storage, BodyId bodyA, BodyId bodyB, out CanonicalPair pair)
	{
		pair = .();

		if (!storage.TryGetIndex(bodyA, out pair.indexA))
			return false;
		if (!storage.TryGetIndex(bodyB, out pair.indexB))
			return false;

		pair.typeA = storage.colliderTypes[pair.indexA];
		pair.typeB = storage.colliderTypes[pair.indexB];
		if (pair.typeA == .None || pair.typeB == .None)
			return false;

		pair.canonicalA = bodyA;
		pair.canonicalB = bodyB;
		pair.pairKey = ContactManifold.ComputePairKey(bodyA, bodyB);

		if (pair.typeA > pair.typeB || (pair.typeA == pair.typeB && pair.indexA > pair.indexB))
		{
			int previousIndex = pair.indexA;
			pair.indexA = pair.indexB;
			pair.indexB = previousIndex;

			ColliderType previousType = pair.typeA;
			pair.typeA = pair.typeB;
			pair.typeB = previousType;

			BodyId previousBody = pair.canonicalA;
			pair.canonicalA = pair.canonicalB;
			pair.canonicalB = previousBody;

			pair.swapped = true;
		}

		return true;
	}

	private static bool DispatchSingle(BodyStorage storage, CanonicalPair pair, out ContactManifold manifold)
	{
		manifold = .();

		switch (pair.typeA)
		{
		case .Circle:
			switch (pair.typeB)
			{
			case .Circle:
				return CircleVsCircle(storage, pair.indexA, pair.indexB, out manifold);
			case .Box:
				return CircleVsBox(storage, pair.indexA, pair.indexB, out manifold);
			case .Capsule:
				return CircleVsCapsule(storage, pair.indexA, pair.indexB, out manifold);
			case .Polygon:
				return CircleVsPolygon(storage, pair.indexA, pair.indexB, out manifold);
			case .Segment:
				return CircleVsSegment(storage, pair.indexA, GetWorldSegment(storage, pair.indexB), out manifold);
			default:
				return false;
			}
		case .Box:
			switch (pair.typeB)
			{
			case .Box:
				return BoxVsBox(storage, pair.indexA, pair.indexB, out manifold);
			case .Capsule:
				return BoxVsCapsule(storage, pair.indexA, pair.indexB, out manifold);
			case .Polygon:
				return BoxVsPolygon(storage, pair.indexA, pair.indexB, out manifold);
			case .Segment:
				return BoxVsSegment(storage, pair.indexA, GetWorldSegment(storage, pair.indexB), out manifold);
			default:
				return false;
			}
		case .Capsule:
			switch (pair.typeB)
			{
			case .Capsule:
				return CapsuleVsCapsule(storage, pair.indexA, pair.indexB, out manifold);
			case .Polygon:
				return CapsuleVsPolygon(storage, pair.indexA, pair.indexB, out manifold);
			case .Segment:
				return CapsuleVsSegment(storage, pair.indexA, GetWorldSegment(storage, pair.indexB), out manifold);
			default:
				return false;
			}
		case .Polygon:
			switch (pair.typeB)
			{
			case .Polygon:
				return PolygonVsPolygon(storage, pair.indexA, pair.indexB, out manifold);
			case .Segment:
				return PolygonVsSegment(storage, pair.indexA, GetWorldSegment(storage, pair.indexB), out manifold);
			default:
				return false;
			}
		default:
			// Segment vs Segment is massless static terrain and emits no contacts.
			return false;
		}
	}

	// Walks the chain's segments in ascending index order and dispatches each
	// AABB-overlapping one against the other body. When `manifolds` is non-null
	// every hit is appended; `best` always receives the deepest sub-manifold
	// (ties keep the lowest segment index) for the single-manifold query.
	private static bool DetectChain(BodyStorage storage, CanonicalPair pair, List<ContactManifold> manifolds, out ContactManifold best)
	{
		best = .();

		int chainIndex = pair.indexB;
		int chainShapeIndex = storage.shapes.GetFirstShapeIndex(chainIndex);

		ChainShape chain;
		if (!storage.shapes.TryGetChainAt(chainShapeIndex, out chain))
			return false;

		nVector2 bodyPosition = storage.positions[chainIndex];
		float bodyRotation = storage.rotations[chainIndex];
		AABB otherAABB = storage.ComputeAABB(pair.indexA).Expanded(PhysicsSettings.LinearSlop);

		bool found = false;
		float bestPenetration = -1.0f;
		int segmentCount = chain.SegmentCount;

		for (int segmentIndex = 0; segmentIndex < segmentCount; segmentIndex++)
		{
			SegmentShape segment = BuildChainSegment(chain, segmentIndex, bodyPosition, bodyRotation);

			AABB segmentAABB = .(nVector2.Min(segment.p1, segment.p2), nVector2.Max(segment.p1, segment.p2));
			if (!segmentAABB.Overlaps(otherAABB))
				continue;

			ContactManifold manifold;
			if (!DispatchSegmentPair(storage, pair.indexA, pair.typeA, segment, out manifold))
				continue;

			FinalizeManifold(storage, pair, ref manifold, ContactManifold.ComputeSubKey(chainShapeIndex, segmentIndex));

			if (manifolds != null)
				manifolds.Add(manifold);

			float penetration = manifold.MaxPenetration;
			if (!found || penetration > bestPenetration)
			{
				best = manifold;
				bestPenetration = penetration;
				found = true;
			}
		}

		return found;
	}

	private static bool DispatchSegmentPair(BodyStorage storage, int otherIndex, ColliderType otherType, SegmentShape segment, out ContactManifold manifold)
	{
		manifold = .();
		switch (otherType)
		{
		case .Circle:
			return CircleVsSegment(storage, otherIndex, segment, out manifold);
		case .Box:
			return BoxVsSegment(storage, otherIndex, segment, out manifold);
		case .Capsule:
			return CapsuleVsSegment(storage, otherIndex, segment, out manifold);
		case .Polygon:
			return PolygonVsSegment(storage, otherIndex, segment, out manifold);
		default:
			return false;
		}
	}

	private static void FinalizeManifold(BodyStorage storage, CanonicalPair pair, ref ContactManifold manifold, uint64 subKey)
	{
		manifold.bodyA = pair.canonicalA;
		manifold.bodyB = pair.canonicalB;
		manifold.typeA = pair.typeA;
		manifold.typeB = pair.typeB;
		manifold.pairKey = pair.pairKey;
		manifold.subKey = subKey;
		// A pair is a sensor pair when either body's primary shape is a sensor;
		// the solver and wake-on-touch both skip it, only the event buffer sees it.
		manifold.isSensor = storage.shapes.IsFirstShapeSensor(pair.indexA) || storage.shapes.IsFirstShapeSensor(pair.indexB);
		manifold.color = (uint32)(PhysicsMath.MixBits(pair.pairKey) >> 32);

		if (pair.swapped)
			manifold.SwapBodies();
	}

	// Builds a world-space segment for one chain edge with its adjacent chain
	// vertices as ghost neighbours (wrapping for loop chains, absent at the open
	// ends).
	private static SegmentShape BuildChainSegment(ChainShape chain, int segmentIndex, nVector2 bodyPosition, float bodyRotation)
	{
		int vertexCount = chain.count;
		int startIndex = segmentIndex;
		int endIndex = (segmentIndex + 1) % vertexCount;

		SegmentShape segment = .();
		segment.p1 = bodyPosition + chain.GetVertex(startIndex).Rotate(bodyRotation);
		segment.p2 = bodyPosition + chain.GetVertex(endIndex).Rotate(bodyRotation);
		segment.isOneSided = true;
		segment.restitution = chain.restitution;
		segment.friction = chain.friction;

		bool hasPrev = chain.loop || segmentIndex > 0;
		bool hasNext = chain.loop || segmentIndex + 1 < chain.SegmentCount;
		segment.hasGhostVertices = hasPrev || hasNext;

		if (hasPrev)
		{
			int previousIndex = segmentIndex > 0 ? segmentIndex - 1 : vertexCount - 1;
			segment.ghostPrev = bodyPosition + chain.GetVertex(previousIndex).Rotate(bodyRotation);
		}
		else
		{
			segment.ghostPrev = segment.p1;
		}

		if (hasNext)
		{
			int nextIndex = (segmentIndex + 2) % vertexCount;
			segment.ghostNext = bodyPosition + chain.GetVertex(nextIndex).Rotate(bodyRotation);
		}
		else
		{
			segment.ghostNext = segment.p2;
		}

		return segment;
	}

	private static SegmentShape GetWorldSegment(BodyStorage storage, int index)
	{
		SegmentShape local;
		if (!storage.TryGetPrimarySegment(index, out local))
			return .();

		nVector2 position = storage.positions[index];
		float rotation = storage.rotations[index];

		SegmentShape world = local;
		world.p1 = position + local.p1.Rotate(rotation);
		world.p2 = position + local.p2.Rotate(rotation);
		if (local.hasGhostVertices)
		{
			world.ghostPrev = position + local.ghostPrev.Rotate(rotation);
			world.ghostNext = position + local.ghostNext.Rotate(rotation);
		}
		return world;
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
			if (alignment > 0.99875f) // cos(2.87 deg), the CapsuleFaceTolerance angle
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
			if (Math.Abs(nVector2.Cross(directionA, directionB)) < CapsuleSideTolerance)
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

	// ------------------------------------------------------------------
	// Polygon narrowphase
	// ------------------------------------------------------------------

	// Circle vs Polygon. The polygon is B, so the normal points from the polygon
	// toward the circle. The circle center is transformed into polygon local
	// space, the edge with the largest signed distance is found, and an outside
	// center falls back to the closest boundary point.
	private static bool CircleVsPolygon(BodyStorage storage, int circleIndex, int polygonIndex, out ContactManifold manifold)
	{
		manifold = .();

		CircleShape circle;
		if (!storage.TryGetPrimaryCircle(circleIndex, out circle))
			return false;

		PolygonShape polygon;
		if (!storage.TryGetPrimaryPolygon(polygonIndex, out polygon))
			return false;

		if (!polygon.IsValid())
			return false;

		float rotation = storage.rotations[polygonIndex];
		nVector2 center = circle.GetCenter(storage.positions[circleIndex], storage.rotations[circleIndex]);
		nVector2 localCenter = (center - storage.positions[polygonIndex]).InvRotate(rotation);

		float maxSeparation = -float.MaxValue;
		int bestEdge = 0;
		for (int i = 0; i < polygon.count; i++)
		{
			float separation = nVector2.Dot(polygon.normals[i], localCenter - polygon.vertices[i]);
			if (separation > maxSeparation)
			{
				maxSeparation = separation;
				bestEdge = i;
			}
		}

		nVector2 localNormal;
		float penetration;

		if (maxSeparation > 0.0f)
		{
			float bestDistanceSq = float.MaxValue;
			nVector2 bestClosest = .Zero;

			for (int i = 0; i < polygon.count; i++)
			{
				int next = (i + 1) % polygon.count;
				nVector2 closest = ClosestPointOnSegment(localCenter, polygon.vertices[i], polygon.vertices[next]);
				float distanceSq = (localCenter - closest).LengthSquared;
				if (distanceSq < bestDistanceSq)
				{
					bestDistanceSq = distanceSq;
					bestClosest = closest;
				}
			}

			if (bestDistanceSq >= circle.radius * circle.radius)
				return false;

			float distance = Math.Sqrt(bestDistanceSq);
			localNormal = distance > Epsilon
				? (localCenter - bestClosest) / distance
				: polygon.normals[bestEdge];
			penetration = circle.radius - distance;
		}
		else
		{
			// Center inside: push out through the face with the least overlap.
			localNormal = polygon.normals[bestEdge];
			penetration = circle.radius - maxSeparation;
		}

		nVector2 worldNormal = localNormal.Rotate(rotation);
		manifold.normal = worldNormal; // polygon -> circle (bodyB -> bodyA)
		manifold.AddPoint(center - worldNormal * circle.radius, penetration, MakeFeatureId(bestEdge, 0, 0));
		return true;
	}

	// Box vs Polygon. The box is A and the polygon is B, so the normal points
	// from the polygon toward the box.
	private static bool BoxVsPolygon(BodyStorage storage, int boxIndex, int polygonIndex, out ContactManifold manifold)
	{
		manifold = .();

		BoxShape boxShape;
		if (!storage.TryGetPrimaryBox(boxIndex, out boxShape))
			return false;

		PolygonShape polygon;
		if (!storage.TryGetPrimaryPolygon(polygonIndex, out polygon))
			return false;

		float boxRotation = storage.rotations[boxIndex];
		nVector2 boxCenter = boxShape.GetCenter(storage.positions[boxIndex], boxRotation);

		WorldPolygon boxPolygon = WorldPolygon.FromOrientedBox(boxCenter, boxRotation, boxShape.halfExtents);
		WorldPolygon otherPolygon = WorldPolygon.FromPolygon(polygon, storage.positions[polygonIndex], storage.rotations[polygonIndex]);
		return SATConvexPolygons(boxPolygon, otherPolygon, out manifold);
	}

	// Polygon vs Polygon (body A is indexA, body B is indexB).
	private static bool PolygonVsPolygon(BodyStorage storage, int indexA, int indexB, out ContactManifold manifold)
	{
		manifold = .();

		PolygonShape shapeA;
		if (!storage.TryGetPrimaryPolygon(indexA, out shapeA))
			return false;

		PolygonShape shapeB;
		if (!storage.TryGetPrimaryPolygon(indexB, out shapeB))
			return false;

		WorldPolygon polygonA = WorldPolygon.FromPolygon(shapeA, storage.positions[indexA], storage.rotations[indexA]);
		WorldPolygon polygonB = WorldPolygon.FromPolygon(shapeB, storage.positions[indexB], storage.rotations[indexB]);
		return SATConvexPolygons(polygonA, polygonB, out manifold);
	}

	// Full SAT over both convex polygons' face normals, minimum-penetration axis
	// selection, reference/incident face search and a Sutherland-Hodgman clip of
	// the incident edge against the reference side planes. The normal points from
	// shapeB toward shapeA.
	private static bool SATConvexPolygons(WorldPolygon shapeA, WorldPolygon shapeB, out ContactManifold manifold)
	{
		manifold = .();
		if (shapeA.count < 3 || shapeB.count < 3)
			return false;

		nVector2 centerDelta = shapeA.center - shapeB.center; // bodyB -> bodyA

		float bestPenetration = float.MaxValue;
		nVector2 bestNormal = .Zero;
		bool bestOnA = false;

		for (int i = 0; i < shapeA.count; i++)
		{
			nVector2 axis = shapeA.normals[i];
			if (nVector2.Dot(axis, centerDelta) < 0.0f)
				axis = -axis;

			float penetration = shapeA.ProjectRadius(axis) + shapeB.ProjectRadius(axis)
				- Math.Abs(nVector2.Dot(centerDelta, axis));
			if (penetration <= 0.0f)
				return false;

			if (penetration < bestPenetration - NormalTieTolerance)
			{
				bestPenetration = penetration;
				bestNormal = axis;
				bestOnA = true;
			}
		}

		for (int i = 0; i < shapeB.count; i++)
		{
			nVector2 axis = shapeB.normals[i];
			if (nVector2.Dot(axis, centerDelta) < 0.0f)
				axis = -axis;

			float penetration = shapeA.ProjectRadius(axis) + shapeB.ProjectRadius(axis)
				- Math.Abs(nVector2.Dot(centerDelta, axis));
			if (penetration <= 0.0f)
				return false;

			if (penetration < bestPenetration - NormalTieTolerance)
			{
				bestPenetration = penetration;
				bestNormal = axis;
				bestOnA = false;
			}
		}

		// The reference face belongs to the shape that owns the winning axis; its
		// outward direction points from the reference shape toward the incident
		// shape.
		WorldPolygon reference;
		WorldPolygon incident;
		nVector2 referenceOutward;
		int referenceSource;
		if (bestOnA)
		{
			reference = shapeA;
			incident = shapeB;
			referenceOutward = -bestNormal;
			referenceSource = 0;
		}
		else
		{
			reference = shapeB;
			incident = shapeA;
			referenceOutward = bestNormal;
			referenceSource = 1;
		}

		int referenceFace = 0;
		float bestAlignment = -float.MaxValue;
		for (int i = 0; i < reference.count; i++)
		{
			float alignment = nVector2.Dot(reference.normals[i], referenceOutward);
			if (alignment > bestAlignment)
			{
				bestAlignment = alignment;
				referenceFace = i;
			}
		}

		nVector2 referenceStart = reference.vertices[referenceFace];
		nVector2 referenceEnd = reference.vertices[(referenceFace + 1) % reference.count];
		nVector2 referenceTangent = (referenceEnd - referenceStart).Normalized;
		float referenceMin = nVector2.Dot(referenceStart, referenceTangent);
		float referenceMax = nVector2.Dot(referenceEnd, referenceTangent);

		int incidentFace = 0;
		float bestOpposition = float.MaxValue;
		for (int i = 0; i < incident.count; i++)
		{
			float opposition = nVector2.Dot(incident.normals[i], referenceOutward);
			if (opposition < bestOpposition)
			{
				bestOpposition = opposition;
				incidentFace = i;
			}
		}

		nVector2 incidentStart = incident.vertices[incidentFace];
		nVector2 incidentEnd = incident.vertices[(incidentFace + 1) % incident.count];

		nVector2 clippedStart, clippedEnd;
		int clippedCount = ClipSegmentToSlab(
			incidentStart, incidentEnd, referenceTangent,
			referenceMin, referenceMax,
			out clippedStart, out clippedEnd);

		for (int i = 0; i < clippedCount; i++)
		{
			nVector2 point = i == 0 ? clippedStart : clippedEnd;
			float separation = nVector2.Dot(point - referenceStart, referenceOutward);
			if (separation > 0.0f)
				continue;

			uint32 featureId = MakePolygonFeatureId(referenceSource, referenceFace, incidentFace, i);
			manifold.AddPoint(point, -separation, featureId);
		}

		if (manifold.pointCount == 0)
			return false;

		OrderPointsAlongTangent(ref manifold, referenceTangent);
		manifold.normal = bestNormal;
		return true;
	}

	// Capsule vs Polygon. The capsule is A and the polygon is B, so the normal
	// points from the polygon toward the capsule.
	private static bool CapsuleVsPolygon(BodyStorage storage, int capsuleIndex, int polygonIndex, out ContactManifold manifold)
	{
		manifold = .();

		CapsuleShape capsule;
		if (!storage.TryGetPrimaryCapsule(capsuleIndex, out capsule))
			return false;

		PolygonShape polygon;
		if (!storage.TryGetPrimaryPolygon(polygonIndex, out polygon))
			return false;

		if (!polygon.IsValid())
			return false;

		nVector2 p1, p2;
		GetCapsuleEndpoints(storage, capsuleIndex, capsule, out p1, out p2);

		float rotation = storage.rotations[polygonIndex];
		nVector2 position = storage.positions[polygonIndex];
		WorldPolygon worldPolygon = WorldPolygon.FromPolygon(polygon, position, rotation);

		// Deep overlap: a capsule core endpoint inside the polygon is pushed out
		// through the closest face.
		nVector2 localP1 = (p1 - position).InvRotate(rotation);
		nVector2 localP2 = (p2 - position).InvRotate(rotation);
		float separation1 = MaxPolygonSeparation(polygon, localP1);
		float separation2 = MaxPolygonSeparation(polygon, localP2);

		if (separation1 <= 0.0f || separation2 <= 0.0f)
		{
			nVector2 localPoint;
			float separation;
			if (separation1 <= separation2)
			{
				localPoint = localP1;
				separation = separation1;
			}
			else
			{
				localPoint = localP2;
				separation = separation2;
			}

			int edgeIndex = NearestPolygonEdge(polygon, localPoint);
			nVector2 worldNormal = polygon.normals[edgeIndex].Rotate(rotation);
			nVector2 worldPoint = position + localPoint.Rotate(rotation);

			manifold.normal = worldNormal; // polygon -> capsule
			manifold.AddPoint(worldPoint - worldNormal * capsule.radius, capsule.radius - separation, MakeFeatureId(edgeIndex, 1, 0));
			return true;
		}

		float bestDistanceSq = float.MaxValue;
		int bestEdge = 0;
		nVector2 bestCapsulePoint = p1;
		nVector2 bestPolygonPoint = worldPolygon.vertices[0];

		for (int i = 0; i < worldPolygon.count; i++)
		{
			int next = (i + 1) % worldPolygon.count;
			nVector2 capsulePoint, polygonPoint;
			float distanceSq = ClosestPointsBetweenSegments(
				p1, p2, worldPolygon.vertices[i], worldPolygon.vertices[next],
				out capsulePoint, out polygonPoint);
			if (distanceSq < bestDistanceSq)
			{
				bestDistanceSq = distanceSq;
				bestEdge = i;
				bestCapsulePoint = capsulePoint;
				bestPolygonPoint = polygonPoint;
			}
		}

		if (bestDistanceSq >= capsule.radius * capsule.radius)
			return false;

		float distance = Math.Sqrt(bestDistanceSq);
		nVector2 normal = distance > Epsilon
			? (bestCapsulePoint - bestPolygonPoint) / distance
			: worldPolygon.normals[bestEdge];

		// Parallel face contact: clip the capsule surface line to the edge.
		nVector2 coreAxis = p2 - p1;
		float coreLength = coreAxis.Length;
		nVector2 edgeStart = worldPolygon.vertices[bestEdge];
		nVector2 edgeEnd = worldPolygon.vertices[(bestEdge + 1) % worldPolygon.count];
		nVector2 edgeAxis = edgeEnd - edgeStart;
		float edgeLength = edgeAxis.Length;

		if (coreLength > Epsilon && edgeLength > Epsilon)
		{
			nVector2 coreDirection = coreAxis / coreLength;
			nVector2 edgeDirection = edgeAxis / edgeLength;
			if (Math.Abs(nVector2.Cross(coreDirection, edgeDirection)) < CapsuleFaceTolerance)
			{
				nVector2 tangent = normal.Perp;
				float minCoordinate = Math.Min(nVector2.Dot(edgeStart, tangent), nVector2.Dot(edgeEnd, tangent));
				float maxCoordinate = Math.Max(nVector2.Dot(edgeStart, tangent), nVector2.Dot(edgeEnd, tangent));

				nVector2 sideStart = p1 - normal * capsule.radius;
				nVector2 sideEnd = p2 - normal * capsule.radius;

				nVector2 clippedStart, clippedEnd;
				int clippedCount = ClipSegmentToSlab(
					sideStart, sideEnd, tangent, minCoordinate, maxCoordinate,
					out clippedStart, out clippedEnd);

				for (int i = 0; i < clippedCount; i++)
				{
					nVector2 point = i == 0 ? clippedStart : clippedEnd;
					float separation = nVector2.Dot(point - edgeStart, normal);
					if (separation > 0.0f)
						continue;
					manifold.AddPoint(point, -separation, MakeFeatureId(bestEdge, 0, i));
				}

				if (manifold.pointCount > 0)
				{
					OrderPointsAlongTangent(ref manifold, tangent);
					manifold.normal = normal;
					return true;
				}
			}
		}

		float penetration = capsule.radius - distance;
		if (penetration <= 0.0f)
			return false;

		manifold.normal = normal;
		manifold.AddPoint(bestCapsulePoint - normal * capsule.radius, penetration, FeaturePoint);
		return true;
	}

	// ------------------------------------------------------------------
	// Segment narrowphase
	// ------------------------------------------------------------------

	private static bool CircleVsSegment(BodyStorage storage, int circleIndex, SegmentShape segment, out ContactManifold manifold)
	{
		manifold = .();

		CircleShape circle;
		if (!storage.TryGetPrimaryCircle(circleIndex, out circle))
			return false;

		nVector2 center = circle.GetCenter(storage.positions[circleIndex], storage.rotations[circleIndex]);
		return CircleVsWorldSegment(circle.radius, center, segment, out manifold);
	}

	private static bool CircleVsWorldSegment(float radius, nVector2 center, SegmentShape segment, out ContactManifold manifold)
	{
		manifold = .();

		nVector2 edge = segment.p2 - segment.p1;
		float length = edge.Length;
		if (length <= Epsilon)
			return false;

		nVector2 direction = edge / length;
		nVector2 edgeNormal = direction.Perp;
		float side = nVector2.Dot(edgeNormal, center - segment.p1);
		if (segment.isOneSided)
		{
			if (side <= 0.0f)
				return false;
		}
		else if (side < 0.0f)
		{
			edgeNormal = -edgeNormal;
		}

		nVector2 closest = ClosestPointOnSegment(center, segment.p1, segment.p2);
		float distanceSq = (center - closest).LengthSquared;
		if (distanceSq >= radius * radius)
			return false;

		float distance = Math.Sqrt(distanceSq);
		nVector2 normal = distance > Epsilon ? (center - closest) / distance : edgeNormal;

		float parameter = nVector2.Dot(closest - segment.p1, direction) / length;
		if (parameter <= GhostTolerance)
			normal = ClampGhostNormal(segment, true, edgeNormal, normal);
		else if (parameter >= 1.0f - GhostTolerance)
			normal = ClampGhostNormal(segment, false, edgeNormal, normal);

		float penetration = radius - nVector2.Dot(center - closest, normal);
		if (penetration <= 0.0f)
			return false;

		manifold.normal = normal; // segment -> circle
		manifold.AddPoint(center - normal * radius, penetration, FeaturePoint);
		return true;
	}

	private static bool CapsuleVsSegment(BodyStorage storage, int capsuleIndex, SegmentShape segment, out ContactManifold manifold)
	{
		manifold = .();

		CapsuleShape capsule;
		if (!storage.TryGetPrimaryCapsule(capsuleIndex, out capsule))
			return false;

		nVector2 p1, p2;
		GetCapsuleEndpoints(storage, capsuleIndex, capsule, out p1, out p2);

		nVector2 edge = segment.p2 - segment.p1;
		float length = edge.Length;
		if (length <= Epsilon)
			return false;

		nVector2 direction = edge / length;
		nVector2 edgeNormal = direction.Perp;
		nVector2 capsuleCenter = (p1 + p2) * 0.5f;
		float side = nVector2.Dot(edgeNormal, capsuleCenter - segment.p1);
		if (segment.isOneSided)
		{
			if (side <= 0.0f)
				return false;
		}
		else if (side < 0.0f)
		{
			edgeNormal = -edgeNormal;
		}

		nVector2 corePoint, edgePoint;
		float distanceSq = ClosestPointsBetweenSegments(
			p1, p2, segment.p1, segment.p2, out corePoint, out edgePoint);
		if (distanceSq >= capsule.radius * capsule.radius)
			return false;

		float distance = Math.Sqrt(distanceSq);
		nVector2 normal = distance > Epsilon ? (corePoint - edgePoint) / distance : edgeNormal;

		float parameter = nVector2.Dot(edgePoint - segment.p1, direction) / length;
		if (parameter <= GhostTolerance)
			normal = ClampGhostNormal(segment, true, edgeNormal, normal);
		else if (parameter >= 1.0f - GhostTolerance)
			normal = ClampGhostNormal(segment, false, edgeNormal, normal);

		// Parallel side contact: clip the capsule surface line to the edge span
		// so a capsule sliding along chain terrain gets a stable two-point face.
		nVector2 coreAxis = p2 - p1;
		float coreLength = coreAxis.Length;
		if (coreLength > Epsilon)
		{
			nVector2 coreDirection = coreAxis / coreLength;
			if (Math.Abs(nVector2.Cross(coreDirection, direction)) < CapsuleFaceTolerance)
			{
				nVector2 tangent = normal.Perp;
				float minCoordinate = Math.Min(nVector2.Dot(segment.p1, tangent), nVector2.Dot(segment.p2, tangent));
				float maxCoordinate = Math.Max(nVector2.Dot(segment.p1, tangent), nVector2.Dot(segment.p2, tangent));

				nVector2 sideStart = p1 - normal * capsule.radius;
				nVector2 sideEnd = p2 - normal * capsule.radius;

				nVector2 clippedStart, clippedEnd;
				int clippedCount = ClipSegmentToSlab(
					sideStart, sideEnd, tangent, minCoordinate, maxCoordinate,
					out clippedStart, out clippedEnd);

				for (int i = 0; i < clippedCount; i++)
				{
					nVector2 point = i == 0 ? clippedStart : clippedEnd;
					float separation = nVector2.Dot(point - segment.p1, normal);
					if (separation > 0.0f)
						continue;
					manifold.AddPoint(point, -separation, MakeFeatureId(0, 0, i));
				}

				if (manifold.pointCount > 0)
				{
					OrderPointsAlongTangent(ref manifold, tangent);
					manifold.normal = normal;
					return true;
				}
			}
		}

		float penetration = capsule.radius - nVector2.Dot(corePoint - edgePoint, normal);
		if (penetration <= 0.0f)
			return false;

		manifold.normal = normal;
		manifold.AddPoint(corePoint - normal * capsule.radius, penetration, FeaturePoint);
		return true;
	}

	// Box vs Segment. The box is A and the segment is B, so the normal points
	// from the segment toward the box.
	private static bool BoxVsSegment(BodyStorage storage, int boxIndex, SegmentShape segment, out ContactManifold manifold)
	{
		manifold = .();

		BoxShape boxShape;
		if (!storage.TryGetPrimaryBox(boxIndex, out boxShape))
			return false;

		float rotation = storage.rotations[boxIndex];
		nVector2 center = boxShape.GetCenter(storage.positions[boxIndex], rotation);
		WorldPolygon polygon = WorldPolygon.FromOrientedBox(center, rotation, boxShape.halfExtents);
		return SegmentVsWorldPolygon(segment, polygon, out manifold);
	}

	// Polygon vs Segment. The polygon is A and the segment is B, so the normal
	// points from the segment toward the polygon.
	private static bool PolygonVsSegment(BodyStorage storage, int polygonIndex, SegmentShape segment, out ContactManifold manifold)
	{
		manifold = .();

		PolygonShape polygon;
		if (!storage.TryGetPrimaryPolygon(polygonIndex, out polygon))
			return false;

		WorldPolygon worldPolygon = WorldPolygon.FromPolygon(polygon, storage.positions[polygonIndex], storage.rotations[polygonIndex]);
		return SegmentVsWorldPolygon(segment, worldPolygon, out manifold);
	}

	// One-sided segment against a convex polygon (a box is expressed as one).
	// The segment is the reference face: the incident polygon edge is clipped to
	// the segment span, points in front of the one-sided surface are discarded,
	// and the result is emitted with the segment normal. The normal points from
	// the segment toward the polygon.
	private static bool SegmentVsWorldPolygon(SegmentShape segment, WorldPolygon other, out ContactManifold manifold)
	{
		manifold = .();
		if (other.count < 3)
			return false;

		nVector2 edge = segment.p2 - segment.p1;
		float length = edge.Length;
		if (length <= Epsilon)
			return false;

		nVector2 direction = edge / length;
		nVector2 edgeNormal = direction.Perp;

		float side = nVector2.Dot(edgeNormal, other.center - segment.p1);
		if (segment.isOneSided)
		{
			if (side <= 0.0f)
				return false;
		}
		else if (side < 0.0f)
		{
			edgeNormal = -edgeNormal;
		}

		nVector2 tangent = edgeNormal.Perp;
		float minCoordinate = Math.Min(nVector2.Dot(segment.p1, tangent), nVector2.Dot(segment.p2, tangent));
		float maxCoordinate = Math.Max(nVector2.Dot(segment.p1, tangent), nVector2.Dot(segment.p2, tangent));

		int incidentFace = 0;
		float bestOpposition = float.MaxValue;
		for (int i = 0; i < other.count; i++)
		{
			float opposition = nVector2.Dot(other.normals[i], edgeNormal);
			if (opposition < bestOpposition)
			{
				bestOpposition = opposition;
				incidentFace = i;
			}
		}

		nVector2 incidentStart = other.vertices[incidentFace];
		nVector2 incidentEnd = other.vertices[(incidentFace + 1) % other.count];

		nVector2 clippedStart, clippedEnd;
		int clippedCount = ClipSegmentToSlab(
			incidentStart, incidentEnd, tangent, minCoordinate, maxCoordinate,
			out clippedStart, out clippedEnd);

		for (int i = 0; i < clippedCount; i++)
		{
			nVector2 point = i == 0 ? clippedStart : clippedEnd;
			float separation = nVector2.Dot(point - segment.p1, edgeNormal);
			if (separation > 0.0f)
				continue;
			manifold.AddPoint(point, -separation, MakeFeatureId(incidentFace, 0, i));
		}

		if (manifold.pointCount == 0)
		{
			// Fallback: deepest polygon vertex behind the one-sided surface that
			// still lies within the segment span.
			float deepestSeparation = 0.0f;
			nVector2 deepestPoint = .Zero;
			for (int i = 0; i < other.count; i++)
			{
				nVector2 vertex = other.vertices[i];
				float coordinate = nVector2.Dot(vertex, tangent);
				if (coordinate < minCoordinate - Epsilon || coordinate > maxCoordinate + Epsilon)
					continue;

				float separation = nVector2.Dot(vertex - segment.p1, edgeNormal);
				if (separation < deepestSeparation)
				{
					deepestSeparation = separation;
					deepestPoint = vertex;
				}
			}

			if (deepestSeparation >= 0.0f)
				return false;
			manifold.AddPoint(deepestPoint, -deepestSeparation, MakeFeatureId(incidentFace, 0, 0));
		}

		OrderPointsAlongTangent(ref manifold, tangent);
		manifold.normal = edgeNormal; // segment -> polygon
		return true;
	}

	// Ghost-vertex anti-snagging: at a ghosted endpoint, a candidate contact
	// normal outside the convex Voronoi cone between the neighbouring edge normal
	// and this edge normal is clamped to this edge normal. A flat seam (parallel
	// adjacents) therefore always resolves straight out of the tiled surface.
	private static nVector2 ClampGhostNormal(SegmentShape segment, bool atStart, nVector2 edgeNormal, nVector2 candidate)
	{
		if (!segment.hasGhostVertices)
			return candidate;

		nVector2 adjacentEdge = atStart
			? segment.p1 - segment.ghostPrev
			: segment.ghostNext - segment.p2;
		if (adjacentEdge.LengthSquared <= Epsilon * Epsilon)
			return candidate;

		nVector2 adjacentNormal = adjacentEdge.Normalized.Perp;
		float corner = nVector2.Cross(adjacentNormal, edgeNormal);
		if (Math.Abs(corner) <= ParallelTolerance)
			return edgeNormal;

		bool inside;
		if (corner > 0.0f)
		{
			inside = nVector2.Cross(adjacentNormal, candidate) >= -ParallelTolerance
				&& nVector2.Cross(candidate, edgeNormal) >= -ParallelTolerance;
		}
		else
		{
			inside = nVector2.Cross(adjacentNormal, candidate) <= ParallelTolerance
				&& nVector2.Cross(candidate, edgeNormal) <= ParallelTolerance;
		}

		return inside ? candidate : edgeNormal;
	}

	private static float MaxPolygonSeparation(PolygonShape polygon, nVector2 localPoint)
	{
		float result = -float.MaxValue;
		for (int i = 0; i < polygon.count; i++)
		{
			float separation = nVector2.Dot(polygon.normals[i], localPoint - polygon.vertices[i]);
			if (separation > result)
				result = separation;
		}
		return result;
	}

	private static int NearestPolygonEdge(PolygonShape polygon, nVector2 localPoint)
	{
		int bestEdge = 0;
		float bestDistanceSq = float.MaxValue;
		for (int i = 0; i < polygon.count; i++)
		{
			int next = (i + 1) % polygon.count;
			nVector2 closest = ClosestPointOnSegment(localPoint, polygon.vertices[i], polygon.vertices[next]);
			float distanceSq = (localPoint - closest).LengthSquared;
			if (distanceSq < bestDistanceSq)
			{
				bestDistanceSq = distanceSq;
				bestEdge = i;
			}
		}
		return bestEdge;
	}

	private static uint32 MakePolygonFeatureId(int referenceSource, int referenceFace, int incidentFace, int pointIndex)
	{
		return (uint32)0x80000000
			| ((uint32)referenceSource << 16)
			| ((uint32)(referenceFace & 0xF) << 8)
			| ((uint32)(incidentFace & 0xF) << 4)
			| (uint32)(pointIndex & 0xF);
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
