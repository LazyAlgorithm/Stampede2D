using System;
using System.Collections;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Globals;
using Stampede2D.Joints;

namespace Stampede2D.Collision;

// One contact point prepared for the sequential impulse velocity solve and the
// non-linear Gauss-Seidel position solve. Effective masses and the contact
// anchors are precomputed once per tick; the iterations only read velocities and
// positions from the storage.
public struct ContactConstraint
{
	public int indexA;
	public int indexB;
	public int manifoldIndex;
	public int pointIndex;
	public nVector2 normal;          // From bodyB toward bodyA
	public nVector2 tangent;         // Perpendicular to the normal, fixed per manifold
	public nVector2 anchorA;         // contact point - bodyA position at tick start
	public nVector2 anchorB;         // contact point - bodyB position at tick start
	public nVector2 startPositionA;
	public nVector2 startPositionB;
	public float startRotationA;
	public float startRotationB;
	public float separation;         // Positive overlap depth at tick start
	public float friction;
	public float normalMass;
	public float tangentMass;
	public float normalImpulse;      // Total accumulated normal impulse
	public float tangentImpulse;     // Total accumulated tangent impulse
	public float restitutionBias;    // Target separation velocity from restitution
}

// Which row array a block addresses. Contact blocks index ContactConstraint
// entries (one normal + one friction constraint per point, fused exactly as the
// pre-joint solver did); joint blocks index the JointSolver's shared
// ConstraintRow array.
public enum ConstraintBlockKind : uint8
{
	Contact = 0,
	Joint = 1
}

// The unified block unit shared by contacts and joints. A block is the smallest
// unit the parallel solver may hand to one worker: the two points of a manifold,
// or every row of one joint, share a body pair and must stay on one thread. The
// world fills this list color-major and dispatches one color range at a time.
public struct ConstraintBlock
{
	public int start;
	public int count;
	public ConstraintBlockKind kind;
}

// Shared row representation for joint constraints: a 2D linear Jacobian plus an
// angular Jacobian per body, an effective mass, bias/gamma softness, and an
// accumulated-impulse clamp. Contacts keep their specialized fused normal +
// friction form, which is mathematically the same row model but preserves the
// exact arithmetic (and therefore the warm-start behavior) of P3b.
//
// Most rows touch one or two bodies. A Gear joint is the exception: it couples
// the coordinates of two referenced joints, so one row can weight up to four
// bodies. Slots C and D stay -1 for every other row; ConstraintRow.New() is the
// only safe constructor because a plain default leaves indexC/indexD == 0.
public struct ConstraintRow
{
	public int indexA;                  // Body slot, -1 for a world anchor
	public int indexB;
	public int indexC;                  // Third/fourth body of a multi-body row
	public int indexD;
	public nVector2 linearA;            // Jacobian linear part for body A
	public nVector2 linearB;
	public nVector2 linearC;
	public nVector2 linearD;
	public float angularA;              // Jacobian angular part for body A
	public float angularB;
	public float angularC;
	public float angularD;
	public float effectiveMass;
	public float bias;                  // Velocity bias (spring / softness)
	public float gamma;                 // Soft-constraint gamma (0 for rigid rows)
	public float lowerImpulse;          // Accumulated-impulse clamp
	public float upperImpulse;
	public float accumulatedImpulse;    // Warm-started total impulse

	public static ConstraintRow New()
	{
		ConstraintRow row = .();
		row.indexA = -1;
		row.indexB = -1;
		row.indexC = -1;
		row.indexD = -1;
		return row;
	}
}

// Warm-started sequential impulse solver. The world builds constraints once per
// tick (effective masses + cached impulses), runs the velocity iterations, then
// integrates positions and runs the NGS position iterations. Every buffer is
// owned by the solver and reused, so a steady-state Step() does not allocate.
public class ImpulseSolver
{
	const float RestThreshold = 0.25f;
	const float Epsilon = 0.00001f;

	// NGS position recovery: each iteration removes a fraction of the remaining
	// penetration beyond LinearSlop, capped so a deep overlap cannot shoot bodies
	// apart in a single pass.
	const float PositionRecovery = 0.2f;
	const float MaxPositionCorrection = 0.2f;

	// Warm-start point matching tolerance (squared meters). Feature ids identify
	// the same contact across ticks; this is only the fallback when they change.
	const float WarmStartMatchDistanceSq = 0.01f;

	private List<ContactConstraint> constraints = new .() ~ delete _;

	// Constraint ranges produced by each manifold that added at least one
	// constraint. Blocks are the unit of per-color parallel dispatch.
	private List<ConstraintBlock> blocks = new .() ~ delete _;

	// Non-owning reference to the joint row storage. Set once by PhysicsWorld;
	// joint blocks in "blocks" index this solver's ConstraintRow array.
	public JointSolver jointSolver;

	// Diagnostics: constraints built this tick, and how many of them found their
	// cached impulse from the previous tick.
	public int ConstraintCount => constraints.Count;
	public int BlockCount => blocks.Count;
	public int warmStartedCount = 0;

	public void Begin()
	{
		constraints.Clear();
		blocks.Clear();
		warmStartedCount = 0;
	}

	// Precomputes the effective masses for every point of the manifold and copies
	// the impulses cached by the previous tick. Sensors, static-only pairs and
	// invalid body handles add no constraints.
	public void AddManifold(BodyStorage storage, ContactManifold manifold, int manifoldIndex, Dictionary<uint64, ContactManifold> manifoldCache)
	{
		if (manifold.isSensor || manifold.pointCount <= 0)
			return;

		int indexA;
		int indexB;
		if (!storage.TryGetIndex(manifold.bodyA, out indexA))
			return;
		if (!storage.TryGetIndex(manifold.bodyB, out indexB))
			return;

		float invMassA = storage.invMasses[indexA];
		float invMassB = storage.invMasses[indexB];
		float invInertiaA = storage.invInertias[indexA];
		float invInertiaB = storage.invInertias[indexB];
		if (invMassA + invMassB + invInertiaA + invInertiaB <= Epsilon)
			return;

		nVector2 positionA = storage.positions[indexA];
		nVector2 positionB = storage.positions[indexB];
		float rotationA = storage.rotations[indexA];
		float rotationB = storage.rotations[indexB];

		nVector2 normal = manifold.normal;
		nVector2 tangent = normal.Perp;

		float friction = Math.Sqrt(storage.GetFriction(indexA) * storage.GetFriction(indexB));
		float restitution = Math.Min(storage.GetRestitution(indexA), storage.GetRestitution(indexB));

		ContactManifold cached;
		bool hasCached = manifoldCache.TryGetValue(ContactManifold.ComputeCacheKey(manifold.pairKey, manifold.subKey), out cached);

		int blockStart = constraints.Count;
		for (int pointIndex = 0; pointIndex < manifold.pointCount; pointIndex++)
		{
			ContactPoint point = manifold.points[pointIndex];

			ContactConstraint constraint = .();
			constraint.indexA = indexA;
			constraint.indexB = indexB;
			constraint.manifoldIndex = manifoldIndex;
			constraint.pointIndex = pointIndex;
			constraint.normal = normal;
			constraint.tangent = tangent;
			constraint.anchorA = point.position - positionA;
			constraint.anchorB = point.position - positionB;
			constraint.startPositionA = positionA;
			constraint.startPositionB = positionB;
			constraint.startRotationA = rotationA;
			constraint.startRotationB = rotationB;
			constraint.separation = Math.Max(0.0f, point.penetration);
			constraint.friction = friction;

			float rnA = nVector2.Cross(constraint.anchorA, normal);
			float rnB = nVector2.Cross(constraint.anchorB, normal);
			float normalK = invMassA + invMassB + invInertiaA * rnA * rnA + invInertiaB * rnB * rnB;
			if (normalK <= Epsilon)
				continue;
			constraint.normalMass = 1.0f / normalK;

			float rtA = nVector2.Cross(constraint.anchorA, tangent);
			float rtB = nVector2.Cross(constraint.anchorB, tangent);
			float tangentK = invMassA + invMassB + invInertiaA * rtA * rtA + invInertiaB * rtB * rtB;
			constraint.tangentMass = tangentK > Epsilon ? 1.0f / tangentK : 0.0f;

			// Restitution target: bounce a body that approached faster than the
			// resting threshold, and keep resting contacts dead still.
			nVector2 relativeVelocity = RelativeVelocity(storage, indexA, indexB, constraint.anchorA, constraint.anchorB);
			float approachSpeed = nVector2.Dot(relativeVelocity, normal);
			constraint.restitutionBias = approachSpeed < -RestThreshold ? -restitution * approachSpeed : 0.0f;

			if (hasCached)
			{
				int cachedPoint = FindCachedPoint(cached, point);
				if (cachedPoint >= 0)
				{
					constraint.normalImpulse = cached.points[cachedPoint].normalImpulse;
					constraint.tangentImpulse = cached.points[cachedPoint].tangentImpulse;
					warmStartedCount++;
				}
			}

			constraints.Add(constraint);
		}

		if (constraints.Count > blockStart)
		{
			ConstraintBlock block = .();
			block.start = blockStart;
			block.count = constraints.Count - blockStart;
			block.kind = .Contact;
			blocks.Add(block);
		}
	}

	// Appends one joint block covering [rowStart, rowStart + rowCount) in the
	// JointSolver's rows. Joint rows are assembled before the color-major block
	// build, so this only records the range in solve order.
	public void AddJointBlock(int rowStart, int rowCount)
	{
		if (rowCount <= 0)
			return;

		ConstraintBlock block = .();
		block.start = rowStart;
		block.count = rowCount;
		block.kind = .Joint;
		blocks.Add(block);
	}

	// Matches a fresh contact point against the manifold cached last tick. Feature
	// ids are stable across ticks; the nearest-position fallback covers features
	// that flip when the reference face changes.
	private static int FindCachedPoint(ContactManifold cached, ContactPoint point)
	{
		for (int i = 0; i < cached.pointCount; i++)
		{
			if (cached.points[i].featureId == point.featureId)
				return i;
		}

		int bestIndex = -1;
		float bestDistanceSq = WarmStartMatchDistanceSq;
		for (int i = 0; i < cached.pointCount; i++)
		{
			float distanceSq = (cached.points[i].position - point.position).LengthSquared;
			if (distanceSq < bestDistanceSq)
			{
				bestDistanceSq = distanceSq;
				bestIndex = i;
			}
		}
		return bestIndex;
	}

	// Applies the cached impulses before the first velocity iteration. Warmer
	// starting is what keeps a tall stack from sagging under its own weight.
	public void WarmStart(BodyStorage storage)
	{
		for (int i = 0; i < constraints.Count; i++)
		{
			ContactConstraint constraint = constraints[i];
			nVector2 impulse = constraint.normal * constraint.normalImpulse
				+ constraint.tangent * constraint.tangentImpulse;
			ApplyImpulse(storage, constraint, impulse);
		}

		if (jointSolver != null)
			jointSolver.WarmStart(storage);
	}

	public void SolveVelocities(BodyStorage storage)
	{
		for (int iteration = 0; iteration < PhysicsSettings.VelocityIterations; iteration++)
		{
			for (int i = 0; i < constraints.Count; i++)
				SolveVelocity(storage, ref constraints[i]);
		}
	}

	// Solves all constraints of one manifold block in point order. The world
	// dispatches a color batch of blocks across workers; because a color never
	// contains two manifolds that share a mutable body, blocks in one batch touch
	// disjoint body state, and the two points of a block stay on one thread.
	public void SolveVelocityBlockAt(BodyStorage storage, int blockIndex)
	{
		ConstraintBlock block = blocks[blockIndex];
		if (block.kind == .Joint)
		{
			if (jointSolver != null)
				jointSolver.SolveVelocityRows(storage, block.start, block.count);
			return;
		}

		int end = block.start + block.count;
		for (int i = block.start; i < end; i++)
			SolveVelocity(storage, ref constraints[i]);
	}

	// Integrates the post-solve velocities into the transforms. Sleeping and
	// static bodies are frozen; wake-on-touch already cleared the sleep flag of a
	// body that gained a contact this tick.
	public void IntegratePositions(BodyStorage storage, float deltaTime)
	{
		int count = storage.generations.Count;
		for (int i = 0; i < count; i++)
		{
			if (!storage.active[i])
				continue;
			if (storage.flags[i].HasFlag(.IsStatic) || storage.flags[i].HasFlag(.IsSleeping))
				continue;

			nVector2 position = storage.positions[i];
			position += storage.velocities[i] * deltaTime;
			storage.positions[i] = position;

			if (!storage.flags[i].HasFlag(.FreezeRotation))
			{
				float rotation = storage.rotations[i];
				rotation += storage.angularVelocities[i] * deltaTime;
				storage.rotations[i] = rotation;
			}
		}
	}

	// Non-linear Gauss-Seidel position solve. Each iteration removes a fraction of
	// the penetration that exceeds the linear slop, recomputed from the current
	// transforms so contacts in a stack converge together.
	public void SolvePositions(BodyStorage storage)
	{
		for (int iteration = 0; iteration < PhysicsSettings.PositionIterations; iteration++)
		{
			for (int i = 0; i < constraints.Count; i++)
				SolvePosition(storage, ref constraints[i]);
		}
	}

	// Position counterpart of SolveVelocityBlockAt(): one NGS pass over one
	// manifold block, safe to run concurrently with the other blocks of the batch.
	public void SolvePositionBlockAt(BodyStorage storage, int blockIndex)
	{
		ConstraintBlock block = blocks[blockIndex];
		if (block.kind == .Joint)
		{
			if (jointSolver != null)
				jointSolver.SolvePositionRows(storage, block.start, block.count);
			return;
		}

		int end = block.start + block.count;
		for (int i = block.start; i < end; i++)
			SolvePosition(storage, ref constraints[i]);
	}

	private static void SolvePosition(BodyStorage storage, ref ContactConstraint constraint)
	{
		int indexA = constraint.indexA;
		int indexB = constraint.indexB;

		float invMassA = storage.invMasses[indexA];
		float invMassB = storage.invMasses[indexB];
		float invInertiaA = storage.invInertias[indexA];
		float invInertiaB = storage.invInertias[indexB];

		nVector2 positionA = storage.positions[indexA];
		nVector2 positionB = storage.positions[indexB];
		float rotationA = storage.rotations[indexA];
		float rotationB = storage.rotations[indexB];

		nVector2 anchorA = constraint.anchorA.Rotate(rotationA - constraint.startRotationA);
		nVector2 anchorB = constraint.anchorB.Rotate(rotationB - constraint.startRotationB);

		nVector2 displacement = (positionA - constraint.startPositionA) - (positionB - constraint.startPositionB)
			+ (anchorA - constraint.anchorA) - (anchorB - constraint.anchorB);

		float penetration = constraint.separation - nVector2.Dot(displacement, constraint.normal) - PhysicsSettings.LinearSlop;
		if (penetration <= 0.0f)
			return;

		float rnA = nVector2.Cross(anchorA, constraint.normal);
		float rnB = nVector2.Cross(anchorB, constraint.normal);
		float normalK = invMassA + invMassB + invInertiaA * rnA * rnA + invInertiaB * rnB * rnB;
		if (normalK <= Epsilon)
			return;

		float correction = Math.Min(PositionRecovery * penetration, MaxPositionCorrection) / normalK;

		// Static bodies carry invMass == invInertia == 0 and therefore receive no
		// correction; skipping the store also keeps a static body shared by several
		// manifolds of one color batch read-only during the parallel solve.
		if (invMassA != 0.0f)
			storage.positions[indexA] = positionA + constraint.normal * (correction * invMassA);
		if (invInertiaA != 0.0f)
			storage.rotations[indexA] = rotationA + rnA * correction * invInertiaA;
		if (invMassB != 0.0f)
			storage.positions[indexB] = positionB - constraint.normal * (correction * invMassB);
		if (invInertiaB != 0.0f)
			storage.rotations[indexB] = rotationB - rnB * correction * invInertiaB;
	}

	private static void SolveVelocity(BodyStorage storage, ref ContactConstraint constraint)
	{
		int indexA = constraint.indexA;
		int indexB = constraint.indexB;

		// Normal impulse, clamped over the total accumulated impulse so a contact
		// can never pull the bodies together.
		nVector2 relativeVelocity = RelativeVelocity(storage, indexA, indexB, constraint.anchorA, constraint.anchorB);
		float normalVelocity = nVector2.Dot(relativeVelocity, constraint.normal);
		float normalDelta = constraint.normalMass * (constraint.restitutionBias - normalVelocity);
		float oldNormalImpulse = constraint.normalImpulse;
		float newNormalImpulse = Math.Max(oldNormalImpulse + normalDelta, 0.0f);
		constraint.normalImpulse = newNormalImpulse;
		ApplyImpulse(storage, constraint, constraint.normal * (newNormalImpulse - oldNormalImpulse));

		// Coulomb friction, clamped by mu times the total accumulated normal
		// impulse solved above.
		relativeVelocity = RelativeVelocity(storage, indexA, indexB, constraint.anchorA, constraint.anchorB);
		float tangentVelocity = nVector2.Dot(relativeVelocity, constraint.tangent);
		float tangentDelta = -constraint.tangentMass * tangentVelocity;
		float maxFriction = constraint.friction * newNormalImpulse;
		float oldTangentImpulse = constraint.tangentImpulse;
		float newTangentImpulse = Math.Clamp(oldTangentImpulse + tangentDelta, -maxFriction, maxFriction);
		constraint.tangentImpulse = newTangentImpulse;
		ApplyImpulse(storage, constraint, constraint.tangent * (newTangentImpulse - oldTangentImpulse));
	}

	private static nVector2 RelativeVelocity(BodyStorage storage, int indexA, int indexB, nVector2 anchorA, nVector2 anchorB)
	{
		nVector2 velocityA = storage.velocities[indexA];
		nVector2 velocityB = storage.velocities[indexB];
		float angularA = storage.angularVelocities[indexA];
		float angularB = storage.angularVelocities[indexB];
		return (velocityA + nVector2.Cross(angularA, anchorA)) - (velocityB + nVector2.Cross(angularB, anchorB));
	}

	private static void ApplyImpulse(BodyStorage storage, ContactConstraint constraint, nVector2 impulse)
	{
		int indexA = constraint.indexA;
		int indexB = constraint.indexB;

		// A static body has zero inverse mass and inertia, so the impulse would be
		// a no-op store. Skipping it keeps statics read-only when several contact
		// manifolds of the same color batch share a floor or wall.
		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		if (invMassA != 0.0f)
			storage.velocities[indexA] += impulse * invMassA;
		if (invInertiaA != 0.0f)
			storage.angularVelocities[indexA] += nVector2.Cross(constraint.anchorA, impulse) * invInertiaA;

		float invMassB = storage.invMasses[indexB];
		float invInertiaB = storage.invInertias[indexB];
		if (invMassB != 0.0f)
			storage.velocities[indexB] -= impulse * invMassB;
		if (invInertiaB != 0.0f)
			storage.angularVelocities[indexB] -= nVector2.Cross(constraint.anchorB, impulse) * invInertiaB;
	}

	// Copies the accumulated impulses back into the manifolds so the world can
	// publish them to next tick's cache.
	public void PublishImpulses(List<ContactManifold> manifolds)
	{
		for (int i = 0; i < constraints.Count; i++)
		{
			ContactConstraint constraint = constraints[i];
			if (constraint.manifoldIndex < 0 || constraint.manifoldIndex >= manifolds.Count)
				continue;

			var manifold = ref manifolds[constraint.manifoldIndex];
			if (constraint.pointIndex < 0 || constraint.pointIndex >= manifold.pointCount)
				continue;

			manifold.points[constraint.pointIndex].normalImpulse = constraint.normalImpulse;
			manifold.points[constraint.pointIndex].tangentImpulse = constraint.tangentImpulse;
		}
	}

	public int GetBufferCapacity()
	{
		return constraints.Capacity + blocks.Capacity;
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
		nVector2 contactVelocity = velocity + nVector2.Cross(angularVelocity, r);

		float velocityAlongNormal = nVector2.Dot(contactVelocity, normal);
		if (velocityAlongNormal > 0.0f)
			return;

		float restitution = (-velocityAlongNormal < RestThreshold) ? 0.0f : storage.GetRestitution(index);
		float rCrossN = nVector2.Cross(r, normal);
		float denominator = invMass + (rCrossN * rCrossN) * invInertia;
		if (denominator <= Epsilon)
			return;

		float j = -(1.0f + restitution) * velocityAlongNormal / denominator;
		velocity += normal * (j * invMass);
		angularVelocity += rCrossN * j * invInertia;

		contactVelocity = velocity + nVector2.Cross(angularVelocity, r);
		nVector2 tangent = contactVelocity - normal * nVector2.Dot(contactVelocity, normal);
		float tangentLength = tangent.Length;

		if (tangentLength > 0.0001f)
		{
			tangent /= tangentLength;
			float rCrossT = nVector2.Cross(r, tangent);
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
