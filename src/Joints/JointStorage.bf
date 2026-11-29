using System;
using System.Collections;
using Stampede2D.Bodies;
using Stampede2D.Globals;

namespace Stampede2D.Joints;

// Metadata shared by every joint type. Typed tuning data lives in the matching
// per-type pool (poolIndex), exactly like ShapeStorage. The two intrusive links
// place the joint in its bodyA and bodyB lists; BodyStorage.firstJointIndices
// stores the heads, so a joint between two bodies is reachable from either one.
public struct JointMeta
{
	public JointType type;
	public BodyId bodyA;
	public BodyId bodyB;              // Invalid = anchored to the world point
	public int poolIndex;
	public int nextJointIndexA;
	public int nextJointIndexB;
	public uint32 generation;
	public bool active;
	public JointFlags flags;
	public float breakForce;          // float.MaxValue = unbreakable
	public float breakTorque;
	public float reactionForce;       // |accumulated impulse| / dt, last tick
	public float reactionTorque;
}

// Deterministic joint storage: a shared JointMeta slot array plus one typed pool
// per joint type. Slots are reused through a LIFO free list; generations make
// stale JointIds harmless. All per-body relationships are maintained here so the
// broadphase (collideConnected), the wake pass and the sleep islands can walk
// them without touching the typed pools.
public class JointStorage
{
	public BodyStorage bodies;

	public List<JointMeta> metas = new .() ~ delete _;
	public List<DistanceJoint> distanceJoints = new .() ~ delete _;

	public List<int> freeMetas = new .() ~ delete _;
	public List<int> freeDistanceJoints = new .() ~ delete _;

	// Scratch list used by DestroyJointsOfBody, kept so body destruction does
	// not allocate in steady state.
	private List<int> destroyScratch = new .() ~ delete _;

	public this(BodyStorage bodies)
	{
		this.bodies = bodies;
	}

	public int SlotCount => metas.Count;

	public int GetActiveJointCount()
	{
		int count = 0;
		for (int i = 0; i < metas.Count; i++)
		{
			if (metas[i].active)
				count++;
		}
		return count;
	}

	public bool IsValid(JointId id)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return false;
		return metas[index].active && metas[index].generation == id.generation;
	}

	public bool TryGetMeta(JointId id, out int index)
	{
		index = (int)id.index;
		if (!IsValid(id))
			return false;
		return true;
	}

	// Reserves a slot with a fresh generation without activating it. Queued
	// CreateJoint commands carry this pre-assigned handle so lockstep peers agree
	// on the id before the joint exists.
	public JointId ReserveSlot()
	{
		int index;
		if (freeMetas.Count > 0)
			index = freeMetas.PopBack();
		else
		{
			index = metas.Count;
			JointMeta fresh = default;
			metas.Add(fresh);
		}

		JointMeta meta = default;
		meta.bodyA = BodyId.Invalid;
		meta.bodyB = BodyId.Invalid;
		meta.poolIndex = -1;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = metas[index].generation;
		meta.generation++;
		if (meta.generation == 0)
			meta.generation = 1;
		meta.type = .None;
		meta.active = false;
		metas[index] = meta;
		return .((uint32)index, meta.generation);
	}

	public JointId CreateDistanceJoint(DistanceJointDef def)
	{
		JointId id = ReserveSlot();
		ApplyCreateJoint(id, def);
		return id;
	}

	// Fills a previously reserved slot. Bad handles (invalid bodyA, stale id)
	// release the slot again and leave the storage unchanged.
	public void ApplyCreateJoint(JointId id, DistanceJointDef def)
	{
		int index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= metas.Count)
			return;
		if (metas[index].generation != id.generation)
			return;
		if (metas[index].active || metas[index].type != .None)
			return;

		int bodyIndexA;
		if (!bodies.TryGetIndex(def.bodyA, out bodyIndexA))
		{
			freeMetas.Add(index);
			return;
		}

		int bodyIndexB = -1;
		bool hasBodyB = bodies.TryGetIndex(def.bodyB, out bodyIndexB);
		if (hasBodyB && bodyIndexB == bodyIndexA)
		{
			// A joint between a body and itself is meaningless.
			freeMetas.Add(index);
			return;
		}

		nVector2 anchorA = bodies.positions[bodyIndexA]
			+ def.localAnchorA.Rotate(bodies.rotations[bodyIndexA]);
		nVector2 anchorB;
		if (hasBodyB)
			anchorB = bodies.positions[bodyIndexB] + def.localAnchorB.Rotate(bodies.rotations[bodyIndexB]);
		else
			anchorB = def.worldAnchorB;

		float anchorDistance = (anchorB - anchorA).Length;
		float restLength = def.restLength >= 0.0f ? def.restLength : anchorDistance;
		float minLength = restLength;
		float maxLength = restLength;
		if (def.hasLengthBounds)
		{
			minLength = def.minLength >= 0.0f ? def.minLength : 0.0f;
			maxLength = def.maxLength >= 0.0f ? def.maxLength : restLength;
			if (maxLength < minLength)
				maxLength = minLength;
		}

		int poolIndex = AllocateDistanceSlot();
		DistanceJoint joint = default;
		joint.localAnchorA = def.localAnchorA;
		joint.localAnchorB = def.localAnchorB;
		joint.worldAnchorB = def.worldAnchorB;
		joint.minLength = minLength;
		joint.maxLength = maxLength;
		joint.restLength = restLength;
		joint.frequency = def.frequency > 0.0f ? def.frequency : 0.0f;
		joint.dampingRatio = def.dampingRatio;
		distanceJoints[poolIndex] = joint;

		JointFlags flags = .Enabled;
		if (def.collideConnected)
			flags = flags | .CollideConnected;
		if (def.useSpring && def.frequency > 0.0f)
			flags = flags | .UseSpring;
		if (def.breakable)
			flags = flags | .Breakable;
		if (!hasBodyB)
			flags = flags | .IsWorldAnchor;
		if (!def.enabled)
			flags = (JointFlags)((uint16)flags & ~(uint16)JointFlags.Enabled);

		JointMeta meta = default;
		meta.type = .Distance;
		meta.bodyA = def.bodyA;
		meta.bodyB = hasBodyB ? def.bodyB : BodyId.Invalid;
		meta.poolIndex = poolIndex;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.generation = id.generation;
		meta.active = true;
		meta.flags = flags;
		meta.breakForce = def.breakable ? def.breakForce : float.MaxValue;
		meta.breakTorque = def.breakable ? def.breakTorque : float.MaxValue;
		metas[index] = meta;

		AttachToChain(index, bodyIndexA);
		if (hasBodyB)
			AttachToChain(index, bodyIndexB);
	}

	public bool Destroy(JointId id)
	{
		int index;
		if (!TryGetMeta(id, out index))
			return false;

		JointMeta meta = metas[index];
		int bodyIndexA = (int)meta.bodyA.index;
		DetachFromChain(index, bodyIndexA);
		if (meta.bodyB.IsValid)
			DetachFromChain(index, (int)meta.bodyB.index);

		if (meta.type == .Distance && meta.poolIndex >= 0)
		{
			freeDistanceJoints.Add(meta.poolIndex);
			meta.poolIndex = -1;
		}

		meta.type = .None;
		meta.active = false;
		meta.bodyA = BodyId.Invalid;
		meta.bodyB = BodyId.Invalid;
		meta.nextJointIndexA = -1;
		meta.nextJointIndexB = -1;
		meta.flags = .None;
		meta.reactionForce = 0.0f;
		meta.reactionTorque = 0.0f;
		metas[index] = meta;
		freeMetas.Add(index);
		return true;
	}

	// Removes every joint attached to the body. Called by the world before the
	// body slot is freed so a reused slot never inherits stale joint edges.
	public void DestroyJointsOfBody(BodyId body)
	{
		destroyScratch.Clear();
		for (int i = 0; i < metas.Count; i++)
		{
			if (!metas[i].active)
				continue;
			if (metas[i].bodyA == body || (metas[i].bodyB.IsValid && metas[i].bodyB == body))
				destroyScratch.Add(i);
		}

		for (int i = 0; i < destroyScratch.Count; i++)
		{
			int index = destroyScratch[i];
			Destroy(.((uint32)index, metas[index].generation));
		}
	}

	public bool SetEnabled(JointId id, bool enabled)
	{
		int index;
		if (!TryGetMeta(id, out index))
			return false;

		if (enabled)
			metas[index].flags = metas[index].flags | .Enabled;
		else
			metas[index].flags = (JointFlags)((uint16)metas[index].flags & ~(uint16)JointFlags.Enabled);
		return true;
	}

	public bool SetBreakThresholds(JointId id, float force, float torque)
	{
		int index;
		if (!TryGetMeta(id, out index))
			return false;

		metas[index].breakForce = force;
		metas[index].breakTorque = torque;
		if (force < float.MaxValue || torque < float.MaxValue)
			metas[index].flags = metas[index].flags | .Breakable;
		return true;
	}

	public bool TryGetDistanceJoint(JointId id, out DistanceJoint joint)
	{
		int index;
		if (!TryGetMeta(id, out index) || metas[index].type != .Distance || metas[index].poolIndex < 0)
		{
			joint = default;
			return false;
		}

		joint = distanceJoints[metas[index].poolIndex];
		return true;
	}

	// collideConnected broadphase rejection. Walks one body's intrusive list in
	// ascending JointId order and drops the pair as soon as an enabled joint
	// without CollideConnected connects the two bodies.
	public bool SuppressesContact(int indexA, int indexB)
	{
		if (indexA < 0 || indexA >= bodies.firstJointIndices.Count)
			return false;

		int jointIndex = bodies.firstJointIndices[indexA];
		while (jointIndex >= 0 && jointIndex < metas.Count)
		{
			JointMeta meta = metas[jointIndex];
			int next = NextLink(jointIndex, indexA);
			if (meta.active && meta.flags.HasFlag(.Enabled) && !meta.flags.HasFlag(.CollideConnected))
			{
				int other = -1;
				if ((int)meta.bodyA.index == indexA)
				{
					if (meta.bodyB.IsValid)
						other = (int)meta.bodyB.index;
				}
				else if (meta.bodyB.IsValid && (int)meta.bodyB.index == indexA)
					other = (int)meta.bodyA.index;

				if (other == indexB)
					return true;
			}

			jointIndex = next;
		}
		return false;
	}

	// Body-list traversal for PhysicsWorld (wake propagation / sleep islands).
	public int FirstJoint(int bodyIndex)
	{
		if (bodyIndex < 0 || bodyIndex >= bodies.firstJointIndices.Count)
			return -1;
		return bodies.firstJointIndices[bodyIndex];
	}

	public int NextJoint(int jointIndex, int bodyIndex)
	{
		if (jointIndex < 0 || jointIndex >= metas.Count)
			return -1;
		return NextLink(jointIndex, bodyIndex);
	}

	public int GetBufferCapacity()
	{
		return metas.Capacity + distanceJoints.Capacity + freeMetas.Capacity
			+ freeDistanceJoints.Capacity + destroyScratch.Capacity;
	}

	private int AllocateDistanceSlot()
	{
		int poolIndex;
		if (freeDistanceJoints.Count > 0)
			poolIndex = freeDistanceJoints.PopBack();
		else
		{
			poolIndex = distanceJoints.Count;
			DistanceJoint fresh = default;
			distanceJoints.Add(fresh);
		}

		DistanceJoint joint = default;
		distanceJoints[poolIndex] = joint;
		return poolIndex;
	}

	private int NextLink(int jointIndex, int bodyIndex)
	{
		JointMeta meta = metas[jointIndex];
		if ((int)meta.bodyA.index == bodyIndex)
			return meta.nextJointIndexA;
		return meta.nextJointIndexB;
	}

	private void SetNextLink(int jointIndex, int bodyIndex, int next)
	{
		if ((int)metas[jointIndex].bodyA.index == bodyIndex)
			metas[jointIndex].nextJointIndexA = next;
		else
			metas[jointIndex].nextJointIndexB = next;
	}

	// Sorted (ascending joint index) insertion keeps every body list in
	// deterministic JointId order regardless of free-list reuse.
	private void AttachToChain(int jointIndex, int bodyIndex)
	{
		if (bodyIndex < 0 || bodyIndex >= bodies.firstJointIndices.Count)
			return;

		int head = bodies.firstJointIndices[bodyIndex];
		if (head < 0 || head > jointIndex)
		{
			SetNextLink(jointIndex, bodyIndex, head);
			bodies.firstJointIndices[bodyIndex] = jointIndex;
			return;
		}

		int previous = head;
		while (true)
		{
			int next = NextLink(previous, bodyIndex);
			if (next < 0 || next > jointIndex)
			{
				SetNextLink(previous, bodyIndex, jointIndex);
				SetNextLink(jointIndex, bodyIndex, next);
				return;
			}
			previous = next;
		}
	}

	private void DetachFromChain(int jointIndex, int bodyIndex)
	{
		if (bodyIndex < 0 || bodyIndex >= bodies.firstJointIndices.Count)
			return;

		int head = bodies.firstJointIndices[bodyIndex];
		if (head < 0)
			return;

		if (head == jointIndex)
		{
			bodies.firstJointIndices[bodyIndex] = NextLink(jointIndex, bodyIndex);
			return;
		}

		int previous = head;
		while (previous >= 0)
		{
			int next = NextLink(previous, bodyIndex);
			if (next == jointIndex)
			{
				SetNextLink(previous, bodyIndex, NextLink(jointIndex, bodyIndex));
				return;
			}
			previous = next;
		}
	}
}
