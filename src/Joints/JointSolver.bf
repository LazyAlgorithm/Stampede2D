using System;
using System.Collections;
using Stampede2D.Bodies;
using Stampede2D.Collision;
using Stampede2D.Globals;

namespace Stampede2D.Joints;

// Per-row bookkeeping for the NGS position pass and the publish phase.
// mode: 0 = rigid equality, 1 = rope max (pull only), 2 = rope min (push only),
// 3 = soft spring row (no NGS).
public struct JointRowInfo
{
	public int jointIndex;
	public uint8 mode;
	public float target;
	public bool positionSolve;
}

// Builds the shared ConstraintRow array for active joints, warm starts it, runs
// the sequential-impulse velocity and NGS position passes, then writes the
// accumulated impulses, reaction forces and break events back. Rows are grouped
// per joint and assembled in deterministic (JointType, jointIndex) order. The
// world colors each group together with the contact blocks and dispatches it
// like any other block, so a joint's rows always execute in order on one worker.
public class JointSolver
{
	const float Epsilon = 0.00001f;

	// NGS joint recovery. Matches the contact position solver's fraction/cap so
	// anchors converge at the same rate as contact penetration.
	const float JointPositionRecovery = 0.2f;
	const float MaxJointPositionCorrection = 0.2f;

	private List<ConstraintRow> rows = new .() ~ delete _;
	private List<JointRowInfo> rowInfos = new .() ~ delete _;

	// Per joint slot: first row index and row count of the current tick (-1 / 0
	// when the joint produced no rows, e.g. a slack rope).
	private List<int> rowStarts = new .() ~ delete _;
	private List<int> rowCounts = new .() ~ delete _;

	private List<int> assemblyOrder = new .() ~ delete _;

	// Non-owning references captured by Assemble(); the solve callbacks run on
	// worker threads and only read from them.
	private JointStorage joints;
	private BodyStorage storage;

	public int RowCount => rows.Count;

	public int GetRowStart(int jointIndex)
	{
		if (jointIndex < 0 || jointIndex >= rowStarts.Count)
			return -1;
		return rowStarts[jointIndex];
	}

	public int GetRowCount(int jointIndex)
	{
		if (jointIndex < 0 || jointIndex >= rowCounts.Count)
			return 0;
		return rowCounts[jointIndex];
	}

	// Clears last tick's rows and rebuilds them from the active, enabled joints.
	public void Assemble(BodyStorage storage, JointStorage joints, float deltaTime)
	{
		this.storage = storage;
		this.joints = joints;

		rows.Clear();
		rowInfos.Clear();
		assemblyOrder.Clear();

		rowStarts.Resize(joints.metas.Count);
		rowCounts.Resize(joints.metas.Count);
		for (int i = 0; i < joints.metas.Count; i++)
		{
			rowStarts[i] = -1;
			rowCounts[i] = 0;
		}

		for (int i = 0; i < joints.metas.Count; i++)
		{
			JointMeta meta = joints.metas[i];
			if (!meta.active || !meta.flags.HasFlag(.Enabled))
				continue;
			if (meta.type == .None)
				continue;
			assemblyOrder.Add(i);
		}

		// Deterministic (uint8)type, jointIndex order.
		for (int i = 1; i < assemblyOrder.Count; i++)
		{
			int value = assemblyOrder[i];
			int j = i - 1;
			while (j >= 0 && CompareJoints(joints.metas[assemblyOrder[j]], joints.metas[value]) > 0)
			{
				assemblyOrder[j + 1] = assemblyOrder[j];
				j--;
			}
			assemblyOrder[j + 1] = value;
		}

		for (int i = 0; i < assemblyOrder.Count; i++)
		{
			int jointIndex = assemblyOrder[i];
			rowStarts[jointIndex] = rows.Count;
			AssembleJoint(jointIndex, deltaTime);
			rowCounts[jointIndex] = rows.Count - rowStarts[jointIndex];
		}
	}

	private static int CompareJoints(JointMeta lhs, JointMeta rhs)
	{
		if ((uint8)lhs.type < (uint8)rhs.type)
			return -1;
		if ((uint8)lhs.type > (uint8)rhs.type)
			return 1;
		return 0;
	}

	private void AssembleJoint(int jointIndex, float deltaTime)
	{
		JointMeta meta = joints.metas[jointIndex];
		switch (meta.type)
		{
		case .Distance:
			AssembleDistance(jointIndex, meta, deltaTime);
		default:
			break;
		}
	}

	// Distance / Rope / Spring assembly: one linear row along the anchor axis.
	// Rigid joints solve the length error in NGS; rope rows are clamped so they
	// can only pull at maxLength or push at minLength; spring rows are soft and
	// skip NGS entirely.
	private void AssembleDistance(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.distanceJoints.Count)
			return;

		var joint = ref joints.distanceJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.impulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		nVector2 positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		nVector2 worldA = positionA + joint.localAnchorA.Rotate(rotationA);

		nVector2 worldB;
		if (hasBodyB)
			worldB = storage.positions[indexB] + joint.localAnchorB.Rotate(storage.rotations[indexB]);
		else
			worldB = joint.worldAnchorB;

		nVector2 delta = worldB - worldA;
		float length = delta.Length;
		nVector2 axis = length > Epsilon ? delta / length : .(0.0f, 1.0f);

		bool soft = meta.flags.HasFlag(.UseSpring) && joint.frequency > 0.0f;

		uint8 mode;
		float target;
		float lower = -float.MaxValue;
		float upper = float.MaxValue;
		bool positionSolve = true;

		if (soft)
		{
			mode = 3;
			target = joint.restLength;
			positionSolve = false;
		}
		else if (joint.maxLength - joint.minLength <= Epsilon)
		{
			// Rigid distance joint: exact equality at the rest length.
			mode = 0;
			target = joint.maxLength;
		}
		else if (length > joint.maxLength + PhysicsSettings.JointLinearSlop)
		{
			// Rope taut: pull only.
			mode = 1;
			target = joint.maxLength;
			upper = 0.0f;
		}
		else if (length < joint.minLength - PhysicsSettings.JointLinearSlop)
		{
			// Below the lower bound: push only.
			mode = 2;
			target = joint.minLength;
			lower = 0.0f;
		}
		else
		{
			// Slack rope: no constraint this tick.
			joint.impulse = 0.0f;
			return;
		}

		nVector2 rA = worldA - positionA;
		nVector2 rB = hasBodyB ? worldB - storage.positions[indexB] : .Zero;

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		float angularA = -nVector2.Cross(rA, axis);
		float angularB = hasBodyB ? nVector2.Cross(rB, axis) : 0.0f;

		float inverseK = invMassA + invMassB
			+ invInertiaA * angularA * angularA
			+ invInertiaB * angularB * angularB;
		if (inverseK <= Epsilon)
		{
			joint.impulse = 0.0f;
			return;
		}

		float bias = 0.0f;
		float gamma = 0.0f;
		if (soft)
		{
			float omega = PhysicsMath.TwoPi * joint.frequency;
			float invK = 1.0f / inverseK;
			float dampingTerm = 2.0f * invK * joint.dampingRatio * omega;
			float springTerm = invK * omega * omega;
			float gammaDenominator = deltaTime * (dampingTerm + deltaTime * springTerm);
			gamma = gammaDenominator != 0.0f ? 1.0f / gammaDenominator : 0.0f;
			float c = length - target;
			bias = c * deltaTime * springTerm * gamma;
			inverseK += gamma;
		}

		ConstraintRow row = .();
		row.indexA = indexA;
		row.indexB = hasBodyB ? indexB : -1;
		row.linearA = -axis;
		row.linearB = axis;
		row.angularA = angularA;
		row.angularB = angularB;
		row.effectiveMass = 1.0f / inverseK;
		row.bias = bias;
		row.gamma = gamma;
		row.lowerImpulse = lower;
		row.upperImpulse = upper;
		row.accumulatedImpulse = Math.Clamp(joint.impulse, lower, upper);

		JointRowInfo info = .();
		info.jointIndex = jointIndex;
		info.mode = mode;
		info.target = target;
		info.positionSolve = positionSolve;

		rows.Add(row);
		rowInfos.Add(info);
	}

	// Applies every row's cached impulse once before the first velocity pass.
	public void WarmStart(BodyStorage storage)
	{
		for (int i = 0; i < rows.Count; i++)
		{
			ConstraintRow row = rows[i];
			if (row.accumulatedImpulse != 0.0f)
				ApplyRowImpulse(storage, row, row.accumulatedImpulse);
		}
	}

	public void SolveVelocityRows(BodyStorage storage, int start, int count)
	{
		int end = start + count;
		if (end > rows.Count)
			end = rows.Count;
		for (int i = start; i < end; i++)
			SolveVelocityRow(storage, ref rows[i]);
	}

	private static void SolveVelocityRow(BodyStorage storage, ref ConstraintRow row)
	{
		float cdot = 0.0f;
		if (row.indexA >= 0)
		{
			cdot += nVector2.Dot(row.linearA, storage.velocities[row.indexA])
				+ row.angularA * storage.angularVelocities[row.indexA];
		}
		if (row.indexB >= 0)
		{
			cdot += nVector2.Dot(row.linearB, storage.velocities[row.indexB])
				+ row.angularB * storage.angularVelocities[row.indexB];
		}

		float delta = -row.effectiveMass * (cdot + row.bias + row.gamma * row.accumulatedImpulse);
		float newImpulse = Math.Clamp(row.accumulatedImpulse + delta, row.lowerImpulse, row.upperImpulse);
		float applied = newImpulse - row.accumulatedImpulse;
		row.accumulatedImpulse = newImpulse;
		ApplyRowImpulse(storage, row, applied);
	}

	private static void ApplyRowImpulse(BodyStorage storage, ConstraintRow row, float impulse)
	{
		if (row.indexA >= 0)
		{
			float invMass = storage.invMasses[row.indexA];
			float invInertia = storage.invInertias[row.indexA];
			if (invMass != 0.0f)
				storage.velocities[row.indexA] += row.linearA * (impulse * invMass);
			if (invInertia != 0.0f)
				storage.angularVelocities[row.indexA] += row.angularA * impulse * invInertia;
		}

		if (row.indexB >= 0)
		{
			float invMass = storage.invMasses[row.indexB];
			float invInertia = storage.invInertias[row.indexB];
			if (invMass != 0.0f)
				storage.velocities[row.indexB] += row.linearB * (impulse * invMass);
			if (invInertia != 0.0f)
				storage.angularVelocities[row.indexB] += row.angularB * impulse * invInertia;
		}
	}

	// NGS position pass. Anchors are recomputed from the current transforms;
	// rigid/rope rows remove the length error beyond JointLinearSlop while
	// spring rows are left entirely to the velocity solve.
	public void SolvePositionRows(BodyStorage storage, int start, int count)
	{
		if (joints == null)
			return;

		int end = start + count;
		if (end > rows.Count)
			end = rows.Count;

		for (int i = start; i < end; i++)
		{
			JointRowInfo info = rowInfos[i];
			if (!info.positionSolve)
				continue;

			ConstraintRow row = rows[i];
			if (row.indexA < 0)
				continue;

			JointMeta meta = joints.metas[info.jointIndex];
			if (meta.type != .Distance || meta.poolIndex < 0)
				continue;

			var joint = ref joints.distanceJoints[meta.poolIndex];

			int indexA;
			if (!storage.TryGetIndex(meta.bodyA, out indexA))
				continue;

			int indexB = -1;
			bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

			nVector2 positionA = storage.positions[indexA];
			float rotationA = storage.rotations[indexA];
			nVector2 worldA = positionA + joint.localAnchorA.Rotate(rotationA);

			nVector2 worldB;
			nVector2 positionB = .Zero;
			float rotationB = 0.0f;
			if (hasBodyB)
			{
				positionB = storage.positions[indexB];
				rotationB = storage.rotations[indexB];
				worldB = positionB + joint.localAnchorB.Rotate(rotationB);
			}
			else
				worldB = joint.worldAnchorB;

			nVector2 delta = worldB - worldA;
			float length = delta.Length;
			if (length <= Epsilon)
				continue;

			nVector2 axis = delta / length;
			float c = length - info.target;
			float slop = PhysicsSettings.JointLinearSlop;

			bool active;
			if (info.mode == 0)
				active = Math.Abs(c) > slop;
			else if (info.mode == 1)
				active = c > slop;
			else if (info.mode == 2)
				active = c < -slop;
			else
				active = false;
			if (!active)
				continue;

			float corrected = c > 0.0f ? c - slop : c + slop;

			nVector2 rA = worldA - positionA;
			nVector2 rB = hasBodyB ? worldB - positionB : .Zero;
			float invMassA = storage.invMasses[indexA];
			float invInertiaA = storage.invInertias[indexA];
			float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
			float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;
			float angularA = -nVector2.Cross(rA, axis);
			float angularB = hasBodyB ? nVector2.Cross(rB, axis) : 0.0f;

			float inverseK = invMassA + invMassB
				+ invInertiaA * angularA * angularA
				+ invInertiaB * angularB * angularB;
			if (inverseK <= Epsilon)
				continue;

			float correction = Math.Min(JointPositionRecovery * corrected, MaxJointPositionCorrection) / inverseK;

			if (invMassA != 0.0f)
				storage.positions[indexA] = positionA + axis * (correction * invMassA);
			if (invInertiaA != 0.0f)
				storage.rotations[indexA] = rotationA - angularA * correction * invInertiaA;

			if (hasBodyB)
			{
				if (invMassB != 0.0f)
					storage.positions[indexB] = positionB - axis * (correction * invMassB);
				if (invInertiaB != 0.0f)
					storage.rotations[indexB] = rotationB - angularB * correction * invInertiaB;
			}
		}
	}

	// Writes accumulated impulses back into the typed pools, evaluates reaction
	// force/torque and collects break events. Runs serially after the velocity
	// solve and is part of the deterministic publish phase.
	public void Publish(BodyStorage storage, JointStorage joints, float deltaTime, JointEventBuffer events)
	{
		for (int jointIndex = 0; jointIndex < joints.metas.Count; jointIndex++)
		{
			JointMeta meta = joints.metas[jointIndex];
			if (!meta.active)
				continue;

			bool hasRow = jointIndex < rowCounts.Count && rowCounts[jointIndex] > 0
				&& jointIndex < rowStarts.Count && rowStarts[jointIndex] >= 0;
			float impulse = hasRow ? rows[rowStarts[jointIndex]].accumulatedImpulse : 0.0f;

			if (meta.type == .Distance && meta.poolIndex >= 0 && meta.poolIndex < joints.distanceJoints.Count)
			{
				var joint = ref joints.distanceJoints[meta.poolIndex];
				joint.impulse = impulse;
				joint.reactionImpulse = impulse;
			}

			float force = (hasRow && deltaTime > 0.0f) ? Math.Abs(impulse) / deltaTime : 0.0f;
			float torque = 0.0f;
			meta.reactionForce = force;
			meta.reactionTorque = torque;

			if (meta.flags.HasFlag(.Breakable) && (force > meta.breakForce || torque > meta.breakTorque))
				events.Add(.((uint32)jointIndex, meta.generation), force, torque);

			joints.metas[jointIndex] = meta;
		}
	}

	public int GetBufferCapacity()
	{
		return rows.Capacity + rowInfos.Capacity + rowStarts.Capacity
			+ rowCounts.Capacity + assemblyOrder.Capacity;
	}
}
