using System;
using System.Collections;
using Stampede2D.Bodies;
using Stampede2D.Collision;
using Stampede2D.Globals;

namespace Stampede2D.Joints;

// Per-row bookkeeping for the NGS position pass and the publish phase.
// For Distance rows mode is: 0 = rigid equality, 1 = rope max (pull only),
// 2 = rope min (push only), 3 = soft spring row (no NGS). For Revolute rows the
// same field carries the row role (point X/Y, lower/upper limit, motor) and for
// Mouse rows it carries the soft axis (X/Y).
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

	// Row roles carried by JointRowInfo.mode for the non-distance types.
	const uint8 RolePointX = 0;
	const uint8 RolePointY = 1;
	const uint8 RoleLimitLower = 2;
	const uint8 RoleLimitUpper = 3;
	const uint8 RoleMotor = 4;
	const uint8 RoleSpring = 5;

	const uint8 MouseRowX = 0;
	const uint8 MouseRowY = 1;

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
		case .Revolute:
			AssembleRevolute(jointIndex, meta, deltaTime);
		case .Mouse:
			AssembleMouse(jointIndex, meta, deltaTime);
		case .DampedRotarySpring:
			AssembleDampedRotarySpring(jointIndex, meta, deltaTime);
		case .RotaryLimit:
			AssembleRotaryLimit(jointIndex, meta, deltaTime);
		case .SimpleMotor:
			AssembleSimpleMotor(jointIndex, meta, deltaTime);
		default:
			break;
		}
	}

	// Box2D soft-constraint coefficients shared by every spring-style row: the
	// natural frequency in radians (omega = 2*pi*f), the damping and spring terms
	// scaled by the row's inverse mass, and the resulting gamma/bias. Adding gamma
	// to the row's inverse K softens it exactly as Box2D's b2Softness does.
	private static void ComputeSoftRow(float deltaTime, float inverseK, float frequency, float dampingRatio, float error, out float gamma, out float bias)
	{
		float omega = PhysicsMath.TwoPi * frequency;
		float invK = 1.0f / inverseK;
		float dampingTerm = 2.0f * invK * dampingRatio * omega;
		float springTerm = invK * omega * omega;
		float gammaDenominator = deltaTime * (dampingTerm + deltaTime * springTerm);
		gamma = gammaDenominator != 0.0f ? 1.0f / gammaDenominator : 0.0f;
		bias = error * deltaTime * springTerm * gamma;
	}

	// Appends one row plus its bookkeeping. Keeping this in one place guarantees
	// rows and rowInfos stay index-aligned for the position pass and publish.
	private void AddRow(ConstraintRow row, int jointIndex, uint8 role, float target, bool positionSolve)
	{
		rows.Add(row);
		JointRowInfo info = .();
		info.jointIndex = jointIndex;
		info.mode = role;
		info.target = target;
		info.positionSolve = positionSolve;
		rowInfos.Add(info);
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
			ComputeSoftRow(deltaTime, inverseK, joint.frequency, joint.dampingRatio, length - target, out gamma, out bias);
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

	// Revolute assembly: two point rows keeping the anchors coincident, an
	// optional active-set angle-limit row, and an optional motor row capped by
	// maxMotorTorque * dt. The limit row is selected from the current angle with
	// an angular-slop margin to avoid chattering at a bound; soft limits use a
	// spring bias/gamma and skip NGS.
	private void AssembleRevolute(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.revoluteJoints.Count)
			return;

		var joint = ref joints.revoluteJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.pointImpulse = .Zero;
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
			joint.motorImpulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		nVector2 positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		nVector2 worldA = positionA + joint.localAnchorA.Rotate(rotationA);

		nVector2 positionB = .Zero;
		float rotationB = 0.0f;
		nVector2 worldB;
		if (hasBodyB)
		{
			positionB = storage.positions[indexB];
			rotationB = storage.rotations[indexB];
			worldB = positionB + joint.localAnchorB.Rotate(rotationB);
		}
		else
			worldB = joint.worldAnchorB;

		nVector2 rA = worldA - positionA;
		nVector2 rB = hasBodyB ? worldB - positionB : .Zero;

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		float k11 = invMassA + invMassB + invInertiaA * rA.y * rA.y + invInertiaB * rB.y * rB.y;
		float k22 = invMassA + invMassB + invInertiaA * rA.x * rA.x + invInertiaB * rB.x * rB.x;

		// Point row X.
		ConstraintRow rowX = .();
		rowX.indexA = indexA;
		rowX.indexB = hasBodyB ? indexB : -1;
		rowX.linearA = .(-1.0f, 0.0f);
		rowX.linearB = .(1.0f, 0.0f);
		rowX.angularA = rA.y;
		rowX.angularB = -rB.y;
		rowX.effectiveMass = k11 > Epsilon ? 1.0f / k11 : 0.0f;
		rowX.lowerImpulse = -float.MaxValue;
		rowX.upperImpulse = float.MaxValue;
		rowX.accumulatedImpulse = rowX.effectiveMass > 0.0f ? joint.pointImpulse.x : 0.0f;
		AddRow(rowX, jointIndex, RolePointX, 0.0f, true);

		// Point row Y.
		ConstraintRow rowY = .();
		rowY.indexA = indexA;
		rowY.indexB = hasBodyB ? indexB : -1;
		rowY.linearA = .(0.0f, -1.0f);
		rowY.linearB = .(0.0f, 1.0f);
		rowY.angularA = -rA.x;
		rowY.angularB = rB.x;
		rowY.effectiveMass = k22 > Epsilon ? 1.0f / k22 : 0.0f;
		rowY.lowerImpulse = -float.MaxValue;
		rowY.upperImpulse = float.MaxValue;
		rowY.accumulatedImpulse = rowY.effectiveMass > 0.0f ? joint.pointImpulse.y : 0.0f;
		AddRow(rowY, jointIndex, RolePointY, 0.0f, true);

		float angularMass = invInertiaA + invInertiaB;
		float angle = hasBodyB
			? rotationB - rotationA - joint.referenceAngle
			: rotationA - joint.referenceAngle;

		bool useLimit = meta.flags.HasFlag(.EnableLimit);
		bool softLimit = joint.frequency > 0.0f;

		if (useLimit && angularMass > Epsilon)
		{
			float slop = PhysicsSettings.JointAngularSlop;
			bool isLower = softLimit
				? angle < joint.lowerAngle
				: angle <= joint.lowerAngle + slop;
			bool isUpper = !isLower && (softLimit
				? angle > joint.upperAngle
				: angle >= joint.upperAngle - slop);

			if (isLower || isUpper)
			{
				float target = isLower ? joint.lowerAngle : joint.upperAngle;
				float c = angle - target;
				float inverseK = angularMass;
				float bias = 0.0f;
				float gamma = 0.0f;

				if (softLimit)
				{
					ComputeSoftRow(deltaTime, inverseK, joint.frequency, joint.dampingRatio, c, out gamma, out bias);
					inverseK += gamma;
				}

				ConstraintRow row = .();
				row.indexA = indexA;
				row.indexB = hasBodyB ? indexB : -1;
				row.angularA = hasBodyB ? -1.0f : 1.0f;
				row.angularB = hasBodyB ? 1.0f : 0.0f;
				row.effectiveMass = 1.0f / inverseK;
				row.bias = bias;
				row.gamma = gamma;
				row.lowerImpulse = isLower ? 0.0f : -float.MaxValue;
				row.upperImpulse = isLower ? float.MaxValue : 0.0f;

				float accumulated = isLower ? joint.lowerImpulse : joint.upperImpulse;
				row.accumulatedImpulse = Math.Clamp(accumulated, row.lowerImpulse, row.upperImpulse);

				AddRow(row, jointIndex, isLower ? RoleLimitLower : RoleLimitUpper, target, !softLimit);
			}
			else
			{
				joint.lowerImpulse = 0.0f;
				joint.upperImpulse = 0.0f;
			}
		}
		else
		{
			// Disabled limits must not warm-start stale impulses when re-enabled.
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
		}

		bool useMotor = meta.flags.HasFlag(.EnableMotor) && joint.maxMotorTorque > 0.0f;
		if (useMotor && angularMass > Epsilon)
		{
			float maxImpulse = joint.maxMotorTorque * deltaTime;
			ConstraintRow row = .();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.angularA = hasBodyB ? -1.0f : 1.0f;
			row.angularB = hasBodyB ? 1.0f : 0.0f;
			row.effectiveMass = 1.0f / angularMass;
			row.bias = -joint.motorSpeed;
			row.lowerImpulse = -maxImpulse;
			row.upperImpulse = maxImpulse;
			row.accumulatedImpulse = Math.Clamp(joint.motorImpulse, -maxImpulse, maxImpulse);
			AddRow(row, jointIndex, RoleMotor, joint.motorSpeed, false);
		}
		else
			joint.motorImpulse = 0.0f;
	}

	// Mouse assembly: two independent soft rows pulling the body-local anchor to
	// the world target. Each row is force-capped at maxForce * dt and skipped by
	// NGS; the spring frequency/damping produce the Box2D-style gamma/bias.
	private void AssembleMouse(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.mouseJoints.Count)
			return;

		var joint = ref joints.mouseJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.pointImpulse = .Zero;
			return;
		}

		nVector2 positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		nVector2 worldA = positionA + joint.localAnchorA.Rotate(rotationA);
		nVector2 rA = worldA - positionA;

		nVector2 delta = joint.target - worldA;
		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float maxImpulse = joint.maxForce * deltaTime;

		AssembleMouseAxis(jointIndex, indexA, rA, delta, .(1.0f, 0.0f), invMassA, invInertiaA, ref joint, deltaTime, maxImpulse, MouseRowX);
		AssembleMouseAxis(jointIndex, indexA, rA, delta, .(0.0f, 1.0f), invMassA, invInertiaA, ref joint, deltaTime, maxImpulse, MouseRowY);
	}

	private void AssembleMouseAxis(int jointIndex, int indexA, nVector2 rA, nVector2 delta, nVector2 axis, float invMassA, float invInertiaA, ref MouseJoint joint, float deltaTime, float maxImpulse, uint8 role)
	{
		float angularA = -nVector2.Cross(rA, axis);
		float inverseK = invMassA + invInertiaA * angularA * angularA;
		if (inverseK <= Epsilon)
			return;

		float gamma;
		float bias;
		ComputeSoftRow(deltaTime, inverseK, joint.frequency, joint.dampingRatio, nVector2.Dot(delta, axis), out gamma, out bias);
		inverseK += gamma;

		ConstraintRow row = .();
		row.indexA = indexA;
		row.indexB = -1;
		row.linearA = -axis;
		row.angularA = angularA;
		row.effectiveMass = 1.0f / inverseK;
		row.bias = bias;
		row.gamma = gamma;
		row.lowerImpulse = -maxImpulse;
		row.upperImpulse = maxImpulse;
		float accumulated = role == MouseRowX ? joint.pointImpulse.x : joint.pointImpulse.y;
		row.accumulatedImpulse = Math.Clamp(accumulated, row.lowerImpulse, row.upperImpulse);
		AddRow(row, jointIndex, role, 0.0f, false);
	}

	// DampedRotarySpring assembly: one soft angular row whose error is the
	// relative angle displacement past restAngle. The row drives relative angular
	// velocity and is skipped by NGS; Box2D's gamma/bias give the requested
	// frequency and damping ratio.
	private void AssembleDampedRotarySpring(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.auxJoints.Count)
			return;

		var joint = ref joints.auxJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.springImpulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		float angularMass = storage.invInertias[indexA]
			+ (hasBodyB ? storage.invInertias[indexB] : 0.0f);
		if (joint.frequency <= 0.0f || angularMass <= Epsilon)
		{
			joint.springImpulse = 0.0f;
			return;
		}

		float relativeAngle = hasBodyB
			? storage.rotations[indexB] - storage.rotations[indexA]
			: storage.rotations[indexA];
		float error = relativeAngle - joint.referenceAngle - joint.restAngle;

		float inverseK = angularMass;
		float gamma;
		float bias;
		ComputeSoftRow(deltaTime, inverseK, joint.frequency, joint.dampingRatio, error, out gamma, out bias);
		inverseK += gamma;

		ConstraintRow row = .();
		row.indexA = indexA;
		row.indexB = hasBodyB ? indexB : -1;
		row.angularA = hasBodyB ? -1.0f : 1.0f;
		row.angularB = hasBodyB ? 1.0f : 0.0f;
		row.effectiveMass = 1.0f / inverseK;
		row.bias = bias;
		row.gamma = gamma;
		row.lowerImpulse = -float.MaxValue;
		row.upperImpulse = float.MaxValue;
		row.accumulatedImpulse = joint.springImpulse;
		AddRow(row, jointIndex, RoleSpring, joint.restAngle, false);
	}

	// RotaryLimit assembly: one hard angular row selected from the current
	// relative angle, with an angular-slop active set so the bound does not
	// chatter. There is no anchor row; NGS corrects the angle when the row is
	// active.
	private void AssembleRotaryLimit(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.auxJoints.Count)
			return;

		var joint = ref joints.auxJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		float angularMass = storage.invInertias[indexA]
			+ (hasBodyB ? storage.invInertias[indexB] : 0.0f);
		if (!meta.flags.HasFlag(.EnableLimit) || angularMass <= Epsilon)
		{
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
			return;
		}

		float relativeAngle = hasBodyB
			? storage.rotations[indexB] - storage.rotations[indexA]
			: storage.rotations[indexA];
		float angle = relativeAngle - joint.referenceAngle;

		float slop = PhysicsSettings.JointAngularSlop;
		bool isLower = angle <= joint.lowerAngle + slop;
		bool isUpper = !isLower && angle >= joint.upperAngle - slop;
		if (!isLower && !isUpper)
		{
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
			return;
		}

		float target = isLower ? joint.lowerAngle : joint.upperAngle;
		ConstraintRow row = .();
		row.indexA = indexA;
		row.indexB = hasBodyB ? indexB : -1;
		row.angularA = hasBodyB ? -1.0f : 1.0f;
		row.angularB = hasBodyB ? 1.0f : 0.0f;
		row.effectiveMass = 1.0f / angularMass;
		row.lowerImpulse = isLower ? 0.0f : -float.MaxValue;
		row.upperImpulse = isLower ? float.MaxValue : 0.0f;

		float accumulated = isLower ? joint.lowerImpulse : joint.upperImpulse;
		row.accumulatedImpulse = Math.Clamp(accumulated, row.lowerImpulse, row.upperImpulse);

		AddRow(row, jointIndex, isLower ? RoleLimitLower : RoleLimitUpper, target, true);
	}

	// SimpleMotor assembly: one angular row driving the relative angular
	// velocity to motorSpeed. The per-tick impulse is capped at
	// maxMotorTorque * dt, so the motor can never exceed its torque budget.
	private void AssembleSimpleMotor(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.auxJoints.Count)
			return;

		var joint = ref joints.auxJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.motorImpulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		float angularMass = storage.invInertias[indexA]
			+ (hasBodyB ? storage.invInertias[indexB] : 0.0f);
		if (!meta.flags.HasFlag(.EnableMotor) || joint.maxMotorTorque <= 0.0f || angularMass <= Epsilon)
		{
			joint.motorImpulse = 0.0f;
			return;
		}

		float maxImpulse = joint.maxMotorTorque * deltaTime;
		ConstraintRow row = .();
		row.indexA = indexA;
		row.indexB = hasBodyB ? indexB : -1;
		row.angularA = hasBodyB ? -1.0f : 1.0f;
		row.angularB = hasBodyB ? 1.0f : 0.0f;
		row.effectiveMass = 1.0f / angularMass;
		row.bias = -joint.motorSpeed;
		row.lowerImpulse = -maxImpulse;
		row.upperImpulse = maxImpulse;
		row.accumulatedImpulse = Math.Clamp(joint.motorImpulse, -maxImpulse, maxImpulse);
		AddRow(row, jointIndex, RoleMotor, joint.motorSpeed, false);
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
			if (meta.poolIndex < 0)
				continue;

			if (meta.type == .Revolute)
			{
				// One correction per joint, triggered by its first (point) row.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolveRevolutePosition(storage, meta);
				continue;
			}

			if (meta.type == .RotaryLimit)
			{
				// One angular correction per joint, triggered by its only row.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolveRotaryLimitPosition(storage, meta);
				continue;
			}

			if (meta.type != .Distance)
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

	// NGS position correction for a Revolute joint: one 2x2 point correction that
	// makes the anchors coincident, followed by a hard angle-limit correction.
	// Soft limits are velocity-only and therefore skip this pass.
	private void SolveRevolutePosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.revoluteJoints.Count)
			return;

		var joint = ref joints.revoluteJoints[meta.poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return;

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		nVector2 positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		nVector2 worldA = positionA + joint.localAnchorA.Rotate(rotationA);

		nVector2 positionB = .Zero;
		float rotationB = 0.0f;
		nVector2 worldB;
		if (hasBodyB)
		{
			positionB = storage.positions[indexB];
			rotationB = storage.rotations[indexB];
			worldB = positionB + joint.localAnchorB.Rotate(rotationB);
		}
		else
			worldB = joint.worldAnchorB;

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		nVector2 error = worldB - worldA;
		float length = error.Length;
		float slop = PhysicsSettings.JointLinearSlop;

		if (length > slop)
		{
			float corrected = length - slop;
			if (corrected > MaxJointPositionCorrection)
				corrected = MaxJointPositionCorrection;
			nVector2 correction = error * (corrected * JointPositionRecovery / length);

			nVector2 rA = worldA - positionA;
			nVector2 rB = hasBodyB ? worldB - positionB : .Zero;

			float k11 = invMassA + invMassB + invInertiaA * rA.y * rA.y + invInertiaB * rB.y * rB.y;
			float k22 = invMassA + invMassB + invInertiaA * rA.x * rA.x + invInertiaB * rB.x * rB.x;
			float k12 = -invInertiaA * rA.x * rA.y - invInertiaB * rB.x * rB.y;
			float det = k11 * k22 - k12 * k12;

			if (Math.Abs(det) > Epsilon)
			{
				float impulseX = -(k22 * correction.x - k12 * correction.y) / det;
				float impulseY = -(-k12 * correction.x + k11 * correction.y) / det;
				nVector2 impulse = .(impulseX, impulseY);

				if (invMassA != 0.0f)
					storage.positions[indexA] = positionA - impulse * invMassA;
				if (invInertiaA != 0.0f)
					storage.rotations[indexA] = rotationA - nVector2.Cross(rA, impulse) * invInertiaA;

				if (hasBodyB)
				{
					if (invMassB != 0.0f)
						storage.positions[indexB] = positionB + impulse * invMassB;
					if (invInertiaB != 0.0f)
						storage.rotations[indexB] = rotationB + nVector2.Cross(rB, impulse) * invInertiaB;
				}
			}
		}

		if (!meta.flags.HasFlag(.EnableLimit) || joint.frequency > 0.0f)
			return;

		float currentRotationA = storage.rotations[indexA];
		float currentRotationB = hasBodyB ? storage.rotations[indexB] : 0.0f;
		float angle = hasBodyB
			? currentRotationB - currentRotationA - joint.referenceAngle
			: currentRotationA - joint.referenceAngle;

		float angularSlop = PhysicsSettings.JointAngularSlop;
		float positionDelta = 0.0f;
		if (angle < joint.lowerAngle - angularSlop)
			positionDelta = -((angle - joint.lowerAngle) + angularSlop) * JointPositionRecovery;
		else if (angle > joint.upperAngle + angularSlop)
			positionDelta = -((angle - joint.upperAngle) - angularSlop) * JointPositionRecovery;
		else
			return;

		if (positionDelta > MaxJointPositionCorrection)
			positionDelta = MaxJointPositionCorrection;
		else if (positionDelta < -MaxJointPositionCorrection)
			positionDelta = -MaxJointPositionCorrection;

		if (hasBodyB)
		{
			float angularMass = invInertiaA + invInertiaB;
			if (angularMass <= Epsilon)
				return;
			float lambda = positionDelta / angularMass;
			if (invInertiaA != 0.0f)
				storage.rotations[indexA] = currentRotationA - lambda * invInertiaA;
			if (invInertiaB != 0.0f)
				storage.rotations[indexB] = currentRotationB + lambda * invInertiaB;
		}
		else if (invInertiaA != 0.0f)
			storage.rotations[indexA] = currentRotationA + positionDelta;
	}

	// NGS position correction for a RotaryLimit: remove the angle error beyond
	// JointAngularSlop and distribute it by inverse inertia. World-anchored
	// joints rotate body A directly.
	private void SolveRotaryLimitPosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.auxJoints.Count)
			return;
		if (!meta.flags.HasFlag(.EnableLimit))
			return;

		var joint = ref joints.auxJoints[meta.poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return;

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		float currentRotationA = storage.rotations[indexA];
		float currentRotationB = hasBodyB ? storage.rotations[indexB] : 0.0f;
		float relativeAngle = hasBodyB ? currentRotationB - currentRotationA : currentRotationA;
		float angle = relativeAngle - joint.referenceAngle;

		float angularSlop = PhysicsSettings.JointAngularSlop;
		float positionDelta = 0.0f;
		if (angle < joint.lowerAngle - angularSlop)
			positionDelta = -((angle - joint.lowerAngle) + angularSlop) * JointPositionRecovery;
		else if (angle > joint.upperAngle + angularSlop)
			positionDelta = -((angle - joint.upperAngle) - angularSlop) * JointPositionRecovery;
		else
			return;

		if (positionDelta > MaxJointPositionCorrection)
			positionDelta = MaxJointPositionCorrection;
		else if (positionDelta < -MaxJointPositionCorrection)
			positionDelta = -MaxJointPositionCorrection;

		if (hasBodyB)
		{
			float angularMass = storage.invInertias[indexA] + storage.invInertias[indexB];
			if (angularMass <= Epsilon)
				return;
			float lambda = positionDelta / angularMass;
			if (storage.invInertias[indexA] != 0.0f)
				storage.rotations[indexA] = currentRotationA - lambda * storage.invInertias[indexA];
			if (storage.invInertias[indexB] != 0.0f)
				storage.rotations[indexB] = currentRotationB + lambda * storage.invInertias[indexB];
		}
		else if (storage.invInertias[indexA] != 0.0f)
			storage.rotations[indexA] = currentRotationA + positionDelta;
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

			float force = (hasRow && deltaTime > 0.0f) ? Math.Abs(impulse) / deltaTime : 0.0f;
			float torque = 0.0f;

			if (meta.type == .Distance && meta.poolIndex >= 0 && meta.poolIndex < joints.distanceJoints.Count)
			{
				var joint = ref joints.distanceJoints[meta.poolIndex];
				joint.impulse = impulse;
				joint.reactionImpulse = impulse;
			}
			else if (meta.type == .Revolute && meta.poolIndex >= 0 && meta.poolIndex < joints.revoluteJoints.Count)
			{
				var joint = ref joints.revoluteJoints[meta.poolIndex];
				nVector2 pointImpulse = .Zero;
				float lowerImpulse = 0.0f;
				float upperImpulse = 0.0f;
				float motorImpulse = 0.0f;

				if (hasRow)
				{
					int rowStart = rowStarts[jointIndex];
					int rowEnd = rowStart + rowCounts[jointIndex];
					if (rowEnd > rows.Count)
						rowEnd = rows.Count;
					for (int r = rowStart; r < rowEnd; r++)
					{
						uint8 role = rowInfos[r].mode;
						float accumulated = rows[r].accumulatedImpulse;
						switch (role)
						{
						case RolePointX:
							pointImpulse.x = accumulated;
						case RolePointY:
							pointImpulse.y = accumulated;
						case RoleLimitLower:
							lowerImpulse = accumulated;
						case RoleLimitUpper:
							upperImpulse = accumulated;
						case RoleMotor:
							motorImpulse = accumulated;
						default:
							break;
						}
					}
				}

				joint.pointImpulse = pointImpulse;
				joint.lowerImpulse = lowerImpulse;
				joint.upperImpulse = upperImpulse;
				joint.motorImpulse = motorImpulse;
				joint.reactionImpulse = pointImpulse.Length;
				joint.reactionTorqueImpulse = Math.Abs(lowerImpulse) + Math.Abs(upperImpulse) + Math.Abs(motorImpulse);

				if (deltaTime > 0.0f)
				{
					force = joint.reactionImpulse / deltaTime;
					torque = joint.reactionTorqueImpulse / deltaTime;
				}
				else
				{
					force = 0.0f;
					torque = 0.0f;
				}
			}
			else if (meta.type == .Mouse && meta.poolIndex >= 0 && meta.poolIndex < joints.mouseJoints.Count)
			{
				var joint = ref joints.mouseJoints[meta.poolIndex];
				nVector2 pointImpulse = .Zero;

				if (hasRow)
				{
					int rowStart = rowStarts[jointIndex];
					int rowEnd = rowStart + rowCounts[jointIndex];
					if (rowEnd > rows.Count)
						rowEnd = rows.Count;
					for (int r = rowStart; r < rowEnd; r++)
					{
						if (rowInfos[r].mode == MouseRowX)
							pointImpulse.x = rows[r].accumulatedImpulse;
						else
							pointImpulse.y = rows[r].accumulatedImpulse;
					}
				}

				joint.pointImpulse = pointImpulse;
				joint.reactionImpulse = pointImpulse.Length;
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = 0.0f;
			}
			else if ((meta.type == .DampedRotarySpring || meta.type == .RotaryLimit || meta.type == .SimpleMotor)
				&& meta.poolIndex >= 0 && meta.poolIndex < joints.auxJoints.Count)
			{
				var joint = ref joints.auxJoints[meta.poolIndex];
				float springImpulse = 0.0f;
				float lowerImpulse = 0.0f;
				float upperImpulse = 0.0f;
				float motorImpulse = 0.0f;

				if (hasRow)
				{
					int rowStart = rowStarts[jointIndex];
					int rowEnd = rowStart + rowCounts[jointIndex];
					if (rowEnd > rows.Count)
						rowEnd = rows.Count;
					for (int r = rowStart; r < rowEnd; r++)
					{
						float accumulated = rows[r].accumulatedImpulse;
						switch (rowInfos[r].mode)
						{
						case RoleSpring:
							springImpulse = accumulated;
						case RoleLimitLower:
							lowerImpulse = accumulated;
						case RoleLimitUpper:
							upperImpulse = accumulated;
						case RoleMotor:
							motorImpulse = accumulated;
						default:
							break;
						}
					}
				}

				switch (meta.type)
				{
				case .DampedRotarySpring:
					joint.springImpulse = springImpulse;
					joint.reactionTorqueImpulse = Math.Abs(springImpulse);
				case .RotaryLimit:
					joint.lowerImpulse = lowerImpulse;
					joint.upperImpulse = upperImpulse;
					joint.reactionTorqueImpulse = Math.Abs(lowerImpulse) + Math.Abs(upperImpulse);
				case .SimpleMotor:
					joint.motorImpulse = motorImpulse;
					joint.reactionTorqueImpulse = Math.Abs(motorImpulse);
				default:
					break;
				}

				// Angular-only joints have no linear reaction.
				force = 0.0f;
				torque = deltaTime > 0.0f ? joint.reactionTorqueImpulse / deltaTime : 0.0f;
			}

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
