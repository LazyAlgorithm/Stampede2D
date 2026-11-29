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

// Accumulated Jacobian of a Gear row. A gear couples the coordinates of two
// referenced joints, so up to four distinct bodies contribute; contributions on
// the same body are merged into one slot. Built as a local value inside the
// assembly and NGS callbacks, so two gear blocks running on different workers
// never share scratch state.
public struct GearTerms
{
	public const int MaxBodies = 4;

	public int count;
	public float coordinate;
	public int[MaxBodies] indices;
	public nVector2[MaxBodies] linears;
	public float[MaxBodies] angulars;

	public void Add(int index, nVector2 linear, float angular) mut
	{
		if (index < 0)
			return;

		for (int i = 0; i < count; i++)
		{
			if (indices[i] == index)
			{
				linears[i] += linear;
				angulars[i] += angular;
				return;
			}
		}

		if (count >= MaxBodies)
			return;

		indices[count] = index;
		linears[count] = linear;
		angulars[count] = angular;
		count++;
	}

	public float ComputeInverseMass(BodyStorage storage)
	{
		float inverseMass = 0.0f;
		for (int i = 0; i < count; i++)
		{
			int index = indices[i];
			inverseMass += storage.invMasses[index] * linears[i].LengthSquared
				+ storage.invInertias[index] * angulars[i] * angulars[i];
		}
		return inverseMass;
	}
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

	// Prismatic/Wheel rows whose impulses are not angular-only. The perpendicular
	// rows and the prismatic angular-equality row need their own roles so Publish
	// can write each accumulator back to the matching field.
	const uint8 RolePrismaticPerp = 6;
	const uint8 RolePrismaticAngular = 7;
	const uint8 RoleWheelPerp = 8;
	const uint8 RoleAngular = 9;

	// Single-row coupled joints: the pulley length relation and the gear
	// coordinate relation each own one row.
	const uint8 RolePulley = 10;
	const uint8 RoleGear = 11;

	// Box2D's b2_maxAngularCorrection (8 degrees), used by the Motor joint's
	// angular velocity bias so a large pose error cannot inject a huge velocity.
	const float MaxMotorAngularCorrection = 0.13962634f;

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

	// Body slots of a joint's first row. The coloring pass uses these instead of
	// the meta bodies so a Gear joint (whose row can weigh four bodies) blocks
	// every body it actually writes. Returns false when the joint produced no
	// rows this tick.
	public bool TryGetRowBodySlots(int jointIndex, out int indexA, out int indexB, out int indexC, out int indexD)
	{
		indexA = -1;
		indexB = -1;
		indexC = -1;
		indexD = -1;

		if (jointIndex < 0 || jointIndex >= rowStarts.Count)
			return false;

		int start = rowStarts[jointIndex];
		if (start < 0 || start >= rows.Count)
			return false;

		ConstraintRow row = rows[start];
		indexA = row.indexA;
		indexB = row.indexB;
		indexC = row.indexC;
		indexD = row.indexD;
		return true;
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
		case .Prismatic:
			AssemblePrismatic(jointIndex, meta, deltaTime);
		case .Wheel:
			AssembleWheel(jointIndex, meta, deltaTime);
		case .Mouse:
			AssembleMouse(jointIndex, meta, deltaTime);
		case .DampedRotarySpring:
			AssembleDampedRotarySpring(jointIndex, meta, deltaTime);
		case .RotaryLimit:
			AssembleRotaryLimit(jointIndex, meta, deltaTime);
		case .SimpleMotor:
			AssembleSimpleMotor(jointIndex, meta, deltaTime);
		case .Weld:
			AssembleWeld(jointIndex, meta, deltaTime);
		case .Friction:
			AssembleFriction(jointIndex, meta, deltaTime);
		case .Motor:
			AssembleMotor(jointIndex, meta, deltaTime);
		case .Pulley:
			AssemblePulley(jointIndex, meta, deltaTime);
		case .Gear:
			AssembleGear(jointIndex, meta, deltaTime);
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

		ConstraintRow row = ConstraintRow.New();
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
		ConstraintRow rowX = ConstraintRow.New();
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
		ConstraintRow rowY = ConstraintRow.New();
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

				ConstraintRow row = ConstraintRow.New();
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
			ConstraintRow row = ConstraintRow.New();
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

	// Prismatic assembly: one perpendicular row keeps the anchors on the axis,
	// one angular row holds the relative angle, an optional active-set limit row
	// clamps the translation, and an optional motor row drives the translation
	// capped by maxMotorForce * dt. The slider axis is a body-A-local direction
	// rotated into the world, so a rotating body A carries its axis with it.
	private void AssemblePrismatic(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.prismaticJoints.Count)
			return;

		var joint = ref joints.prismaticJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.perpImpulse = 0.0f;
			joint.angularImpulse = 0.0f;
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
		nVector2 d = worldB - worldA;

		nVector2 axis = joint.localAxisA.Rotate(rotationA);
		nVector2 perp = .(axis.y, -axis.x);

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		// Perpendicular row: the anchors may not separate across the axis.
		float s1 = nVector2.Cross(d + rA, perp);
		float s2 = hasBodyB ? nVector2.Cross(rB, perp) : 0.0f;
		float perpInverseK = invMassA + invMassB + invInertiaA * s1 * s1 + invInertiaB * s2 * s2;
		if (perpInverseK > Epsilon)
		{
			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.linearA = -perp;
			row.linearB = perp;
			row.angularA = -s1;
			row.angularB = s2;
			row.effectiveMass = 1.0f / perpInverseK;
			row.lowerImpulse = -float.MaxValue;
			row.upperImpulse = float.MaxValue;
			row.accumulatedImpulse = joint.perpImpulse;
			AddRow(row, jointIndex, RolePrismaticPerp, 0.0f, true);
		}
		else
			joint.perpImpulse = 0.0f;

		// Angular row: the relative angle is held at referenceAngle. A world
		// anchored slider instead holds body A's absolute rotation.
		float angularMass = invInertiaA + invInertiaB;
		if (angularMass > Epsilon)
		{
			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.angularA = hasBodyB ? -1.0f : 1.0f;
			row.angularB = hasBodyB ? 1.0f : 0.0f;
			row.effectiveMass = 1.0f / angularMass;
			row.lowerImpulse = -float.MaxValue;
			row.upperImpulse = float.MaxValue;
			row.accumulatedImpulse = joint.angularImpulse;
			AddRow(row, jointIndex, RolePrismaticAngular, joint.referenceAngle, true);
		}
		else
			joint.angularImpulse = 0.0f;

		// Axial jacobian shared by the limit and motor rows.
		float a1 = nVector2.Cross(d + rA, axis);
		float a2 = hasBodyB ? nVector2.Cross(rB, axis) : 0.0f;
		float axialInverseK = invMassA + invMassB + invInertiaA * a1 * a1 + invInertiaB * a2 * a2;

		float translation = nVector2.Dot(axis, d);
		bool useLimit = meta.flags.HasFlag(.EnableLimit);

		if (useLimit && axialInverseK > Epsilon)
		{
			float slop = PhysicsSettings.JointLinearSlop;
			bool isLower = translation <= joint.lowerTranslation + slop;
			bool isUpper = !isLower && translation >= joint.upperTranslation - slop;

			if (isLower || isUpper)
			{
				float target = isLower ? joint.lowerTranslation : joint.upperTranslation;
				ConstraintRow row = ConstraintRow.New();
				row.indexA = indexA;
				row.indexB = hasBodyB ? indexB : -1;
				row.linearA = -axis;
				row.linearB = axis;
				row.angularA = -a1;
				row.angularB = a2;
				row.effectiveMass = 1.0f / axialInverseK;
				row.lowerImpulse = isLower ? 0.0f : -float.MaxValue;
				row.upperImpulse = isLower ? float.MaxValue : 0.0f;

				float accumulated = isLower ? joint.lowerImpulse : joint.upperImpulse;
				row.accumulatedImpulse = Math.Clamp(accumulated, row.lowerImpulse, row.upperImpulse);
				AddRow(row, jointIndex, isLower ? RoleLimitLower : RoleLimitUpper, target, true);
			}
			else
			{
				joint.lowerImpulse = 0.0f;
				joint.upperImpulse = 0.0f;
			}
		}
		else
		{
			joint.lowerImpulse = 0.0f;
			joint.upperImpulse = 0.0f;
		}

		bool useMotor = meta.flags.HasFlag(.EnableMotor) && joint.maxMotorForce > 0.0f;
		if (useMotor && axialInverseK > Epsilon)
		{
			float maxImpulse = joint.maxMotorForce * deltaTime;
			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.linearA = -axis;
			row.linearB = axis;
			row.angularA = -a1;
			row.angularB = a2;
			row.effectiveMass = 1.0f / axialInverseK;
			row.bias = -joint.motorSpeed;
			row.lowerImpulse = -maxImpulse;
			row.upperImpulse = maxImpulse;
			row.accumulatedImpulse = Math.Clamp(joint.motorImpulse, -maxImpulse, maxImpulse);
			AddRow(row, jointIndex, RoleMotor, joint.motorSpeed, false);
		}
		else
			joint.motorImpulse = 0.0f;
	}

	// Wheel assembly: one perpendicular row locks the wheel to its axle, one soft
	// spring row along the axis is the suspension (rest translation 0), and one
	// motor row drives the relative angular velocity capped by maxMotorTorque *
	// dt. A zero suspension frequency turns the axial row into a rigid equality.
	private void AssembleWheel(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.wheelJoints.Count)
			return;

		var joint = ref joints.wheelJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.perpImpulse = 0.0f;
			joint.springImpulse = 0.0f;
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
		nVector2 d = worldB - worldA;

		nVector2 axis = joint.localAxisA.Rotate(rotationA);
		nVector2 perp = .(axis.y, -axis.x);

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		// Perpendicular row: the wheel may not leave its axle sideways.
		float sAy = nVector2.Cross(d + rA, perp);
		float sBy = hasBodyB ? nVector2.Cross(rB, perp) : 0.0f;
		float perpInverseK = invMassA + invMassB + invInertiaA * sAy * sAy + invInertiaB * sBy * sBy;
		if (perpInverseK > Epsilon)
		{
			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.linearA = -perp;
			row.linearB = perp;
			row.angularA = -sAy;
			row.angularB = sBy;
			row.effectiveMass = 1.0f / perpInverseK;
			row.lowerImpulse = -float.MaxValue;
			row.upperImpulse = float.MaxValue;
			row.accumulatedImpulse = joint.perpImpulse;
			AddRow(row, jointIndex, RoleWheelPerp, 0.0f, true);
		}
		else
			joint.perpImpulse = 0.0f;

		// Suspension row along the axle. The measured error is the current
		// anchor separation projected onto the axis, so the rest position is
		// anchor coincidence.
		float sAx = nVector2.Cross(d + rA, axis);
		float sBx = hasBodyB ? nVector2.Cross(rB, axis) : 0.0f;
		float springInverseK = invMassA + invMassB + invInertiaA * sAx * sAx + invInertiaB * sBx * sBx;

		if (springInverseK > Epsilon)
		{
			float gamma = 0.0f;
			float bias = 0.0f;
			bool soft = joint.frequency > 0.0f;
			if (soft)
			{
				ComputeSoftRow(deltaTime, springInverseK, joint.frequency, joint.dampingRatio, nVector2.Dot(axis, d), out gamma, out bias);
				springInverseK += gamma;
			}

			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.linearA = -axis;
			row.linearB = axis;
			row.angularA = -sAx;
			row.angularB = sBx;
			row.effectiveMass = 1.0f / springInverseK;
			row.bias = bias;
			row.gamma = gamma;
			row.lowerImpulse = -float.MaxValue;
			row.upperImpulse = float.MaxValue;
			row.accumulatedImpulse = joint.springImpulse;
			AddRow(row, jointIndex, RoleSpring, 0.0f, !soft);
		}
		else
			joint.springImpulse = 0.0f;

		// Motor row: relative angular velocity driven to motorSpeed.
		float angularMass = invInertiaA + invInertiaB;
		bool useMotor = meta.flags.HasFlag(.EnableMotor) && joint.maxMotorTorque > 0.0f;
		if (useMotor && angularMass > Epsilon)
		{
			float maxImpulse = joint.maxMotorTorque * deltaTime;
			ConstraintRow row = ConstraintRow.New();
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

		ConstraintRow row = ConstraintRow.New();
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

		ConstraintRow row = ConstraintRow.New();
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
		ConstraintRow row = ConstraintRow.New();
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
		ConstraintRow row = ConstraintRow.New();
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

	// Direct spring/damper softness for the weld rows: stiffness k (N/m for a
	// linear row, N m/rad for the angular row) and damping c (N s/m, N m s/rad).
	// This is ComputeSoftRow with the physical spring and damper substituted for
	// (frequency, dampingRatio): gamma = 1 / (dt * (c + dt * k)) and
	// bias = error * dt * k * gamma, which has exactly the units the row solve
	// expects.
	private static void ComputeStiffnessRow(float deltaTime, float stiffness, float damping, float error, out float gamma, out float bias)
	{
		float denominator = deltaTime * (damping + deltaTime * stiffness);
		gamma = denominator != 0.0f ? 1.0f / denominator : 0.0f;
		bias = error * deltaTime * stiffness * gamma;
	}

	// Weld assembly: two point rows make the anchors coincident and one angular
	// row holds referenceAngle. A positive stiffness/damping pair turns all three
	// rows into soft spring rows that skip NGS; stiffness 0 keeps the weld rigid
	// and NGS removes the remaining pose error. A world-anchored weld holds body
	// A's absolute rotation at referenceAngle.
	private void AssembleWeld(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.weldJoints.Count)
			return;

		var joint = ref joints.weldJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.pointImpulse = .Zero;
			joint.angularImpulse = 0.0f;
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
		nVector2 separation = worldB - worldA;

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		bool soft = joint.stiffness > 0.0f;

		// Point row X.
		float k11 = invMassA + invMassB + invInertiaA * rA.y * rA.y + invInertiaB * rB.y * rB.y;
		if (k11 > Epsilon)
		{
			float gamma = 0.0f;
			float bias = 0.0f;
			float inverseK = k11;
			if (soft)
			{
				ComputeStiffnessRow(deltaTime, joint.stiffness, joint.damping, separation.x, out gamma, out bias);
				inverseK += gamma;
			}

			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.linearA = .(-1.0f, 0.0f);
			row.linearB = .(1.0f, 0.0f);
			row.angularA = rA.y;
			row.angularB = -rB.y;
			row.effectiveMass = 1.0f / inverseK;
			row.bias = bias;
			row.gamma = gamma;
			row.lowerImpulse = -float.MaxValue;
			row.upperImpulse = float.MaxValue;
			row.accumulatedImpulse = joint.pointImpulse.x;
			AddRow(row, jointIndex, RolePointX, 0.0f, !soft);
		}
		else
			joint.pointImpulse.x = 0.0f;

		// Point row Y.
		float k22 = invMassA + invMassB + invInertiaA * rA.x * rA.x + invInertiaB * rB.x * rB.x;
		if (k22 > Epsilon)
		{
			float gamma = 0.0f;
			float bias = 0.0f;
			float inverseK = k22;
			if (soft)
			{
				ComputeStiffnessRow(deltaTime, joint.stiffness, joint.damping, separation.y, out gamma, out bias);
				inverseK += gamma;
			}

			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.linearA = .(0.0f, -1.0f);
			row.linearB = .(0.0f, 1.0f);
			row.angularA = -rA.x;
			row.angularB = rB.x;
			row.effectiveMass = 1.0f / inverseK;
			row.bias = bias;
			row.gamma = gamma;
			row.lowerImpulse = -float.MaxValue;
			row.upperImpulse = float.MaxValue;
			row.accumulatedImpulse = joint.pointImpulse.y;
			AddRow(row, jointIndex, RolePointY, 0.0f, !soft);
		}
		else
			joint.pointImpulse.y = 0.0f;

		// Angular row: the relative angle (or body A's absolute angle when world
		// anchored) is held at referenceAngle.
		float angularMass = invInertiaA + invInertiaB;
		float angle = hasBodyB
			? rotationB - rotationA - joint.referenceAngle
			: rotationA - joint.referenceAngle;
		if (angularMass > Epsilon)
		{
			float gamma = 0.0f;
			float bias = 0.0f;
			float inverseK = angularMass;
			if (soft)
			{
				ComputeStiffnessRow(deltaTime, joint.stiffness, joint.damping, angle, out gamma, out bias);
				inverseK += gamma;
			}

			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.angularA = hasBodyB ? -1.0f : 1.0f;
			row.angularB = hasBodyB ? 1.0f : 0.0f;
			row.effectiveMass = 1.0f / inverseK;
			row.bias = bias;
			row.gamma = gamma;
			row.lowerImpulse = -float.MaxValue;
			row.upperImpulse = float.MaxValue;
			row.accumulatedImpulse = joint.angularImpulse;
			AddRow(row, jointIndex, RoleAngular, joint.referenceAngle, !soft);
		}
		else
			joint.angularImpulse = 0.0f;
	}

	// Friction assembly: two linear rows drive the relative anchor velocity to
	// zero and one angular row drives the relative angular velocity to zero. Each
	// row is clamped per axis by maxForce * dt / maxTorque * dt and has no bias,
	// so the joint resists motion without fixing the pose (no NGS).
	private void AssembleFriction(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.frictionJoints.Count)
			return;

		var joint = ref joints.frictionJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.linearImpulse = .Zero;
			joint.angularImpulse = 0.0f;
			return;
		}

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		nVector2 positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		nVector2 worldA = positionA + joint.localAnchorA.Rotate(rotationA);

		nVector2 positionB = .Zero;
		nVector2 worldB;
		if (hasBodyB)
		{
			positionB = storage.positions[indexB];
			worldB = positionB + joint.localAnchorB.Rotate(storage.rotations[indexB]);
		}
		else
			worldB = joint.worldAnchorB;

		nVector2 rA = worldA - positionA;
		nVector2 rB = hasBodyB ? worldB - positionB : .Zero;

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		float maxLinearImpulse = joint.maxForce * deltaTime;
		if (maxLinearImpulse > 0.0f)
		{
			float k11 = invMassA + invMassB + invInertiaA * rA.y * rA.y + invInertiaB * rB.y * rB.y;
			if (k11 > Epsilon)
			{
				ConstraintRow row = ConstraintRow.New();
				row.indexA = indexA;
				row.indexB = hasBodyB ? indexB : -1;
				row.linearA = .(-1.0f, 0.0f);
				row.linearB = .(1.0f, 0.0f);
				row.angularA = rA.y;
				row.angularB = -rB.y;
				row.effectiveMass = 1.0f / k11;
				row.lowerImpulse = -maxLinearImpulse;
				row.upperImpulse = maxLinearImpulse;
				row.accumulatedImpulse = Math.Clamp(joint.linearImpulse.x, row.lowerImpulse, row.upperImpulse);
				AddRow(row, jointIndex, RolePointX, 0.0f, false);
			}
			else
				joint.linearImpulse.x = 0.0f;

			float k22 = invMassA + invMassB + invInertiaA * rA.x * rA.x + invInertiaB * rB.x * rB.x;
			if (k22 > Epsilon)
			{
				ConstraintRow row = ConstraintRow.New();
				row.indexA = indexA;
				row.indexB = hasBodyB ? indexB : -1;
				row.linearA = .(0.0f, -1.0f);
				row.linearB = .(0.0f, 1.0f);
				row.angularA = -rA.x;
				row.angularB = rB.x;
				row.effectiveMass = 1.0f / k22;
				row.lowerImpulse = -maxLinearImpulse;
				row.upperImpulse = maxLinearImpulse;
				row.accumulatedImpulse = Math.Clamp(joint.linearImpulse.y, row.lowerImpulse, row.upperImpulse);
				AddRow(row, jointIndex, RolePointY, 0.0f, false);
			}
			else
				joint.linearImpulse.y = 0.0f;
		}
		else
			joint.linearImpulse = .Zero;

		float maxAngularImpulse = joint.maxTorque * deltaTime;
		float angularMass = invInertiaA + invInertiaB;
		if (maxAngularImpulse > 0.0f && angularMass > Epsilon)
		{
			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = hasBodyB ? indexB : -1;
			row.angularA = hasBodyB ? -1.0f : 1.0f;
			row.angularB = hasBodyB ? 1.0f : 0.0f;
			row.effectiveMass = 1.0f / angularMass;
			row.lowerImpulse = -maxAngularImpulse;
			row.upperImpulse = maxAngularImpulse;
			row.accumulatedImpulse = Math.Clamp(joint.angularImpulse, row.lowerImpulse, row.upperImpulse);
			AddRow(row, jointIndex, RoleAngular, 0.0f, false);
		}
		else
			joint.angularImpulse = 0.0f;
	}

	// Box2D-style Motor assembly: two linear rows drive body B's origin toward
	// body A's origin plus linearOffset (body A local space) and one angular row
	// drives the relative angle toward angularOffset. The pose error enters as a
	// correctionFactor-scaled velocity bias capped by Box2D's maximum linear and
	// angular correction, and every row is clamped by maxForce * dt per axis /
	// maxTorque * dt. There is no NGS.
	private void AssembleMotor(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.motorJoints.Count)
			return;

		var joint = ref joints.motorJoints[poolIndex];

		int indexA;
		int indexB = -1;
		if (!storage.TryGetIndex(meta.bodyA, out indexA) || !storage.TryGetIndex(meta.bodyB, out indexB))
		{
			joint.linearImpulse = .Zero;
			joint.angularImpulse = 0.0f;
			return;
		}

		nVector2 positionA = storage.positions[indexA];
		float rotationA = storage.rotations[indexA];
		nVector2 positionB = storage.positions[indexB];
		float rotationB = storage.rotations[indexB];

		// rA points from body A's origin to the target point of body B's origin,
		// so the linear error is the actual offset minus the requested one. The
		// angular terms of body B vanish because its anchor is its own origin.
		nVector2 rA = joint.linearOffset.Rotate(rotationA);
		nVector2 rB = .Zero;
		nVector2 error = positionB - positionA - rA;

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = storage.invMasses[indexB];
		float invInertiaB = storage.invInertias[indexB];

		float inverseDt = deltaTime > 0.0f ? 1.0f / deltaTime : 0.0f;
		float maxLinearImpulse = joint.maxForce * deltaTime;
		if (maxLinearImpulse > 0.0f)
		{
			float k11 = invMassA + invMassB + invInertiaA * rA.y * rA.y + invInertiaB * rB.y * rB.y;
			if (k11 > Epsilon)
			{
				float bias = Math.Clamp(joint.correctionFactor * error.x, -MaxJointPositionCorrection, MaxJointPositionCorrection) * inverseDt;

				ConstraintRow row = ConstraintRow.New();
				row.indexA = indexA;
				row.indexB = indexB;
				row.linearA = .(-1.0f, 0.0f);
				row.linearB = .(1.0f, 0.0f);
				row.angularA = rA.y;
				row.angularB = -rB.y;
				row.effectiveMass = 1.0f / k11;
				row.bias = bias;
				row.lowerImpulse = -maxLinearImpulse;
				row.upperImpulse = maxLinearImpulse;
				row.accumulatedImpulse = Math.Clamp(joint.linearImpulse.x, row.lowerImpulse, row.upperImpulse);
				AddRow(row, jointIndex, RolePointX, 0.0f, false);
			}
			else
				joint.linearImpulse.x = 0.0f;

			float k22 = invMassA + invMassB + invInertiaA * rA.x * rA.x + invInertiaB * rB.x * rB.x;
			if (k22 > Epsilon)
			{
				float bias = Math.Clamp(joint.correctionFactor * error.y, -MaxJointPositionCorrection, MaxJointPositionCorrection) * inverseDt;

				ConstraintRow row = ConstraintRow.New();
				row.indexA = indexA;
				row.indexB = indexB;
				row.linearA = .(0.0f, -1.0f);
				row.linearB = .(0.0f, 1.0f);
				row.angularA = -rA.x;
				row.angularB = rB.x;
				row.effectiveMass = 1.0f / k22;
				row.bias = bias;
				row.lowerImpulse = -maxLinearImpulse;
				row.upperImpulse = maxLinearImpulse;
				row.accumulatedImpulse = Math.Clamp(joint.linearImpulse.y, row.lowerImpulse, row.upperImpulse);
				AddRow(row, jointIndex, RolePointY, 0.0f, false);
			}
			else
				joint.linearImpulse.y = 0.0f;
		}
		else
			joint.linearImpulse = .Zero;

		float maxAngularImpulse = joint.maxTorque * deltaTime;
		float angularMass = invInertiaA + invInertiaB;
		if (maxAngularImpulse > 0.0f && angularMass > Epsilon)
		{
			float angleError = rotationB - rotationA - joint.angularOffset;
			float bias = Math.Clamp(joint.correctionFactor * angleError, -MaxMotorAngularCorrection, MaxMotorAngularCorrection) * inverseDt;

			ConstraintRow row = ConstraintRow.New();
			row.indexA = indexA;
			row.indexB = indexB;
			row.angularA = -1.0f;
			row.angularB = 1.0f;
			row.effectiveMass = 1.0f / angularMass;
			row.bias = bias;
			row.lowerImpulse = -maxAngularImpulse;
			row.upperImpulse = maxAngularImpulse;
			row.accumulatedImpulse = Math.Clamp(joint.angularImpulse, row.lowerImpulse, row.upperImpulse);
			AddRow(row, jointIndex, RoleAngular, joint.angularOffset, false);
		}
		else
			joint.angularImpulse = 0.0f;
	}

	// Pulley assembly: one row holds lengthA + ratio * lengthB at the captured
	// constant. Each rope direction is measured from its fixed ground anchor to
	// the body anchor; the Jacobian on body B is scaled by ratio, which is what
	// gives body B ratio times the rope tension of body A (block-and-tackle).
	// The current rope lengths are refreshed so queries and hashes see the state.
	private void AssemblePulley(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.pulleyJoints.Count)
			return;

		var joint = ref joints.pulleyJoints[poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
		{
			joint.impulse = 0.0f;
			return;
		}

		int indexB;
		if (!storage.TryGetIndex(meta.bodyB, out indexB) || indexA == indexB)
		{
			joint.impulse = 0.0f;
			return;
		}

		nVector2 positionA = storage.positions[indexA];
		nVector2 positionB = storage.positions[indexB];
		nVector2 worldA = positionA + joint.localAnchorA.Rotate(storage.rotations[indexA]);
		nVector2 worldB = positionB + joint.localAnchorB.Rotate(storage.rotations[indexB]);

		nVector2 ropeA = worldA - joint.groundAnchorA;
		nVector2 ropeB = worldB - joint.groundAnchorB;
		float lengthA = ropeA.Length;
		float lengthB = ropeB.Length;
		nVector2 uA = lengthA > Epsilon ? ropeA / lengthA : .(0.0f, 1.0f);
		nVector2 uB = lengthB > Epsilon ? ropeB / lengthB : .(0.0f, 1.0f);

		joint.lengthA = lengthA;
		joint.lengthB = lengthB;

		nVector2 rA = worldA - positionA;
		nVector2 rB = worldB - positionB;
		float ruA = nVector2.Cross(rA, uA);
		float ruB = nVector2.Cross(rB, uB);

		float ratio = joint.ratio;
		float inverseK = storage.invMasses[indexA] + storage.invInertias[indexA] * ruA * ruA
			+ ratio * ratio * (storage.invMasses[indexB] + storage.invInertias[indexB] * ruB * ruB);
		if (inverseK <= Epsilon)
		{
			joint.impulse = 0.0f;
			return;
		}

		ConstraintRow row = ConstraintRow.New();
		row.indexA = indexA;
		row.indexB = indexB;
		row.linearA = -uA;
		row.angularA = -ruA;
		row.linearB = -uB * ratio;
		row.angularB = -ruB * ratio;
		row.effectiveMass = 1.0f / inverseK;
		row.lowerImpulse = -float.MaxValue;
		row.upperImpulse = float.MaxValue;
		row.accumulatedImpulse = joint.impulse;
		AddRow(row, jointIndex, RolePulley, joint.constant, true);
	}

	// Gear assembly: one row enforces coordinateA + ratio * coordinateB = constant.
	// The row collects the referenced joints' coordinate Jacobians, so it can
	// weigh up to four bodies. Body A of each referenced joint contributes the
	// opposite sign of body B, exactly like the referenced joint's own rows.
	private void AssembleGear(int jointIndex, JointMeta meta, float deltaTime)
	{
		int poolIndex = meta.poolIndex;
		if (poolIndex < 0 || poolIndex >= joints.gearJoints.Count)
			return;

		var joint = ref joints.gearJoints[poolIndex];

		GearTerms terms = .();
		if (!AddGearReference(ref terms, joint.jointA, 1.0f)
			|| !AddGearReference(ref terms, joint.jointB, joint.ratio))
		{
			joint.impulse = 0.0f;
			return;
		}

		float inverseK = terms.ComputeInverseMass(storage);
		if (inverseK <= Epsilon)
		{
			joint.impulse = 0.0f;
			return;
		}

		ConstraintRow row = ConstraintRow.New();
		if (terms.count > 0)
		{
			row.indexA = terms.indices[0];
			row.linearA = terms.linears[0];
			row.angularA = terms.angulars[0];
		}
		if (terms.count > 1)
		{
			row.indexB = terms.indices[1];
			row.linearB = terms.linears[1];
			row.angularB = terms.angulars[1];
		}
		if (terms.count > 2)
		{
			row.indexC = terms.indices[2];
			row.linearC = terms.linears[2];
			row.angularC = terms.angulars[2];
		}
		if (terms.count > 3)
		{
			row.indexD = terms.indices[3];
			row.linearD = terms.linears[3];
			row.angularD = terms.angulars[3];
		}

		row.effectiveMass = 1.0f / inverseK;
		row.lowerImpulse = -float.MaxValue;
		row.upperImpulse = float.MaxValue;
		row.accumulatedImpulse = joint.impulse;
		AddRow(row, jointIndex, RoleGear, joint.constant, true);
	}

	// Adds one referenced joint's coordinate Jacobian to the gear terms, scaled
	// by weight. Revolute coordinates are angles; prismatic coordinates are the
	// translation along the slider axis (the same measure AssemblePrismatic uses).
	private bool AddGearReference(ref GearTerms terms, JointId id, float weight)
	{
		int jointIndex;
		if (!joints.TryGetMeta(id, out jointIndex))
			return false;

		JointMeta meta = joints.metas[jointIndex];
		if (meta.poolIndex < 0)
			return false;

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return false;

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		if (meta.type == .Revolute)
		{
			if (meta.poolIndex >= joints.revoluteJoints.Count)
				return false;

			RevoluteJoint joint = joints.revoluteJoints[meta.poolIndex];
			if (hasBodyB)
			{
				terms.coordinate = storage.rotations[indexB] - storage.rotations[indexA] - joint.referenceAngle;
				terms.Add(indexA, .Zero, -weight);
				terms.Add(indexB, .Zero, weight);
			}
			else
			{
				terms.coordinate = storage.rotations[indexA] - joint.referenceAngle;
				terms.Add(indexA, .Zero, weight);
			}
			return true;
		}

		if (meta.type == .Prismatic)
		{
			if (meta.poolIndex >= joints.prismaticJoints.Count)
				return false;

			PrismaticJoint joint = joints.prismaticJoints[meta.poolIndex];
			nVector2 positionA = storage.positions[indexA];
			float rotationA = storage.rotations[indexA];
			nVector2 worldA = positionA + joint.localAnchorA.Rotate(rotationA);

			nVector2 worldB;
			nVector2 rB = .Zero;
			if (hasBodyB)
			{
				nVector2 positionB = storage.positions[indexB];
				worldB = positionB + joint.localAnchorB.Rotate(storage.rotations[indexB]);
				rB = worldB - positionB;
			}
			else
				worldB = joint.worldAnchorB;

			nVector2 rA = worldA - positionA;
			nVector2 d = worldB - worldA;
			nVector2 axis = joint.localAxisA.Rotate(rotationA);

			terms.coordinate = nVector2.Dot(axis, d);
			float angularA = -nVector2.Cross(d + rA, axis);
			terms.Add(indexA, -axis * weight, angularA * weight);
			if (hasBodyB)
				terms.Add(indexB, axis * weight, nVector2.Cross(rB, axis) * weight);
			return true;
		}

		return false;
	}

	// True when a referenced joint (still) is a revolute joint; used to pick the
	// angular slop for the gear's NGS correction.
	private bool IsRevoluteReference(JointId id)
	{
		int jointIndex;
		return joints.TryGetMeta(id, out jointIndex) && joints.metas[jointIndex].type == .Revolute;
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
		if (row.indexC >= 0)
		{
			cdot += nVector2.Dot(row.linearC, storage.velocities[row.indexC])
				+ row.angularC * storage.angularVelocities[row.indexC];
		}
		if (row.indexD >= 0)
		{
			cdot += nVector2.Dot(row.linearD, storage.velocities[row.indexD])
				+ row.angularD * storage.angularVelocities[row.indexD];
		}

		float delta = -row.effectiveMass * (cdot + row.bias + row.gamma * row.accumulatedImpulse);
		float newImpulse = Math.Clamp(row.accumulatedImpulse + delta, row.lowerImpulse, row.upperImpulse);
		float applied = newImpulse - row.accumulatedImpulse;
		row.accumulatedImpulse = newImpulse;
		ApplyRowImpulse(storage, row, applied);
	}

	private static void ApplyRowImpulse(BodyStorage storage, ConstraintRow row, float impulse)
	{
		ApplyRowBodyImpulse(storage, row.indexA, row.linearA, row.angularA, impulse);
		ApplyRowBodyImpulse(storage, row.indexB, row.linearB, row.angularB, impulse);
		ApplyRowBodyImpulse(storage, row.indexC, row.linearC, row.angularC, impulse);
		ApplyRowBodyImpulse(storage, row.indexD, row.linearD, row.angularD, impulse);
	}

	// Applies one body's share of a row impulse. Zero inverse mass/inertia means
	// the body is static and stays read-only, exactly like the contact path.
	private static void ApplyRowBodyImpulse(BodyStorage storage, int index, nVector2 linear, float angular, float impulse)
	{
		if (index < 0)
			return;

		float invMass = storage.invMasses[index];
		float invInertia = storage.invInertias[index];
		if (invMass != 0.0f)
			storage.velocities[index] += linear * (impulse * invMass);
		if (invInertia != 0.0f)
			storage.angularVelocities[index] += angular * impulse * invInertia;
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

			if (meta.type == .Prismatic)
			{
				// One combined correction per joint, triggered by its first row.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolvePrismaticPosition(storage, meta);
				continue;
			}

			if (meta.type == .Wheel)
			{
				// One correction per joint, triggered by its perpendicular row.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolveWheelPosition(storage, meta);
				continue;
			}

			if (meta.type == .Weld)
			{
				// One combined correction per joint, triggered by its first row.
				// Soft welds mark every row positionSolve = false and never reach
				// this branch.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolveWeldPosition(storage, meta);
				continue;
			}

			if (meta.type == .Pulley)
			{
				// One length-relation correction per joint.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolvePulleyPosition(storage, meta);
				continue;
			}

			if (meta.type == .Gear)
			{
				// One coordinate-relation correction per joint.
				if (i != rowStarts[info.jointIndex])
					continue;
				SolveGearPosition(storage, meta);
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

	// NGS correction for a Pulley joint. Recomputes the two rope lengths from the
	// current transforms and removes the relation error
	// lengthA + ratio * lengthB - constant beyond the linear slop, applying the
	// same Jacobian as the velocity row.
	private void SolvePulleyPosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.pulleyJoints.Count)
			return;

		var joint = ref joints.pulleyJoints[meta.poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return;

		int indexB;
		if (!storage.TryGetIndex(meta.bodyB, out indexB) || indexA == indexB)
			return;

		nVector2 positionA = storage.positions[indexA];
		nVector2 positionB = storage.positions[indexB];
		nVector2 worldA = positionA + joint.localAnchorA.Rotate(storage.rotations[indexA]);
		nVector2 worldB = positionB + joint.localAnchorB.Rotate(storage.rotations[indexB]);

		nVector2 ropeA = worldA - joint.groundAnchorA;
		nVector2 ropeB = worldB - joint.groundAnchorB;
		float lengthA = ropeA.Length;
		float lengthB = ropeB.Length;
		if (lengthA <= Epsilon || lengthB <= Epsilon)
			return;

		nVector2 uA = ropeA / lengthA;
		nVector2 uB = ropeB / lengthB;

		nVector2 rA = worldA - positionA;
		nVector2 rB = worldB - positionB;
		float ruA = nVector2.Cross(rA, uA);
		float ruB = nVector2.Cross(rB, uB);
		float ratio = joint.ratio;

		float inverseK = storage.invMasses[indexA] + storage.invInertias[indexA] * ruA * ruA
			+ ratio * ratio * (storage.invMasses[indexB] + storage.invInertias[indexB] * ruB * ruB);
		if (inverseK <= Epsilon)
			return;

		float error = lengthA + ratio * lengthB - joint.constant;
		float slop = PhysicsSettings.JointLinearSlop;
		if (Math.Abs(error) <= slop)
			return;

		float corrected = error > 0.0f ? error - slop : error + slop;
		float correction = Math.Min(JointPositionRecovery * corrected, MaxJointPositionCorrection) / inverseK;

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = storage.invMasses[indexB];
		float invInertiaB = storage.invInertias[indexB];

		if (invMassA != 0.0f)
			storage.positions[indexA] = positionA + uA * (correction * invMassA);
		if (invInertiaA != 0.0f)
			storage.rotations[indexA] = storage.rotations[indexA] + ruA * correction * invInertiaA;
		if (invMassB != 0.0f)
			storage.positions[indexB] = positionB + uB * (ratio * correction * invMassB);
		if (invInertiaB != 0.0f)
			storage.rotations[indexB] = storage.rotations[indexB] + ratio * ruB * correction * invInertiaB;
	}

	// NGS correction for a Gear joint. Coordinate drift is what a pure velocity
	// gear constraint accumulates, so this positional pass keeps a long gear train
	// locked without drift. The correction walks the same up-to-four-body Jacobian
	// the assembly built.
	private void SolveGearPosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.gearJoints.Count)
			return;

		var joint = ref joints.gearJoints[meta.poolIndex];

		GearTerms terms = .();
		if (!AddGearReference(ref terms, joint.jointA, 1.0f))
			return;
		float error = terms.coordinate;
		if (!AddGearReference(ref terms, joint.jointB, joint.ratio))
			return;
		error += joint.ratio * terms.coordinate;
		error -= joint.constant;

		bool bothRevolute = IsRevoluteReference(joint.jointA) && IsRevoluteReference(joint.jointB);
		float slop = bothRevolute ? PhysicsSettings.JointAngularSlop : PhysicsSettings.JointLinearSlop;
		if (Math.Abs(error) <= slop)
			return;

		float inverseK = terms.ComputeInverseMass(storage);
		if (inverseK <= Epsilon)
			return;

		float corrected = error > 0.0f ? error - slop : error + slop;
		float correction = Math.Min(JointPositionRecovery * corrected, MaxJointPositionCorrection) / inverseK;

		for (int i = 0; i < terms.count; i++)
		{
			int index = terms.indices[i];
			float invMass = storage.invMasses[index];
			float invInertia = storage.invInertias[index];
			if (invMass != 0.0f)
				storage.positions[index] = storage.positions[index] - terms.linears[i] * (correction * invMass);
			if (invInertia != 0.0f)
				storage.rotations[index] = storage.rotations[index] - terms.angulars[i] * correction * invInertia;
		}
	}

	// NGS position correction for a Prismatic joint: remove the perpendicular
	// separation, restore the relative angle to referenceAngle, then clamp the
	// translation to the limit range. All three use the same row jacobians as the
	// velocity pass so the correction converges at the usual NGS rate.
	private void SolvePrismaticPosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.prismaticJoints.Count)
			return;

		var joint = ref joints.prismaticJoints[meta.poolIndex];

		int indexA;
		if (!storage.TryGetIndex(meta.bodyA, out indexA))
			return;

		int indexB = -1;
		bool hasBodyB = storage.TryGetIndex(meta.bodyB, out indexB);

		float slop = PhysicsSettings.JointLinearSlop;

		// --- Perpendicular separation ---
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
		nVector2 d = worldB - worldA;
		nVector2 axis = joint.localAxisA.Rotate(rotationA);
		nVector2 perp = .(axis.y, -axis.x);

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		float perpError = nVector2.Dot(perp, d);
		if (Math.Abs(perpError) > slop)
		{
			float s1 = nVector2.Cross(d + rA, perp);
			float s2 = hasBodyB ? nVector2.Cross(rB, perp) : 0.0f;
			float inverseK = invMassA + invMassB + invInertiaA * s1 * s1 + invInertiaB * s2 * s2;
			if (inverseK > Epsilon)
			{
				float corrected = perpError > 0.0f ? perpError - slop : perpError + slop;
				float limited = Math.Clamp(corrected * JointPositionRecovery, -MaxJointPositionCorrection, MaxJointPositionCorrection);
				float correction = limited / inverseK;

				if (invMassA != 0.0f)
					storage.positions[indexA] = positionA + perp * (correction * invMassA);
				if (invInertiaA != 0.0f)
					storage.rotations[indexA] = rotationA + s1 * correction * invInertiaA;
				if (hasBodyB)
				{
					if (invMassB != 0.0f)
						storage.positions[indexB] = positionB - perp * (correction * invMassB);
					if (invInertiaB != 0.0f)
						storage.rotations[indexB] = rotationB - s2 * correction * invInertiaB;
				}
			}
		}

		// --- Relative angle equality ---
		float currentRotationA = storage.rotations[indexA];
		float currentRotationB = hasBodyB ? storage.rotations[indexB] : 0.0f;
		float angle = hasBodyB
			? currentRotationB - currentRotationA - joint.referenceAngle
			: currentRotationA - joint.referenceAngle;

		float angularSlop = PhysicsSettings.JointAngularSlop;
		float positionDelta = 0.0f;
		if (angle > angularSlop)
			positionDelta = -(angle - angularSlop) * JointPositionRecovery;
		else if (angle < -angularSlop)
			positionDelta = -(angle + angularSlop) * JointPositionRecovery;
		else
			positionDelta = 0.0f;

		if (positionDelta != 0.0f)
		{
			positionDelta = Math.Clamp(positionDelta, -MaxJointPositionCorrection, MaxJointPositionCorrection);
			if (hasBodyB)
			{
				float angularMass = invInertiaA + invInertiaB;
				if (angularMass > Epsilon)
				{
					float lambda = positionDelta / angularMass;
					if (invInertiaA != 0.0f)
						storage.rotations[indexA] = currentRotationA - lambda * invInertiaA;
					if (invInertiaB != 0.0f)
						storage.rotations[indexB] = currentRotationB + lambda * invInertiaB;
				}
			}
			else if (invInertiaA != 0.0f)
				storage.rotations[indexA] = currentRotationA + positionDelta;
		}

		// --- Translation limits ---
		if (!meta.flags.HasFlag(.EnableLimit))
			return;

		positionA = storage.positions[indexA];
		rotationA = storage.rotations[indexA];
		worldA = positionA + joint.localAnchorA.Rotate(rotationA);
		if (hasBodyB)
		{
			positionB = storage.positions[indexB];
			rotationB = storage.rotations[indexB];
			worldB = positionB + joint.localAnchorB.Rotate(rotationB);
		}
		else
			worldB = joint.worldAnchorB;

		rA = worldA - positionA;
		rB = hasBodyB ? worldB - positionB : .Zero;
		d = worldB - worldA;
		axis = joint.localAxisA.Rotate(rotationA);

		float translation = nVector2.Dot(axis, d);
		float target;
		if (translation > joint.upperTranslation + slop)
			target = joint.upperTranslation;
		else if (translation < joint.lowerTranslation - slop)
			target = joint.lowerTranslation;
		else
			return;

		float error = translation - target;
		float corrected = error > 0.0f ? error - slop : error + slop;
		float a1 = nVector2.Cross(d + rA, axis);
		float a2 = hasBodyB ? nVector2.Cross(rB, axis) : 0.0f;
		float axialInverseK = invMassA + invMassB + invInertiaA * a1 * a1 + invInertiaB * a2 * a2;
		if (axialInverseK <= Epsilon)
			return;

		float limited = Math.Clamp(corrected * JointPositionRecovery, -MaxJointPositionCorrection, MaxJointPositionCorrection);
		float axialCorrection = limited / axialInverseK;

		if (invMassA != 0.0f)
			storage.positions[indexA] = positionA + axis * (axialCorrection * invMassA);
		if (invInertiaA != 0.0f)
			storage.rotations[indexA] = rotationA + a1 * axialCorrection * invInertiaA;
		if (hasBodyB)
		{
			if (invMassB != 0.0f)
				storage.positions[indexB] = positionB - axis * (axialCorrection * invMassB);
			if (invInertiaB != 0.0f)
				storage.rotations[indexB] = rotationB - a2 * axialCorrection * invInertiaB;
		}
	}

	// NGS position correction for a Wheel joint: the soft suspension is
	// velocity-only, so only the perpendicular lock is corrected; a rigid
	// suspension (frequency 0) also removes the axial separation.
	private void SolveWheelPosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.wheelJoints.Count)
			return;

		var joint = ref joints.wheelJoints[meta.poolIndex];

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

		nVector2 rA = worldA - positionA;
		nVector2 rB = hasBodyB ? worldB - positionB : .Zero;
		nVector2 d = worldB - worldA;
		nVector2 axis = joint.localAxisA.Rotate(rotationA);
		nVector2 perp = .(axis.y, -axis.x);

		float invMassA = storage.invMasses[indexA];
		float invInertiaA = storage.invInertias[indexA];
		float invMassB = hasBodyB ? storage.invMasses[indexB] : 0.0f;
		float invInertiaB = hasBodyB ? storage.invInertias[indexB] : 0.0f;

		float slop = PhysicsSettings.JointLinearSlop;
		float perpError = nVector2.Dot(perp, d);
		if (Math.Abs(perpError) > slop)
		{
			float s1 = nVector2.Cross(d + rA, perp);
			float s2 = hasBodyB ? nVector2.Cross(rB, perp) : 0.0f;
			float inverseK = invMassA + invMassB + invInertiaA * s1 * s1 + invInertiaB * s2 * s2;
			if (inverseK > Epsilon)
			{
				float corrected = perpError > 0.0f ? perpError - slop : perpError + slop;
				float limited = Math.Clamp(corrected * JointPositionRecovery, -MaxJointPositionCorrection, MaxJointPositionCorrection);
				float correction = limited / inverseK;

				if (invMassA != 0.0f)
					storage.positions[indexA] = positionA + perp * (correction * invMassA);
				if (invInertiaA != 0.0f)
					storage.rotations[indexA] = rotationA + s1 * correction * invInertiaA;
				if (hasBodyB)
				{
					if (invMassB != 0.0f)
						storage.positions[indexB] = positionB - perp * (correction * invMassB);
					if (invInertiaB != 0.0f)
						storage.rotations[indexB] = rotationB - s2 * correction * invInertiaB;
				}
			}
		}

		// A rigid suspension (frequency 0) also closes the axial separation.
		if (joint.frequency <= 0.0f)
		{
			positionA = storage.positions[indexA];
			rotationA = storage.rotations[indexA];
			worldA = positionA + joint.localAnchorA.Rotate(rotationA);
			if (hasBodyB)
			{
				positionB = storage.positions[indexB];
				rotationB = storage.rotations[indexB];
				worldB = positionB + joint.localAnchorB.Rotate(rotationB);
			}
			else
				worldB = joint.worldAnchorB;

			rA = worldA - positionA;
			rB = hasBodyB ? worldB - positionB : .Zero;
			d = worldB - worldA;
			axis = joint.localAxisA.Rotate(rotationA);

			float axialError = nVector2.Dot(axis, d);
			if (Math.Abs(axialError) > slop)
			{
				float a1 = nVector2.Cross(d + rA, axis);
				float a2 = hasBodyB ? nVector2.Cross(rB, axis) : 0.0f;
				float inverseK = invMassA + invMassB + invInertiaA * a1 * a1 + invInertiaB * a2 * a2;
				if (inverseK > Epsilon)
				{
					float corrected = axialError > 0.0f ? axialError - slop : axialError + slop;
					float limited = Math.Clamp(corrected * JointPositionRecovery, -MaxJointPositionCorrection, MaxJointPositionCorrection);
					float correction = limited / inverseK;

					if (invMassA != 0.0f)
						storage.positions[indexA] = positionA + axis * (correction * invMassA);
					if (invInertiaA != 0.0f)
						storage.rotations[indexA] = rotationA + a1 * correction * invInertiaA;
					if (hasBodyB)
					{
						if (invMassB != 0.0f)
							storage.positions[indexB] = positionB - axis * (correction * invMassB);
						if (invInertiaB != 0.0f)
							storage.rotations[indexB] = rotationB - a2 * correction * invInertiaB;
					}
				}
			}
		}
	}

	// NGS position correction for a rigid Weld joint: one 2x2 point correction
	// that makes the anchors coincident, followed by an angular-equality
	// correction that restores referenceAngle. Soft welds never reach this pass.
	private void SolveWeldPosition(BodyStorage storage, JointMeta meta)
	{
		if (meta.poolIndex < 0 || meta.poolIndex >= joints.weldJoints.Count)
			return;

		var joint = ref joints.weldJoints[meta.poolIndex];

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

		// Angular equality at referenceAngle.
		float currentRotationA = storage.rotations[indexA];
		float currentRotationB = hasBodyB ? storage.rotations[indexB] : 0.0f;
		float angle = hasBodyB
			? currentRotationB - currentRotationA - joint.referenceAngle
			: currentRotationA - joint.referenceAngle;

		float angularSlop = PhysicsSettings.JointAngularSlop;
		float positionDelta = 0.0f;
		if (angle > angularSlop)
			positionDelta = -((angle - angularSlop) * JointPositionRecovery);
		else if (angle < -angularSlop)
			positionDelta = -((angle + angularSlop) * JointPositionRecovery);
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
			else if (meta.type == .Prismatic && meta.poolIndex >= 0 && meta.poolIndex < joints.prismaticJoints.Count)
			{
				var joint = ref joints.prismaticJoints[meta.poolIndex];
				float perpImpulse = 0.0f;
				float angularImpulse = 0.0f;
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
						case RolePrismaticPerp:
							perpImpulse = accumulated;
						case RolePrismaticAngular:
							angularImpulse = accumulated;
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

				joint.perpImpulse = perpImpulse;
				joint.angularImpulse = angularImpulse;
				joint.lowerImpulse = lowerImpulse;
				joint.upperImpulse = upperImpulse;
				joint.motorImpulse = motorImpulse;

				float axialImpulse = Math.Abs(lowerImpulse) + Math.Abs(upperImpulse) + Math.Abs(motorImpulse);
				joint.reactionImpulse = Math.Sqrt(perpImpulse * perpImpulse + axialImpulse * axialImpulse);
				joint.reactionTorqueImpulse = Math.Abs(angularImpulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = deltaTime > 0.0f ? joint.reactionTorqueImpulse / deltaTime : 0.0f;
			}
			else if (meta.type == .Wheel && meta.poolIndex >= 0 && meta.poolIndex < joints.wheelJoints.Count)
			{
				var joint = ref joints.wheelJoints[meta.poolIndex];
				float perpImpulse = 0.0f;
				float springImpulse = 0.0f;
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
						case RoleWheelPerp:
							perpImpulse = accumulated;
						case RoleSpring:
							springImpulse = accumulated;
						case RoleMotor:
							motorImpulse = accumulated;
						default:
							break;
						}
					}
				}

				joint.perpImpulse = perpImpulse;
				joint.springImpulse = springImpulse;
				joint.motorImpulse = motorImpulse;
				joint.reactionImpulse = Math.Sqrt(perpImpulse * perpImpulse + springImpulse * springImpulse);
				joint.reactionTorqueImpulse = Math.Abs(motorImpulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = deltaTime > 0.0f ? joint.reactionTorqueImpulse / deltaTime : 0.0f;
			}
			else if (meta.type == .Weld && meta.poolIndex >= 0 && meta.poolIndex < joints.weldJoints.Count)
			{
				var joint = ref joints.weldJoints[meta.poolIndex];
				nVector2 pointImpulse = .Zero;
				float angularImpulse = 0.0f;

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
						case RolePointX:
							pointImpulse.x = accumulated;
						case RolePointY:
							pointImpulse.y = accumulated;
						case RoleAngular:
							angularImpulse = accumulated;
						default:
							break;
						}
					}
				}

				joint.pointImpulse = pointImpulse;
				joint.angularImpulse = angularImpulse;
				joint.reactionImpulse = pointImpulse.Length;
				joint.reactionTorqueImpulse = Math.Abs(angularImpulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = deltaTime > 0.0f ? joint.reactionTorqueImpulse / deltaTime : 0.0f;
			}
			else if (meta.type == .Friction && meta.poolIndex >= 0 && meta.poolIndex < joints.frictionJoints.Count)
			{
				var joint = ref joints.frictionJoints[meta.poolIndex];
				nVector2 linearImpulse = .Zero;
				float angularImpulse = 0.0f;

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
						case RolePointX:
							linearImpulse.x = accumulated;
						case RolePointY:
							linearImpulse.y = accumulated;
						case RoleAngular:
							angularImpulse = accumulated;
						default:
							break;
						}
					}
				}

				joint.linearImpulse = linearImpulse;
				joint.angularImpulse = angularImpulse;
				joint.reactionImpulse = linearImpulse.Length;
				joint.reactionTorqueImpulse = Math.Abs(angularImpulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = deltaTime > 0.0f ? joint.reactionTorqueImpulse / deltaTime : 0.0f;
			}
			else if (meta.type == .Motor && meta.poolIndex >= 0 && meta.poolIndex < joints.motorJoints.Count)
			{
				var joint = ref joints.motorJoints[meta.poolIndex];
				nVector2 linearImpulse = .Zero;
				float angularImpulse = 0.0f;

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
						case RolePointX:
							linearImpulse.x = accumulated;
						case RolePointY:
							linearImpulse.y = accumulated;
						case RoleAngular:
							angularImpulse = accumulated;
						default:
							break;
						}
					}
				}

				joint.linearImpulse = linearImpulse;
				joint.angularImpulse = angularImpulse;
				joint.reactionImpulse = linearImpulse.Length;
				joint.reactionTorqueImpulse = Math.Abs(angularImpulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = deltaTime > 0.0f ? joint.reactionTorqueImpulse / deltaTime : 0.0f;
			}
			else if (meta.type == .Pulley && meta.poolIndex >= 0 && meta.poolIndex < joints.pulleyJoints.Count)
			{
				var joint = ref joints.pulleyJoints[meta.poolIndex];
				joint.impulse = impulse;
				joint.reactionImpulse = Math.Abs(impulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = 0.0f;
			}
			else if (meta.type == .Gear && meta.poolIndex >= 0 && meta.poolIndex < joints.gearJoints.Count)
			{
				var joint = ref joints.gearJoints[meta.poolIndex];
				joint.impulse = impulse;
				joint.reactionImpulse = Math.Abs(impulse);
				force = deltaTime > 0.0f ? joint.reactionImpulse / deltaTime : 0.0f;
				torque = 0.0f;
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
