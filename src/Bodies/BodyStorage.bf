using System;
using System.Collections;
using _2DPhysics.Colliders;

namespace _2DPhysics.Bodies;

public enum BodyFlags : uint8
{
	None = 0,
	IsStatic = 1,
	FreezeRotation = 2
}

public struct BodyTransform
{
	public nVector2 position;
	public float rotation;

	public this(nVector2 position, float rotation)
	{
		this.position = position;
		this.rotation = rotation;
	}
}

// Structure of Arrays body storage. Slots are indexed by BodyId.index and reused
// through a free list, so the simulation data stays contiguous and cache friendly.
public class BodyStorage
{
	public List<nVector2> positions = new .() ~ delete _;
	public List<nVector2> prevPositions = new .() ~ delete _;
	public List<nVector2> velocities = new .() ~ delete _;
	public List<float> rotations = new .() ~ delete _;
	public List<float> prevRotations = new .() ~ delete _;
	public List<float> angularVelocities = new .() ~ delete _;
	public List<float> masses = new .() ~ delete _;
	public List<float> invMasses = new .() ~ delete _;
	public List<float> invInertias = new .() ~ delete _;
	public List<float> gravityScales = new .() ~ delete _;
	public List<BodyFlags> flags = new .() ~ delete _;
	public List<ColliderType> colliderTypes = new .() ~ delete _;
	public List<int> shapeIndices = new .() ~ delete _;
	public List<uint32> generations = new .() ~ delete _;
	public List<bool> active = new .() ~ delete _;

	public List<CircleShape> circleShapes = new .() ~ delete _;
	public List<BoxShape> boxShapes = new .() ~ delete _;

	// Interpolation snapshots: backBuffer is the previous step, frontBuffer is the current step.
	public List<BodyTransform> frontBuffer = new .() ~ delete _;
	public List<BodyTransform> backBuffer = new .() ~ delete _;

	private List<int> freeSlots = new .() ~ delete _;
	private List<int> freeCircleShapes = new .() ~ delete _;
	private List<int> freeBoxShapes = new .() ~ delete _;

	public BodyId Create(nVector2 position, float mass, bool isStatic, float gravityScale, bool freezeRotation)
	{
		int index = AllocateSlot();

		active[index] = true;
		positions[index] = position;
		prevPositions[index] = position;
		velocities[index] = .Zero;
		rotations[index] = 0.0f;
		prevRotations[index] = 0.0f;
		angularVelocities[index] = 0.0f;
		masses[index] = mass;
		invMasses[index] = 1.0f;
		invInertias[index] = 0.0f;
		gravityScales[index] = gravityScale;
		flags[index] = isStatic ? BodyFlags.IsStatic : BodyFlags.None;
		if (freezeRotation)
			flags[index] = flags[index] | BodyFlags.FreezeRotation;
		colliderTypes[index] = .None;
		shapeIndices[index] = -1;
		frontBuffer[index] = .(position, 0.0f);
		backBuffer[index] = .(position, 0.0f);

		RecalculateMassData(index);
		return .((uint32)index, generations[index]);
	}

	public void Destroy(BodyId id)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		ReleaseShape(index);
		active[index] = false;
		generations[index]++;
		if (generations[index] == 0)
			generations[index] = 1;
		freeSlots.Add(index);
	}

	public void SetCircleShape(BodyId id, CircleShape shape)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		ReleaseShape(index);

		int shapeIndex;
		if (freeCircleShapes.Count > 0)
			shapeIndex = freeCircleShapes.PopBack();
		else
			shapeIndex = circleShapes.Count;

		while (circleShapes.Count <= shapeIndex)
			circleShapes.Add(CircleShape(0.0f));

		circleShapes[shapeIndex] = shape;
		colliderTypes[index] = .Circle;
		shapeIndices[index] = shapeIndex;
		RecalculateMassData(index);
	}

	public void SetBoxShape(BodyId id, BoxShape shape)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		ReleaseShape(index);

		int shapeIndex;
		if (freeBoxShapes.Count > 0)
			shapeIndex = freeBoxShapes.PopBack();
		else
			shapeIndex = boxShapes.Count;

		while (boxShapes.Count <= shapeIndex)
			boxShapes.Add(BoxShape(0.0f, 0.0f));

		boxShapes[shapeIndex] = shape;
		colliderTypes[index] = .Box;
		shapeIndices[index] = shapeIndex;
		RecalculateMassData(index);
	}

	public void SetRotation(BodyId id, float rotation)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		rotations[index] = rotation;
		prevRotations[index] = rotation;
		frontBuffer[index] = .(positions[index], rotation);
		backBuffer[index] = .(positions[index], rotation);
	}

	public void SetPosition(BodyId id, nVector2 position)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		positions[index] = position;
		prevPositions[index] = position;
		frontBuffer[index] = .(position, rotations[index]);
		backBuffer[index] = .(position, rotations[index]);
	}

	public void SetVelocity(BodyId id, nVector2 velocity)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		velocities[index] = velocity;
	}

	public void SetAngularVelocity(BodyId id, float angularVelocity)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		angularVelocities[index] = angularVelocity;
	}

	public void SetMass(BodyId id, float mass)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		masses[index] = mass;
		RecalculateMassData(index);
	}

	public void SetGravityScale(BodyId id, float gravityScale)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		gravityScales[index] = gravityScale;
	}

	public void SetStatic(BodyId id, bool isStatic)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		SetFlags(index, isStatic, flags[index].HasFlag(.FreezeRotation));
		RecalculateMassData(index);
	}

	public void SetFreezeRotation(BodyId id, bool freezeRotation)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return;

		SetFlags(index, flags[index].HasFlag(.IsStatic), freezeRotation);
		RecalculateMassData(index);
	}

	public bool IsValid(BodyId id)
	{
		int index;
		return TryGetIndex(id, out index);
	}

	public bool TryGetPosition(BodyId id, out nVector2 position)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			position = .Zero;
			return false;
		}

		position = positions[index];
		return true;
	}

	public bool TryGetRotation(BodyId id, out float rotation)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			rotation = 0.0f;
			return false;
		}

		rotation = rotations[index];
		return true;
	}

	public bool TryGetVelocity(BodyId id, out nVector2 velocity)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			velocity = .Zero;
			return false;
		}

		velocity = velocities[index];
		return true;
	}

	public bool TryGetAngularVelocity(BodyId id, out float angularVelocity)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			angularVelocity = 0.0f;
			return false;
		}

		angularVelocity = angularVelocities[index];
		return true;
	}

	public bool TryGetMass(BodyId id, out float mass)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			mass = 0.0f;
			return false;
		}

		mass = masses[index];
		return true;
	}

	public bool TryGetGravityScale(BodyId id, out float gravityScale)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			gravityScale = 0.0f;
			return false;
		}

		gravityScale = gravityScales[index];
		return true;
	}

	public bool IsStatic(BodyId id)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return false;
		return flags[index].HasFlag(.IsStatic);
	}

	public bool IsRotationFrozen(BodyId id)
	{
		int index;
		if (!TryGetIndex(id, out index))
			return false;
		return flags[index].HasFlag(.FreezeRotation);
	}

	public bool TryGetIndex(BodyId id, out int index)
	{
		index = (int)id.index;
		if (!id.IsValid || index < 0 || index >= generations.Count)
			return false;
		if (!active[index] || generations[index] != id.generation)
			return false;
		return true;
	}

	public BodyId GetId(int index)
	{
		return .((uint32)index, generations[index]);
	}

	public bool TryGetRenderTransform(BodyId id, float alpha, out nVector2 outPos, out float outRotation)
	{
		int index;
		if (!TryGetIndex(id, out index))
		{
			outPos = .Zero;
			outRotation = 0.0f;
			return false;
		}

		BodyTransform previous = backBuffer[index];
		BodyTransform current = frontBuffer[index];
		outPos = nVector2.Lerp(previous.position, current.position, alpha);
		outRotation = Math.Lerp(previous.rotation, current.rotation, alpha);
		return true;
	}

	public float GetRestitution(int index)
	{
		if (colliderTypes[index] == .Circle)
			return circleShapes[shapeIndices[index]].restitution;
		if (colliderTypes[index] == .Box)
			return boxShapes[shapeIndices[index]].restitution;
		return 0.5f;
	}

	public float GetFriction(int index)
	{
		if (colliderTypes[index] == .Circle)
			return circleShapes[shapeIndices[index]].friction;
		if (colliderTypes[index] == .Box)
			return boxShapes[shapeIndices[index]].friction;
		return 0.4f;
	}

	public AABB ComputeAABB(int index)
	{
		nVector2 position = positions[index];
		if (colliderTypes[index] == .Circle)
			return circleShapes[shapeIndices[index]].ComputeAABB(position);
		if (colliderTypes[index] == .Box)
			return boxShapes[shapeIndices[index]].ComputeAABB(position, rotations[index]);
		return .(position, position);
	}

	// Writes the current simulation state into the back buffer and swaps it to the
	// front, leaving front = current step and back = previous step for interpolation.
	public void PublishRenderState()
	{
		for (int i = 0; i < generations.Count; i++)
		{
			if (!active[i])
				continue;
			backBuffer[i] = .(positions[i], rotations[i]);
		}

		var previousFront = frontBuffer;
		frontBuffer = backBuffer;
		backBuffer = previousFront;
	}

	private void SetFlags(int index, bool isStatic, bool freezeRotation)
	{
		BodyFlags value = .None;
		if (isStatic)
			value = value | BodyFlags.IsStatic;
		if (freezeRotation)
			value = value | BodyFlags.FreezeRotation;
		flags[index] = value;
	}

	public void RecalculateMassData(int index)
	{		bool isStatic = flags[index].HasFlag(.IsStatic);
		bool freezeRotation = flags[index].HasFlag(.FreezeRotation);
		float mass = masses[index];

		if (isStatic || mass <= 0.0f)
		{
			invMasses[index] = 0.0f;
			invInertias[index] = 0.0f;
			return;
		}

		invMasses[index] = 1.0f / mass;

		if (freezeRotation || colliderTypes[index] == .None)
		{
			invInertias[index] = 0.0f;
			return;
		}

		float inertia;
		if (colliderTypes[index] == .Circle)
			inertia = circleShapes[shapeIndices[index]].ComputeInertia(mass);
		else
			inertia = boxShapes[shapeIndices[index]].ComputeInertia(mass);

		invInertias[index] = (inertia > 0.00001f) ? (1.0f / inertia) : 0.0f;
	}

	private int AllocateSlot()
	{
		int index;
		if (freeSlots.Count > 0)
			index = freeSlots.PopBack();
		else
			index = generations.Count;

		EnsureSlot(index);
		generations[index]++;
		if (generations[index] == 0)
			generations[index] = 1;
		return index;
	}

	private void EnsureSlot(int index)
	{
		while (positions.Count <= index)
		{
			positions.Add(.Zero);
			prevPositions.Add(.Zero);
			velocities.Add(.Zero);
			rotations.Add(0.0f);
			prevRotations.Add(0.0f);
			angularVelocities.Add(0.0f);
			masses.Add(1.0f);
			invMasses.Add(1.0f);
			invInertias.Add(0.0f);
			gravityScales.Add(1.0f);
			flags.Add(.None);
			colliderTypes.Add(.None);
			shapeIndices.Add(-1);
			generations.Add(0);
			active.Add(false);
			frontBuffer.Add(BodyTransform(.Zero, 0.0f));
			backBuffer.Add(BodyTransform(.Zero, 0.0f));
		}
	}

	private void ReleaseShape(int index)
	{
		if (colliderTypes[index] == .Circle && shapeIndices[index] >= 0)
			freeCircleShapes.Add(shapeIndices[index]);
		else if (colliderTypes[index] == .Box && shapeIndices[index] >= 0)
			freeBoxShapes.Add(shapeIndices[index]);

		colliderTypes[index] = .None;
		shapeIndices[index] = -1;
	}
}
