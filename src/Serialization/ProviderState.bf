using System;
using System.Collections;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;
using Stampede2D.Globals;
using Stampede2D.Joints;
using Stampede2D.Serialization;

namespace Stampede2D;

public enum ProviderCapabilities
{
	None = 0,
	// Same state + same commands give the same hashes (verified on linux-x64).
	DeterministicStep = 1,
	// RestoreState resumes bit-for-bit. The contact filter delegate and queued,
	// not yet applied commands are host-owned and not part of the state.
	ExactState = 2,
	// BodyId / ShapeId / JointId and existing tokens survive a restore. Objects
	// spawned after one get fresh tokens: tokens are never reused.
	FixedIds = 4
}

// Byte-span state for rollback and lockstep hosts. Layout (little-endian):
//   magic u32, version u32, total length u32, FNV-1a64 of the rest,
//   PhysicsSnapshot bytes, then a fixed-size world settings trailer.
// shortcut: the checksum catches truncation and corruption, not a crafted
// payload; validate counts and indices before loading state from untrusted peers.
extension PhysicsWorld
{
	public const uint32 StateMagic = 0x53324850; // "PH2S"
	// Bump when the header or trailer changes; PhysicsSnapshot versions itself.
	public const uint32 StateVersion = 2;
	private const int StateHeaderSize = 20;
	private const int StateTrailerSize = 84;

	private List<uint8> stateBuffer = new .() ~ delete _;

	public ProviderCapabilities Capabilities => .DeterministicStep | .ExactState | .FixedIds;

	// Exact byte size SaveState needs right now. Costs one serialization.
	public int StateSize
	{
		get
		{
			using (syncMonitor.Enter())
			{
				BuildState();
				return StateHeaderSize + stateBuffer.Count;
			}
		}
	}

	// Grows the scratch buffer once so later saves of up to byteCount do not allocate.
	public void ReserveState(int byteCount)
	{
		using (syncMonitor.Enter())
			stateBuffer.Reserve(byteCount);
	}

	// Returns the bytes written, or -1 (output untouched) when output is too small.
	public int SaveState(Span<uint8> output)
	{
		using (syncMonitor.Enter())
		{
			BuildState();
			int size = StateHeaderSize + stateBuffer.Count;
			if (output.Length < size)
				return -1;

			Span<uint8> body = stateBuffer;
			body.CopyTo(output.Slice(StateHeaderSize));
			WriteLittle(output, 0, StateMagic, 4);
			WriteLittle(output, 4, StateVersion, 4);
			WriteLittle(output, 8, (uint64)size, 4);
			WriteLittle(output, 12, Checksum(body), 8);
			return size;
		}
	}

	// data must be exactly the bytes SaveState wrote. False leaves the world as it was.
	public bool RestoreState(Span<uint8> data)
	{
		using (syncMonitor.Enter())
		{
			if (data.Length < StateHeaderSize + StateTrailerSize
				|| ReadLittle(data, 0, 4) != StateMagic || ReadLittle(data, 4, 4) != StateVersion
				|| ReadLittle(data, 8, 4) != (uint64)data.Length)
				return false;
			Span<uint8> body = data.Slice(StateHeaderSize);
			if (ReadLittle(data, 12, 8) != Checksum(body))
				return false;

			return RestoreBody(body);
		}
	}

	// Snapshot plus settings trailer, as BuildState wrote it. Caller holds syncMonitor.
	private bool RestoreBody(Span<uint8> body)
	{
		int snapshotLength = body.Length - StateTrailerSize;
		PhysicsSnapshot.Reader reader = .(body.Slice(snapshotLength));
		Vector2D gravityValue = default;
		float deltaTime = default;
		AABB bounds = default;
		bool useBounds = default;
		uint8 boundsMode = default;
		float limit = default;
		SolverSettings settings = .();
		uint32 lastToken = default;
		bool fixedOnlyCcd = default;
		if (!reader.ReadVector(out gravityValue) || !reader.ReadFloat(out deltaTime)
			|| !reader.ReadAABB(out bounds) || !reader.ReadBool(out useBounds)
			|| !reader.ReadU8(out boundsMode) || !reader.ReadFloat(out limit)
			|| !reader.ReadI32(out settings.velocityIterations) || !reader.ReadI32(out settings.positionIterations)
			|| !reader.ReadI32(out settings.subSteps) || !reader.ReadFloat(out settings.contactHertz)
			|| !reader.ReadFloat(out settings.contactDampingRatio) || !reader.ReadFloat(out settings.maxCorrection)
			|| !reader.ReadFloat(out settings.restitutionThreshold) || !reader.ReadFloat(out settings.jointRecovery)
			|| !reader.ReadFloat(out settings.linearSleepThreshold) || !reader.ReadFloat(out settings.angularSleepThreshold)
			|| !reader.ReadFloat(out settings.speculativeDistance) || !reader.ReadBool(out settings.internalEdgeRemoval)
			|| !reader.ReadU32(out lastToken) || !reader.ReadBool(out fixedOnlyCcd))
			return false;
		if (!settings.IsValid || !(deltaTime > 0.0f) || boundsMode > (uint8)WorldBoundsMode.Unbounded)
			return false;

		// Checks its own magic and version before touching the world.
		uint64 restoredTick;
		if (!PhysicsSnapshot.Restore(storage, shapes, joints, out restoredTick, warmStartImpulses, pairStates, body.Slice(0, snapshotLength)))
			return false;

		worldGravity = gravityValue;
		stepDeltaTime = deltaTime;
		worldBounds = bounds;
		useWorldBounds = useBounds;
		worldBoundsMode = (WorldBoundsMode)boundsMode;
		maxCoordinate = limit;
		solverTunables = settings;
		fixedOnlyAutomaticCcd = fixedOnlyCcd;
		TokenSource.AdvanceTo(lastToken);
		FinishRestore(restoredTick);
		return true;
	}

	private void BuildState()
	{
		PhysicsSnapshot.Save(storage, shapes, joints, tickCount, warmStartImpulses, pairStates, stateBuffer);

		PhysicsSnapshot.Writer writer = .(stateBuffer, false);
		writer.WriteVector(worldGravity);
		writer.WriteFloat(stepDeltaTime);
		writer.WriteAABB(worldBounds);
		writer.WriteBool(useWorldBounds);
		writer.WriteU8((uint8)worldBoundsMode);
		writer.WriteFloat(maxCoordinate);
		writer.WriteI32(solverTunables.velocityIterations);
		writer.WriteI32(solverTunables.positionIterations);
		writer.WriteI32(solverTunables.subSteps);
		writer.WriteFloat(solverTunables.contactHertz);
		writer.WriteFloat(solverTunables.contactDampingRatio);
		writer.WriteFloat(solverTunables.maxCorrection);
		writer.WriteFloat(solverTunables.restitutionThreshold);
		writer.WriteFloat(solverTunables.jointRecovery);
		writer.WriteFloat(solverTunables.linearSleepThreshold);
		writer.WriteFloat(solverTunables.angularSleepThreshold);
		writer.WriteFloat(solverTunables.speculativeDistance);
		writer.WriteBool(solverTunables.internalEdgeRemoval);
		writer.WriteU32(TokenSource.Last);
		writer.WriteBool(fixedOnlyAutomaticCcd);
	}

	private static void WriteLittle(Span<uint8> output, int offset, uint64 value, int byteCount)
	{
		for (int i < byteCount)
			output[offset + i] = (uint8)(value >> (i * 8));
	}

	private static uint64 ReadLittle(Span<uint8> data, int offset, int byteCount)
	{
		uint64 value = 0;
		for (int i < byteCount)
			value |= (uint64)data[offset + i] << (i * 8);
		return value;
	}

	private static uint64 Checksum(Span<uint8> data)
	{
		uint64 hash = 0xCBF29CE484222325UL;
		for (uint8 value in data)
			hash = (hash ^ value) &* 0x100000001B3UL;
		return hash;
	}
}
