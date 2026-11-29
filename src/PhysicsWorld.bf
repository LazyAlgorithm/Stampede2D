using System;
using System.Collections;
using System.Diagnostics;
using System.Threading;
using _2DPhysics.Globals;
using _2DPhysics.Bodies;
using _2DPhysics.Colliders;
using _2DPhysics.Collision;
using _2DPhysics.Serialization;
using _2DPhysics.Threading;

namespace _2DPhysics;

public class PhysicsWorld
{
	private volatile bool running = false;
	private Thread simThread ~ delete _;
	private Monitor syncMonitor = new .() ~ delete _;

	private ShapeStorage shapes = new .() ~ delete _;
	private BodyStorage storage ~ delete _;

	private CommandQueue commands = new .() ~ delete _;
	private List<uint8> snapshotBuffer = new .() ~ delete _;
	private BroadphaseSAP broadphase = new .() ~ delete _;

	// Persistent worker pool. It is created in the constructor (or recreated by
	// SetWorkerCount()) and every parallel stage of Step() dispatches into it.
	// workerCount == 0 selects the deterministic inline parity mode.
	private JobSystem jobs ~ delete _;

	// One reusable manifold list per narrowphase slice. A slice is a contiguous
	// range of broadphase candidate pairs; slices are merged in slice order, so
	// the manifold order never depends on which worker ran which slice. Slicing
	// also keeps every pair output in its own consecutive, disjoint region.
	private List<List<ContactManifold>> workerManifolds = new .() ~ delete _;
	private List<int> sliceStarts = new .() ~ delete _;

	// Every solid manifold of the current tick, in broadphase pair order. The
	// solver resolves them after narrowphase so all velocity iterations see the
	// same constraint set.
	private List<ContactManifold> stepManifolds = new .() ~ delete _;

	// Deterministic greedy coloring of stepManifolds for the per-color parallel
	// velocity and NGS solvers.
	private ConstraintGraph constraintGraph = new .() ~ delete _;

	// Solver block index range per color. Blocks are stored color-major, so one
	// DispatchRange call covers exactly one color batch.
	private List<int> colorBlockStarts = new .() ~ delete _;

	private ImpulseSolver solver = new .() ~ delete _;

	// Reusable per-tick contact/sensor event buffers, cleared at the start of each
	// Step() and filled during the serial manifold merge.
	private PhysicsEventBuffer eventBuffer = new .() ~ delete _;

	// Warm-start manifolds from the previous tick, keyed by
	// ContactManifold.ComputeCacheKey(pairKey, subKey). The solver only ever does
	// point lookups here; iteration order never affects physics. Snapshot restore
	// rebuilds it from warmStartImpulses.
	public Dictionary<uint64, ContactManifold> manifoldCache = new .() ~ delete _;

	// Flat, deterministic mirror of manifoldCache used by PhysicsSnapshot (and
	// the state hash format's rollback story): one entry per contact point.
	public List<WarmStartImpulse> warmStartImpulses = new .() ~ delete _;

	private uint64 tickCount = 0;

	private Stopwatch stopwatch = new .() ~ delete _;
	private double lastStepTime = 0.0;

	public AABB worldBounds = .(.(0.0f, 0.0f), .(16.0f, 12.0f));
	public bool useWorldBounds = true;

	// Each worker receives this many narrowphase slices so the pool's chunked
	// range claiming still spreads candidate pairs across threads.
	private const int SlicesPerWorker = 8;

	// Upper bound on reusable slice lists, which keeps the per-slice buffers
	// bounded on machines with very many cores.
	private const int MaxManifoldSlices = 512;

	// Initial capacity of each slice list, so the zero-allocation steady state is
	// reached immediately instead of growing every slice on its first contact.
	private const int SliceListReserve = 8;

	// workerCount -1 selects the automatic "logical CPUs - 1" pool; 0 selects the
	// deterministic inline parity mode.
	public this(int32 workerCount = -1)
	{
		storage = new .(shapes);
		jobs = new .(ResolveWorkerCount(workerCount));
		ResetSlices();
	}

	public int32 WorkerCount => jobs.WorkerCount;

	// Replaces the worker pool, which is only safe between steps. Existing bodies
	// and contacts are untouched; only how the parallel stages are spread changes.
	public void SetWorkerCount(int32 workerCount)
	{
		using (syncMonitor.Enter())
		{
			int32 resolved = ResolveWorkerCount(workerCount);
			if (jobs.WorkerCount == resolved)
				return;

			// Deleting the pool joins its workers. The monitor guarantees no Step()
			// is in flight while it happens.
			delete jobs;
			jobs = new .(resolved);
			ResetSlices();
		}
	}

	private static int32 ResolveWorkerCount(int32 workerCount)
	{
		if (workerCount < 0)
			return JobSystem.ComputeAutomaticWorkerCount();
		return Math.Clamp(workerCount, 0, JobSystem.MaxWorkers);
	}

	private int ComputeMaxSlices()
	{
		if (jobs.WorkerCount == 0)
			return 1;
		return Math.Clamp(jobs.TotalThreadCount * SlicesPerWorker, 1, MaxManifoldSlices);
	}

	// Grows or shrinks the per-slice narrowphase buffers to the current pool size.
	// Only called outside Step() (construction and SetWorkerCount).
	private void ResetSlices()
	{
		int sliceCount = ComputeMaxSlices();
		while (workerManifolds.Count < sliceCount)
		{
			List<ContactManifold> slice = new .();
			slice.Reserve(SliceListReserve);
			workerManifolds.Add(slice);
		}
		while (workerManifolds.Count > sliceCount)
		{
			delete workerManifolds.Back;
			workerManifolds.PopBack();
		}
		sliceStarts.Reserve(sliceCount + 1);
	}

	public float Alpha
	{
		get
		{
			double stepTime;
			using (syncMonitor.Enter())
				stepTime = lastStepTime;

			double elapsed = stopwatch.Elapsed.TotalSeconds - stepTime;
			return Math.Clamp((float)(elapsed / PhysicsSettings.DeltaTime), 0.0f, 1.0f);
		}
	}

	// Number of completed Step() calls. Commands are applied before the physics of
	// the step whose number equals their targetTick, so a command queued for
	// TickCount takes effect at the start of the next Step().
	public uint64 TickCount
	{
		get
		{
			using (syncMonitor.Enter())
				return tickCount;
		}
	}

	public void SetWorldBounds(float widthMeters, float heightMeters)
	{
		using (syncMonitor.Enter())
		{
			worldBounds = .(.(0.0f, 0.0f), .(widthMeters, heightMeters));
			useWorldBounds = true;
		}
	}

	public BodyId CreateBody(nVector2 startPos, float mass = 1.0f, bool isStatic = false, float gravityScale = 1.0f, bool freezeRotation = false)
	{
		using (syncMonitor.Enter())
			return storage.Create(startPos, mass, isStatic, gravityScale, freezeRotation);
	}

	// Preferred API: creates a body and returns a Rigidbody handle that exposes
	// engine-style properties while the actual state stays in the SoA storage.
	public Rigidbody AddBody(nVector2 startPos, float mass = 1.0f, bool isStatic = false, float gravityScale = 1.0f, bool freezeRotation = false)
	{
		using (syncMonitor.Enter())
			return .(this, storage.Create(startPos, mass, isStatic, gravityScale, freezeRotation));
	}

	public void DestroyBody(BodyId id)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.DestroyBody(id));
	}

	public void DestroyBody(Rigidbody body)
	{
		if (body.world == this)
			DestroyBody(body.id);
	}

	public bool IsBodyValid(BodyId id)
	{
		using (syncMonitor.Enter())
			return storage.IsValid(id);
	}

	public void SetCircleShape(BodyId id, float radius, float restitution = 0.6f, float friction = 0.4f, nVector2 offset = .Zero)
	{
		using (syncMonitor.Enter())
			storage.SetCircleShape(id, CircleShape(radius, restitution, friction, offset));
	}

	public void SetBoxShape(BodyId id, float width, float height, float restitution = 0.5f, float friction = 0.4f, nVector2 offset = .Zero)
	{
		using (syncMonitor.Enter())
			storage.SetBoxShape(id, BoxShape(width, height, restitution, friction, offset));
	}

	// Compound API: appends a shape to the body's intrusive shape list and
	// recalculates the body's mass, centroid and inertia.
	public ShapeId AddCircleShape(BodyId id, float radius, float restitution = 0.6f, float friction = 0.4f, nVector2 offset = .Zero, CollisionFilter filter = CollisionFilter.Default)
	{
		using (syncMonitor.Enter())
			return storage.AddCircleShape(id, CircleShape(radius, restitution, friction, offset), filter);
	}

	public ShapeId AddBoxShape(BodyId id, float width, float height, float restitution = 0.5f, float friction = 0.4f, nVector2 offset = .Zero, CollisionFilter filter = CollisionFilter.Default)
	{
		using (syncMonitor.Enter())
			return storage.AddBoxShape(id, BoxShape(width, height, restitution, friction, offset), filter);
	}

	// Capsules are authored as a half-length along the body-local X axis plus a
	// radius and an offset; the storage shape keeps the two local endpoints.
	public ShapeId AddCapsuleShape(BodyId id, float halfLength, float radius, float restitution = 0.6f, float friction = 0.4f, nVector2 offset = .Zero, CollisionFilter filter = CollisionFilter.Default)
	{
		using (syncMonitor.Enter())
			return storage.AddCapsuleShape(id, CapsuleShape.FromCenterHalfLength(offset, halfLength, radius, restitution, friction), filter);
	}

	public ShapeId AddPolygonShape(BodyId id, Span<nVector2> vertices, float restitution = 0.5f, float friction = 0.4f, CollisionFilter filter = CollisionFilter.Default)
	{
		using (syncMonitor.Enter())
			return storage.AddPolygonShape(id, vertices, restitution, friction, filter);
	}

	public ShapeId AddSegmentShape(BodyId id, nVector2 p1, nVector2 p2, float restitution = 0.5f, float friction = 0.4f, CollisionFilter filter = CollisionFilter.Default)
	{
		using (syncMonitor.Enter())
			return storage.AddSegmentShape(id, SegmentShape(p1, p2, restitution, friction), filter);
	}

	public ShapeId AddChainShape(BodyId id, Span<nVector2> vertices, bool loop = false, float restitution = 0.5f, float friction = 0.4f, CollisionFilter filter = CollisionFilter.Default)
	{
		using (syncMonitor.Enter())
			return storage.AddChainShape(id, vertices, loop, restitution, friction, filter);
	}

	public bool RemoveShape(ShapeId shapeId)
	{
		using (syncMonitor.Enter())
		{
			if (!storage.IsShapeValid(shapeId))
				return false;

			QueueLocal(PhysicsCommand.RemoveShape(shapeId));
			return true;
		}
	}

	public bool IsShapeValid(ShapeId shapeId)
	{
		using (syncMonitor.Enter())
			return storage.IsShapeValid(shapeId);
	}

	// Marks a shape as a sensor: it still participates in broadphase/narrowphase
	// and reports SensorEvents, but the solver ignores its manifolds, so sensor
	// zones never deflect anything.
	public bool SetShapeSensor(ShapeId shapeId, bool isSensor)
	{
		using (syncMonitor.Enter())
			return storage.SetShapeSensor(shapeId, isSensor);
	}

	public bool IsShapeSensor(ShapeId shapeId)
	{
		using (syncMonitor.Enter())
			return storage.IsShapeSensor(shapeId);
	}

	// Per-tick contact/sensor events, valid until the next Step(). The buffers are
	// reused, so callers must copy anything they keep.
	public int GetContactEventCount()
	{
		using (syncMonitor.Enter())
			return eventBuffer.contactEvents.Count;
	}

	public bool TryGetContactEvent(int index, out ContactEvent contactEvent)
	{
		using (syncMonitor.Enter())
		{
			if (index < 0 || index >= eventBuffer.contactEvents.Count)
			{
				contactEvent = .();
				return false;
			}

			contactEvent = eventBuffer.contactEvents[index];
			return true;
		}
	}

	public int GetSensorEventCount()
	{
		using (syncMonitor.Enter())
			return eventBuffer.sensorEvents.Count;
	}

	public bool TryGetSensorEvent(int index, out SensorEvent sensorEvent)
	{
		using (syncMonitor.Enter())
		{
			if (index < 0 || index >= eventBuffer.sensorEvents.Count)
			{
				sensorEvent = .();
				return false;
			}

			sensorEvent = eventBuffer.sensorEvents[index];
			return true;
		}
	}

	// Diagnostics for the zero-allocation check: the summed capacity of every
	// reusable per-tick buffer. Once a scene reaches steady state this value must
	// not change across Step() calls.
	public int GetReusableBufferCapacity()
	{
		using (syncMonitor.Enter())
		{
			int total = 0;
			total += commands.GetBufferCapacity();
			total += broadphase.GetBufferCapacity();
			total += stepManifolds.Capacity;
			total += solver.GetBufferCapacity();
			total += eventBuffer.GetBufferCapacity();
			total += warmStartImpulses.Capacity;
			total += snapshotBuffer.Capacity;
			total += constraintGraph.GetBufferCapacity();
			total += sliceStarts.Capacity;
			total += colorBlockStarts.Capacity;
			for (int i = 0; i < workerManifolds.Count; i++)
				total += workerManifolds[i].Capacity;
			return total;
		}
	}

	public int GetManifoldCacheCount()
	{
		using (syncMonitor.Enter())
			return manifoldCache.Count;
	}

	public int GetSolverConstraintCount()
	{
		using (syncMonitor.Enter())
			return solver.ConstraintCount;
	}

	// How many contact constraints of the last Step() found their cached impulse.
	// Equals GetSolverConstraintCount() once a scene's contacts are steady.
	public int GetWarmStartedConstraintCount()
	{
		using (syncMonitor.Enter())
			return solver.warmStartedCount;
	}

	// Number of color batches in the last Step()'s constraint graph.
	public int GetConstraintColorCount()
	{
		using (syncMonitor.Enter())
			return constraintGraph.ColorCount;
	}

	// Verifies the last Step()'s coloring invariant: every solid manifold appears
	// exactly once and no mutable body appears twice within one color batch. Used
	// by the multi-thread parity suite.
	public bool ValidateConstraintColoring()
	{
		using (syncMonitor.Enter())
			return constraintGraph.Validate(storage, stepManifolds);
	}

	public int GetShapeCount(BodyId id)
	{
		using (syncMonitor.Enter())
			return storage.GetShapeCount(id);
	}

	public void SetRotation(BodyId id, float rotationRadians)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetRotation(id, rotationRadians));
	}

	public void SetPosition(BodyId id, nVector2 position)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetPosition(id, position));
	}

	public void SetVelocity(BodyId id, nVector2 velocity)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetVelocity(id, velocity));
	}

	public void SetAngularVelocity(BodyId id, float angularVelocity)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetAngularVelocity(id, angularVelocity));
	}

	public void SetMass(BodyId id, float mass)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetMass(id, mass));
	}

	public void SetGravityScale(BodyId id, float gravityScale)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetGravityScale(id, gravityScale));
	}

	public void SetStatic(BodyId id, bool isStatic)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetStatic(id, isStatic));
	}

	public void SetFreezeRotation(BodyId id, bool freezeRotation)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetFreezeRotation(id, freezeRotation));
	}

	public bool IsStatic(BodyId id)
	{
		using (syncMonitor.Enter())
			return storage.IsStatic(id);
	}

	public bool IsRotationFrozen(BodyId id)
	{
		using (syncMonitor.Enter())
			return storage.IsRotationFrozen(id);
	}

	public bool TryGetPosition(BodyId id, out nVector2 position)
	{
		using (syncMonitor.Enter())
			return storage.TryGetPosition(id, out position);
	}

	public bool TryGetRotation(BodyId id, out float rotation)
	{
		using (syncMonitor.Enter())
			return storage.TryGetRotation(id, out rotation);
	}

	public bool TryGetVelocity(BodyId id, out nVector2 velocity)
	{
		using (syncMonitor.Enter())
			return storage.TryGetVelocity(id, out velocity);
	}

	public bool TryGetAngularVelocity(BodyId id, out float angularVelocity)
	{
		using (syncMonitor.Enter())
			return storage.TryGetAngularVelocity(id, out angularVelocity);
	}

	public bool TryGetMass(BodyId id, out float mass)
	{
		using (syncMonitor.Enter())
			return storage.TryGetMass(id, out mass);
	}

	public bool TryGetGravityScale(BodyId id, out float gravityScale)
	{
		using (syncMonitor.Enter())
			return storage.TryGetGravityScale(id, out gravityScale);
	}

	public bool TryGetInertia(BodyId id, out float inertia)
	{
		using (syncMonitor.Enter())
			return storage.TryGetInertia(id, out inertia);
	}

	public bool TryGetCenterOfMass(BodyId id, out nVector2 centerOfMass)
	{
		using (syncMonitor.Enter())
			return storage.TryGetCenterOfMass(id, out centerOfMass);
	}

	public bool TryGetBodyAABB(BodyId id, out AABB aabb)
	{
		using (syncMonitor.Enter())
		{
			int index;
			if (!storage.TryGetIndex(id, out index))
			{
				aabb = .(.Zero, .Zero);
				return false;
			}

			aabb = storage.ComputeAABB(index);
			return true;
		}
	}

	public AABB GetBodyAABB(BodyId id)
	{
		AABB aabb;
		if (TryGetBodyAABB(id, out aabb))
			return aabb;
		return .(.Zero, .Zero);
	}

	public void SetLinearDamping(BodyId id, float damping)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetLinearDamping(id, damping));
	}

	public void SetAngularDamping(BodyId id, float damping)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.SetAngularDamping(id, damping));
	}

	public bool TryGetLinearDamping(BodyId id, out float damping)
	{
		using (syncMonitor.Enter())
			return storage.TryGetLinearDamping(id, out damping);
	}

	public bool TryGetAngularDamping(BodyId id, out float damping)
	{
		using (syncMonitor.Enter())
			return storage.TryGetAngularDamping(id, out damping);
	}

	public void ApplyForce(BodyId id, nVector2 force)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.ApplyForce(id, force));
	}

	public void ApplyTorque(BodyId id, float torque)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.ApplyTorque(id, torque));
	}

	public void ApplyForceAtPoint(BodyId id, nVector2 force, nVector2 worldPoint)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.ApplyForceAtPoint(id, force, worldPoint));
	}

	public void ApplyImpulse(BodyId id, nVector2 impulse)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.ApplyImpulse(id, impulse));
	}

	public void ApplyAngularImpulse(BodyId id, float angularImpulse)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.ApplyAngularImpulse(id, angularImpulse));
	}

	public void ClearForces(BodyId id)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.ClearForces(id));
	}

	public void WakeBody(BodyId id)
	{
		using (syncMonitor.Enter())
			QueueLocal(PhysicsCommand.WakeBody(id));
	}

	public bool IsBodySleeping(BodyId id)
	{
		using (syncMonitor.Enter())
			return storage.IsSleeping(id);
	}

	public int GetSleepingBodyCount()
	{
		using (syncMonitor.Enter())
		{
			int count = 0;
			for (int i = 0; i < storage.generations.Count; i++)
			{
				if (storage.active[i] && storage.flags[i].HasFlag(.IsSleeping))
					count++;
			}
			return count;
		}
	}

	// Number of body slots, including free slots. Diagnostics and tests walk
	// slots with GetBodyIdAtSlot().
	public int GetBodySlotCount()
	{
		using (syncMonitor.Enter())
			return storage.generations.Count;
	}

	public BodyId GetBodyIdAtSlot(int index)
	{
		using (syncMonitor.Enter())
		{
			if (index < 0 || index >= storage.generations.Count || !storage.active[index])
				return BodyId.Invalid;
			return storage.GetId(index);
		}
	}

	public bool TryGetBodyFilter(BodyId id, out CollisionFilter filter)
	{
		using (syncMonitor.Enter())
		{
			int index;
			if (!storage.TryGetIndex(id, out index))
			{
				filter = CollisionFilter.Default;
				return false;
			}

			filter = storage.GetCollisionFilter(index);
			return true;
		}
	}

	// Recomputes the sweep-and-prune candidate pairs for the current state and
	// copies the deterministically sorted canonical keys into the caller's list.
	// The headless SAP-vs-brute-force check uses this instead of the pairs from
	// the last Step(), whose sleep flags may have changed during the tick.
	public int ComputeBroadphasePairs(List<uint64> destination)
	{
		using (syncMonitor.Enter())
		{
			storage.UpdateAABBs();
			broadphase.Update(storage);

			destination.Clear();
			for (int i = 0; i < broadphase.pairs.Count; i++)
				destination.Add(broadphase.pairs[i]);
			return destination.Count;
		}
	}

	public bool TryGetRenderTransform(BodyId id, float alpha, out nVector2 outPos, out float outRotation)
	{
		using (syncMonitor.Enter())
			return storage.TryGetRenderTransform(id, alpha, out outPos, out outRotation);
	}

	// Deterministic lockstep/rollback entry point: the caller tags the mutation
	// with the tick it must be applied for and a sender-assigned sequence id.
	// Commands wait until the start of the Step() that reaches their targetTick,
	// where they are sorted by (targetTick, sequenceId) before any physics runs.
	public void QueueCommand(PhysicsCommand command)
	{
		using (syncMonitor.Enter())
			commands.Enqueue(command);
	}

	public int GetPendingCommandCount()
	{
		using (syncMonitor.Enter())
			return commands.Count;
	}

	// Narrowphase query for a single pair, used by debug overlays and the
	// headless narrowphase checks. Callers must not retain the manifold across
	// steps because contact points and impulses are rebuilt every tick.
	public bool TryGetContact(BodyId bodyA, BodyId bodyB, out ContactManifold manifold)
	{
		using (syncMonitor.Enter())
			return CollisionDetector.Detect(storage, bodyA, bodyB, out manifold);
	}

	// Appends every contact manifold for the pair; chain bodies produce one per
	// overlapping segment (each carrying its (shapeIndex, segmentIndex) subKey).
	// The caller's list is cleared first and reused across calls.
	public int TryGetContacts(BodyId bodyA, BodyId bodyB, List<ContactManifold> manifolds)
	{
		using (syncMonitor.Enter())
		{
			manifolds.Clear();
			return CollisionDetector.DetectAll(storage, bodyA, bodyB, manifolds);
		}
	}

	// FNV-1a hash over the tick count, every active body in slot index order, the
	// shape pools and the warm-start impulse mirror; two worlds with bit-identical
	// state (including the cached impulses that drive the next tick) hash equally.
	public uint64 ComputeStateHash()
	{
		using (syncMonitor.Enter())
			return StateHasher.Compute(storage, shapes, tickCount, warmStartImpulses);
	}

	public uint64 ComputeBodyStateHash()
	{
		using (syncMonitor.Enter())
			return StateHasher.ComputeBodies(storage, tickCount);
	}

	public uint64 ComputeShapeStateHash()
	{
		using (syncMonitor.Enter())
			return StateHasher.ComputeShapes(shapes);
	}

	// Captures the whole simulation state into the world's reusable snapshot
	// buffer. RestoreSnapshot() rewinds to that capture.
	public void SaveSnapshot()
	{
		using (syncMonitor.Enter())
			PhysicsSnapshot.Save(storage, shapes, tickCount, warmStartImpulses, snapshotBuffer);
	}

	public bool RestoreSnapshot()
	{
		using (syncMonitor.Enter())
		{
			uint64 restoredTick;
			if (!PhysicsSnapshot.Restore(storage, shapes, out restoredTick, warmStartImpulses, snapshotBuffer))
				return false;

			tickCount = restoredTick;
			RebuildManifoldCache();
			return true;
		}
	}

	public void Simulate()
	{
		if (running)
			return;

		stopwatch.Start();
		running = true;
		simThread = new Thread(new => physicsLoop);
		simThread.Start(false);
	}

	public void Stop()
	{
		if (!running)
			return;

		running = false;
		if (simThread != null)
		{
			simThread.Join();
			DeleteAndNullify!(simThread);
		}
		stopwatch.Stop();
	}

	private void physicsLoop()
	{
		double nextStepTime = stopwatch.Elapsed.TotalSeconds;

		while (running)
		{
			double now = stopwatch.Elapsed.TotalSeconds;
			if (now >= nextStepTime)
			{
				Step(PhysicsSettings.DeltaTime);
				nextStepTime += PhysicsSettings.DeltaTime;

				if (now - nextStepTime > PhysicsSettings.MaxFrameTime)
					nextStepTime = now + PhysicsSettings.DeltaTime;
			}
			else
			{
				double remainingMs = (nextStepTime - now) * 1000.0;
				if (remainingMs > 2.0)
					Thread.Sleep((int32)(remainingMs - 1.5));
				else
					Thread.Yield();
			}
		}
	}

	// Stage context passed by pointer to the dispatch callbacks. Function pointers
	// and a shared read-only context (never a delegate) keep every DispatchRange
	// call allocation free.
	private struct StepContext
	{
		public BodyStorage storage;
		public ImpulseSolver solver;
		public AABB worldBounds;
		public bool useWorldBounds;
		public float deltaTime;
	}

	private struct NarrowphaseContext
	{
		public BodyStorage storage;
		public List<uint64> pairs;
		public List<List<ContactManifold>> slices;
		public List<int> sliceStarts;
	}

	// Advances the simulation by one fixed step:
	//   1. parallel velocity integration (gravity/forces/damping),
	//   2. parallel AABB refresh and serial sweep-and-prune broadphase,
	//   3. parallel narrowphase slices merged in pair order,
	//   4. serial wake propagation, events and greedy constraint-graph coloring,
	//   5. color-major constraints, serial warm start, parallel per-color velocity
	//      iterations, parallel position integration, parallel per-color NGS,
	//   6. parallel sleep evaluation and the serial cache/render swap.
	// Every buffer used here is owned and reused, so a steady-state step performs
	// no heap allocation. Public so lockstep clients and deterministic test
	// harnesses can drive the world manually; Simulate() wraps it in a wall-clock
	// fixed-timestep loop for interactive demos.
	public void Step(float deltaTime)
	{
		using (syncMonitor.Enter())
		{
			ApplyPendingCommands(tickCount);

			int count = storage.generations.Count;

			StepContext context = .();
			context.storage = storage;
			context.solver = solver;
			context.worldBounds = worldBounds;
			context.useWorldBounds = useWorldBounds;
			context.deltaTime = deltaTime;

			// 1. Velocity integration on 1:1 body slots. Positions move after the
			// solver, so contacts are detected on start-of-tick transforms.
			jobs.DispatchRange(0, (int32)count, => IntegrateVelocityBody, &context);

			// 2. AABB refresh (parallel), then the serial sweep-and-prune pass.
			jobs.DispatchRange(0, (int32)count, => UpdateAABBBody, &context);
			broadphase.Update(storage);

			// 3. Narrowphase over disjoint candidate-pair slices.
			eventBuffer.Clear();
			stepManifolds.Clear();
			int pairCount = broadphase.pairs.Count;
			int sliceCount = ComputeSliceCount(pairCount);
			PrepareSlices(pairCount, sliceCount);

			NarrowphaseContext narrowphaseContext = .();
			narrowphaseContext.storage = storage;
			narrowphaseContext.pairs = broadphase.pairs;
			narrowphaseContext.slices = workerManifolds;
			narrowphaseContext.sliceStarts = sliceStarts;
			jobs.DispatchRange(0, (int32)sliceCount, => DetectManifoldsSlice, &narrowphaseContext);

			// 4. Ordered merge: wake propagation, contact/sensor events and the solid
			// manifold list, all in candidate-pair order.
			MergeSolidManifolds(sliceCount);

			// 5. Deterministic greedy coloring for the per-color solver.
			constraintGraph.AssignColors(storage, stepManifolds);

			// 6. Build solver constraints color-major and record every color's block
			// range. One block is one manifold, so its two points always run in the
			// same worker callback.
			solver.Begin();
			colorBlockStarts.Clear();
			colorBlockStarts.Add(0);
			int colorCount = constraintGraph.ColorCount;
			for (int color = 0; color < colorCount; color++)
			{
				int manifoldStart = constraintGraph.GetColorStart(color);
				int manifoldEnd = constraintGraph.GetColorEnd(color);
				for (int position = manifoldStart; position < manifoldEnd; position++)
				{
					int manifoldIndex = constraintGraph.GetManifoldIndex(position);
					solver.AddManifold(storage, stepManifolds[manifoldIndex], manifoldIndex, manifoldCache);
				}
				colorBlockStarts.Add(solver.BlockCount);
			}

			// 7. Serial warm start, then the per-color parallel velocity iterations.
			// A color batch never contains two manifolds that share a mutable body,
			// so every dispatch writes disjoint body state.
			solver.WarmStart(storage);
			for (int iteration = 0; iteration < PhysicsSettings.VelocityIterations; iteration++)
			{
				for (int color = 0; color < colorCount; color++)
				{
					int start = colorBlockStarts[color];
					int rangeCount = colorBlockStarts[color + 1] - start;
					jobs.DispatchRange((int32)start, (int32)rangeCount, => SolveVelocityBlockBody, &context);
				}
			}

			// 8. Integrate positions (parallel), including world-bounds clamping.
			jobs.DispatchRange(0, (int32)count, => IntegratePositionBody, &context);

			// 9. Per-color parallel NGS position corrections.
			for (int iteration = 0; iteration < PhysicsSettings.PositionIterations; iteration++)
			{
				for (int color = 0; color < colorCount; color++)
				{
					int start = colorBlockStarts[color];
					int rangeCount = colorBlockStarts[color + 1] - start;
					jobs.DispatchRange((int32)start, (int32)rangeCount, => SolvePositionBlockBody, &context);
				}
			}

			// 10. Publish impulses and the warm-start cache, evaluate sleep in
			// parallel, refresh AABBs and render buffers, advance the tick.
			solver.PublishImpulses(stepManifolds);
			PublishManifoldCache();

			// Auto-sleep uses the post-solver velocity, so a body resting on a
			// contact still counts down instead of being kept awake by gravity.
			jobs.DispatchRange(0, (int32)count, => UpdateSleepBody, &context);
			jobs.DispatchRange(0, (int32)count, => UpdateAABBBody, &context);

			storage.PublishRenderState();
			lastStepTime = stopwatch.Elapsed.TotalSeconds;
			tickCount++;
		}
	}

	// Spreads the candidate pairs over a bounded number of slices. More slices than
	// pool threads keep the pool's 16-element chunked claiming balanced, while each
	// slice still writes to its own list.
	private int ComputeSliceCount(int pairCount)
	{
		if (pairCount <= 0)
			return 0;
		if (jobs.WorkerCount == 0)
			return 1;
		return Math.Clamp(Math.Min(jobs.TotalThreadCount * SlicesPerWorker, pairCount), 1, workerManifolds.Count);
	}

	// Contiguous slice ranges. Integer division of pairCount * slice / sliceCount
	// is exact, deterministic and handles empty slices.
	private void PrepareSlices(int pairCount, int sliceCount)
	{
		sliceStarts.Resize(sliceCount + 1);
		if (sliceCount <= 0)
		{
			sliceStarts[0] = 0;
			return;
		}

		for (int slice = 0; slice <= sliceCount; slice++)
			sliceStarts[slice] = (int)((int64)pairCount * slice / sliceCount);
	}

	// One worker body per slice: clears the slice's reusable list and appends the
	// manifolds of every pair in the slice, preserving pair order.
	private static void DetectManifoldsSlice(void* rawContext, int32 sliceIndex)
	{
		NarrowphaseContext* context = (NarrowphaseContext*)rawContext;
		List<ContactManifold> manifolds = context.slices[sliceIndex];
		manifolds.Clear();

		int start = context.sliceStarts[sliceIndex];
		int end = context.sliceStarts[sliceIndex + 1];
		BodyStorage storage = context.storage;
		for (int pairIndex = start; pairIndex < end; pairIndex++)
		{
			uint64 pairKey = context.pairs[pairIndex];
			int indexA = BroadphaseSAP.PairLowIndex(pairKey);
			int indexB = BroadphaseSAP.PairHighIndex(pairKey);
			CollisionDetector.DetectAll(storage, storage.GetId(indexA), storage.GetId(indexB), manifolds);
		}
	}

	// Serial merge in slice order, which is exactly broadphase pair order. Wake
	// propagation, event emission and the solid manifold list are all built here so
	// none of them depends on which worker produced a manifold.
	private void MergeSolidManifolds(int sliceCount)
	{
		for (int slice = 0; slice < sliceCount; slice++)
		{
			List<ContactManifold> manifolds = workerManifolds[slice];
			for (int manifoldIndex = 0; manifoldIndex < manifolds.Count; manifoldIndex++)
			{
				ContactManifold manifold = manifolds[manifoldIndex];
				if (manifold.pointCount <= 0)
					continue;

				if (manifold.isSensor)
				{
					RecordSensorEvent(manifold);
					continue;
				}

				// Wake-on-touch: an awake dynamic body that actually contacts a
				// sleeping one propagates the wake. Sensors do not wake anything.
				int indexA;
				int indexB;
				bool validA = storage.TryGetIndex(manifold.bodyA, out indexA);
				bool validB = storage.TryGetIndex(manifold.bodyB, out indexB);
				if (validA && validB)
				{
					bool sleepingA = storage.IsSleeping(indexA);
					bool sleepingB = storage.IsSleeping(indexB);
					if (sleepingA && !sleepingB)
						storage.WakeBody(indexA);
					else if (sleepingB && !sleepingA)
						storage.WakeBody(indexB);
				}

				eventBuffer.AddContact(manifold);
				stepManifolds.Add(manifold);
			}
		}
	}

	private static void IntegrateVelocityBody(void* rawContext, int32 index)
	{
		StepContext* context = (StepContext*)rawContext;
		BodyStorage storage = context.storage;
		if (!storage.active[index])
			return;

		BodyFlags flags = storage.flags[index];
		if (flags.HasFlag(.IsStatic) || flags.HasFlag(.IsSleeping))
			return;

		storage.prevPositions[index] = storage.positions[index];
		storage.prevRotations[index] = storage.rotations[index];

		bool freezeRotation = flags.HasFlag(.FreezeRotation);
		float deltaTime = context.deltaTime;

		nVector2 velocity = storage.velocities[index];
		velocity += (storage.forces[index] * storage.invMasses[index]
			+ .(0.0f, PhysicsSettings.GravityConstant * storage.gravityScales[index])) * deltaTime;

		float angularVelocity = storage.angularVelocities[index];
		if (!freezeRotation)
			angularVelocity += storage.torques[index] * storage.invInertias[index] * deltaTime;

		velocity *= 1.0f / (1.0f + storage.linearDampings[index] * deltaTime);
		angularVelocity *= 1.0f / (1.0f + storage.angularDampings[index] * deltaTime);

		storage.velocities[index] = velocity;
		storage.angularVelocities[index] = angularVelocity;

		storage.forces[index] = .Zero;
		storage.torques[index] = 0.0f;
	}

	private static void IntegratePositionBody(void* rawContext, int32 index)
	{
		StepContext* context = (StepContext*)rawContext;
		BodyStorage storage = context.storage;
		if (!storage.active[index])
			return;

		BodyFlags flags = storage.flags[index];
		if (flags.HasFlag(.IsStatic) || flags.HasFlag(.IsSleeping))
			return;

		storage.positions[index] += storage.velocities[index] * context.deltaTime;

		if (!flags.HasFlag(.FreezeRotation))
			storage.rotations[index] += storage.angularVelocities[index] * context.deltaTime;

		// Each body clamps itself, so the world-bounds pass needs no barrier of its
		// own and stays deterministic per slot.
		if (context.useWorldBounds)
			ImpulseSolver.ResolveWorldBounds(storage, storage.GetId(index), context.worldBounds);
	}

	private static void UpdateAABBBody(void* rawContext, int32 index)
	{
		StepContext* context = (StepContext*)rawContext;
		BodyStorage storage = context.storage;
		if (!storage.active[index])
			return;
		storage.bodyAABBs[index] = storage.ComputeAABB(index);
	}

	private static void UpdateSleepBody(void* rawContext, int32 index)
	{
		StepContext* context = (StepContext*)rawContext;
		context.storage.UpdateSleepState(index, context.deltaTime);
	}

	private static void SolveVelocityBlockBody(void* rawContext, int32 blockIndex)
	{
		StepContext* context = (StepContext*)rawContext;
		context.solver.SolveVelocityBlockAt(context.storage, blockIndex);
	}

	private static void SolvePositionBlockBody(void* rawContext, int32 blockIndex)
	{
		StepContext* context = (StepContext*)rawContext;
		context.solver.SolvePositionBlockAt(context.storage, blockIndex);
	}

	private void RecordSensorEvent(ContactManifold manifold)
	{
		int indexA;
		int indexB;
		bool sensorA = storage.TryGetIndex(manifold.bodyA, out indexA) && storage.IsBodySensor(indexA);
		bool sensorB = storage.TryGetIndex(manifold.bodyB, out indexB) && storage.IsBodySensor(indexB);

		BodyId sensorBody = manifold.bodyA;
		BodyId otherBody = manifold.bodyB;
		if (!sensorA && sensorB)
		{
			sensorBody = manifold.bodyB;
			otherBody = manifold.bodyA;
		}

		eventBuffer.AddSensor(manifold, sensorBody, otherBody);
	}

	// Replaces the warm-start cache with this tick's solved manifolds and fills the
	// flat snapshot mirror. Both structures are cleared and refilled without
	// allocating once their capacity has grown to the scene's contact count.
	private void PublishManifoldCache()
	{
		manifoldCache.Clear();
		warmStartImpulses.Clear();

		for (int i = 0; i < stepManifolds.Count; i++)
		{
			var manifold = ref stepManifolds[i];
			SetCacheEntry(ContactManifold.ComputeCacheKey(manifold.pairKey, manifold.subKey), manifold);

			for (int pointIndex = 0; pointIndex < manifold.pointCount; pointIndex++)
			{
				var point = ref manifold.points[pointIndex];
				warmStartImpulses.Add(.(
					manifold.pairKey,
					manifold.subKey,
					point.featureId,
					point.position,
					point.normalImpulse,
					point.tangentImpulse));
			}
		}
	}

	private void SetCacheEntry(uint64 key, ContactManifold manifold)
	{
		uint64* existingKey;
		ContactManifold* existingValue;
		if (manifoldCache.TryGetRef(key, out existingKey, out existingValue))
		{
			*existingValue = manifold;
			return;
		}

		manifoldCache.Add(key, manifold);
	}

	// Snapshot restore path: rebuilds manifoldCache from the restored flat impulse
	// list. Points of one manifold arrive consecutively because PublishManifoldCache
	// emits them in manifold order.
	private void RebuildManifoldCache()
	{
		manifoldCache.Clear();

		bool hasCurrent = false;
		uint64 currentKey = 0;
		ContactManifold current = .();

		for (int i = 0; i < warmStartImpulses.Count; i++)
		{
			var impulse = warmStartImpulses[i];
			uint64 key = ContactManifold.ComputeCacheKey(impulse.pairKey, impulse.subKey);

			if (!hasCurrent || key != currentKey)
			{
				if (hasCurrent)
					SetCacheEntry(currentKey, current);

				current = .();
				current.pairKey = impulse.pairKey;
				current.subKey = impulse.subKey;
				currentKey = key;
				hasCurrent = true;
			}

			if (current.pointCount >= ContactManifold.MaxPoints)
				continue;

			ContactPoint point = .();
			point.featureId = impulse.featureId;
			point.position = impulse.position;
			point.normalImpulse = impulse.normalImpulse;
			point.tangentImpulse = impulse.tangentImpulse;
			current.points[current.pointCount] = point;
			current.pointCount++;
		}

		if (hasCurrent)
			SetCacheEntry(currentKey, current);
	}

	// Local mutations keep the classic "set then read" behavior: the command is
	// tagged with the current tick and applied immediately outside a step.
	// Deterministic callers use QueueCommand with explicit (targetTick, sequenceId).
	private void QueueLocal(PhysicsCommand command)
	{
		var queued = command;
		queued.targetTick = tickCount;
		queued.sequenceId = commands.NextSequenceId();
		commands.Enqueue(queued);
		ApplyPendingCommands(tickCount);
	}

	private void ApplyPendingCommands(uint64 tick)
	{
		var due = commands.ExtractDue(tick);
		for (int i = 0; i < due.Count; i++)
			ApplyCommand(due[i]);
	}

	private void ApplyCommand(PhysicsCommand command)
	{
		switch (command.type)
		{
		case .SetPosition:
			storage.SetPosition(command.body, command.vector);
		case .SetRotation:
			storage.SetRotation(command.body, command.scalar);
		case .SetVelocity:
			storage.SetVelocity(command.body, command.vector);
		case .SetAngularVelocity:
			storage.SetAngularVelocity(command.body, command.scalar);
		case .SetMass:
			storage.SetMass(command.body, command.scalar);
		case .SetGravityScale:
			storage.SetGravityScale(command.body, command.scalar);
		case .SetStatic:
			storage.SetStatic(command.body, command.boolValue);
		case .SetFreezeRotation:
			storage.SetFreezeRotation(command.body, command.boolValue);
		case .SetLinearDamping:
			storage.SetLinearDamping(command.body, command.scalar);
		case .SetAngularDamping:
			storage.SetAngularDamping(command.body, command.scalar);
		case .ApplyForce:
			storage.ApplyForce(command.body, command.vector);
		case .ApplyTorque:
			storage.ApplyTorque(command.body, command.scalar);
		case .ApplyForceAtPoint:
			storage.ApplyForceAtPoint(command.body, command.vector, command.point);
		case .ApplyImpulse:
			storage.ApplyImpulse(command.body, command.vector);
		case .ApplyAngularImpulse:
			storage.ApplyAngularImpulse(command.body, command.scalar);
		case .ClearForces:
			storage.ClearForces(command.body);
		case .WakeBody:
			storage.WakeBody(command.body);
		case .DestroyBody:
			storage.Destroy(command.body);
		case .RemoveShape:
			storage.RemoveShape(command.shape);
		default:
			break;
		}
	}

	public ~this()
	{
		Stop();

		// The outer list only deletes its own storage; the per-slice lists are
		// owned here.
		for (int i = 0; i < workerManifolds.Count; i++)
			delete workerManifolds[i];
		workerManifolds.Clear();
	}
}
