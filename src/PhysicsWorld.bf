using System;
using System.Collections;
using System.Diagnostics;
using System.Threading;
using _2DPhysics.Globals;
using _2DPhysics.Bodies;
using _2DPhysics.Colliders;
using _2DPhysics.Collision;
using _2DPhysics.Serialization;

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

	// Reused per-pair narrowphase output. Chain bodies can emit one manifold per
	// segment; Clear() keeps the capacity so a steady-state Step() does not
	// allocate here.
	private List<ContactManifold> manifoldBuffer = new .() ~ delete _;

	// Every solid manifold of the current tick, in broadphase pair order. The
	// solver resolves them after the pair loop so all velocity iterations see the
	// same constraint set.
	private List<ContactManifold> stepManifolds = new .() ~ delete _;

	private ImpulseSolver solver = new .() ~ delete _;

	// Reusable per-tick contact/sensor event buffers, cleared at the start of each
	// Step() and filled during narrowphase.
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

	public this()
	{
		storage = new .(shapes);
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
			total += manifoldBuffer.Capacity;
			total += stepManifolds.Capacity;
			total += solver.GetBufferCapacity();
			total += eventBuffer.GetBufferCapacity();
			total += warmStartImpulses.Capacity;
			total += snapshotBuffer.Capacity;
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

	// Advances the simulation by one fixed step:
	//   1. integrate velocities (gravity/forces/damping),
	//   2. detect contacts on the start-of-tick transforms,
	//   3. warm start + VelocityIterations sequential impulse iterations,
	//   4. integrate positions from the solved velocities,
	//   5. PositionIterations NGS corrections with LinearSlop,
	//   6. publish impulses, sleep state and render state.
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

			// 1. Velocity integration. Positions move after the solver so contacts
			// are detected on the transforms both bodies agreed on at tick start.
			for (int i = 0; i < count; i++)
			{
				if (!storage.active[i])
					continue;

				if (storage.flags[i].HasFlag(.IsStatic))
					continue;

				if (storage.flags[i].HasFlag(.IsSleeping))
					continue;

				storage.prevPositions[i] = storage.positions[i];
				storage.prevRotations[i] = storage.rotations[i];

				bool freezeRotation = storage.flags[i].HasFlag(.FreezeRotation);

				nVector2 velocity = storage.velocities[i];
				velocity += (storage.forces[i] * storage.invMasses[i]
					+ .(0.0f, PhysicsSettings.GravityConstant * storage.gravityScales[i])) * deltaTime;

				float angularVelocity = storage.angularVelocities[i];
				if (!freezeRotation)
					angularVelocity += storage.torques[i] * storage.invInertias[i] * deltaTime;

				velocity *= 1.0f / (1.0f + storage.linearDampings[i] * deltaTime);
				angularVelocity *= 1.0f / (1.0f + storage.angularDampings[i] * deltaTime);

				storage.velocities[i] = velocity;
				storage.angularVelocities[i] = angularVelocity;

				storage.forces[i] = .Zero;
				storage.torques[i] = 0.0f;
			}

			// 2. Broadphase on the start-of-tick transforms, then narrowphase.
			storage.UpdateAABBs();
			broadphase.Update(storage);

			eventBuffer.Clear();
			stepManifolds.Clear();
			solver.Begin();

			for (int pairIndex = 0; pairIndex < broadphase.pairs.Count; pairIndex++)
			{
				uint64 pairKey = broadphase.pairs[pairIndex];
				int indexA = BroadphaseSAP.PairLowIndex(pairKey);
				int indexB = BroadphaseSAP.PairHighIndex(pairKey);

				manifoldBuffer.Clear();
				CollisionDetector.DetectAll(storage, storage.GetId(indexA), storage.GetId(indexB), manifoldBuffer);

				// Wake-on-touch: an awake dynamic body that actually contacts a
				// sleeping one propagates the wake. Sensors do not wake anything.
				if (HasTouchingManifold(manifoldBuffer))
				{
					bool sleepingA = storage.IsSleeping(indexA);
					bool sleepingB = storage.IsSleeping(indexB);
					if (sleepingA && !sleepingB)
						storage.WakeBody(indexA);
					else if (sleepingB && !sleepingA)
						storage.WakeBody(indexB);
				}

				for (int manifoldIndex = 0; manifoldIndex < manifoldBuffer.Count; manifoldIndex++)
				{
					ContactManifold manifold = manifoldBuffer[manifoldIndex];
					if (manifold.pointCount <= 0)
						continue;

					if (manifold.isSensor)
					{
						RecordSensorEvent(manifold);
						continue;
					}

					eventBuffer.AddContact(manifold);

					int stepIndex = stepManifolds.Count;
					stepManifolds.Add(manifold);
					solver.AddManifold(storage, manifold, stepIndex, manifoldCache);
				}
			}

			// 3. Warm start from last tick's cached impulses, then the velocity
			// iterations; the accumulated impulses are clamped inside the solver.
			solver.WarmStart(storage);
			solver.SolveVelocities(storage);

			// 4. Integrate the solved velocities into the transforms.
			solver.IntegratePositions(storage, deltaTime);

			if (useWorldBounds)
			{
				for (int i = 0; i < count; i++)
				{
					if (!storage.active[i])
						continue;
					if (storage.flags[i].HasFlag(.IsSleeping))
						continue;
					ImpulseSolver.ResolveWorldBounds(storage, storage.GetId(i), worldBounds);
				}
			}

			// 5. NGS position correction removes penetration beyond LinearSlop.
			solver.SolvePositions(storage);

			// 6. Publish this tick's impulses as next tick's warm-start cache, then
			// refresh sleep and render state.
			solver.PublishImpulses(stepManifolds);
			PublishManifoldCache();

			// Auto-sleep uses the post-solver velocity, so a body resting on a
			// contact still counts down instead of being kept awake by gravity.
			for (int i = 0; i < count; i++)
				storage.UpdateSleepState(i, deltaTime);

			storage.UpdateAABBs();
			storage.PublishRenderState();
			lastStepTime = stopwatch.Elapsed.TotalSeconds;
			tickCount++;
		}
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

	private static bool HasTouchingManifold(List<ContactManifold> manifolds)
	{
		for (int i = 0; i < manifolds.Count; i++)
		{
			if (!manifolds[i].isSensor && manifolds[i].pointCount > 0)
				return true;
		}
		return false;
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
	}
}
