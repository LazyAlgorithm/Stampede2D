using System;
using System.Collections;
using System.Diagnostics;
using System.Threading;
using _2DPhysics.Globals;
using _2DPhysics.Bodies;
using _2DPhysics.Colliders;
using _2DPhysics.Collision;

namespace _2DPhysics;

public class PhysicsWorld
{
	private volatile bool running = false;
	private Thread simThread ~ delete _;
	private Monitor syncMonitor = new .() ~ delete _;

	private ShapeStorage shapes = new .() ~ delete _;
	private BodyStorage storage ~ delete _;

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
			storage.Destroy(id);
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

	public bool RemoveShape(ShapeId shapeId)
	{
		using (syncMonitor.Enter())
			return storage.RemoveShape(shapeId);
	}

	public bool IsShapeValid(ShapeId shapeId)
	{
		using (syncMonitor.Enter())
			return storage.IsShapeValid(shapeId);
	}

	public int GetShapeCount(BodyId id)
	{
		using (syncMonitor.Enter())
			return storage.GetShapeCount(id);
	}

	public void SetRotation(BodyId id, float rotationRadians)
	{
		using (syncMonitor.Enter())
			storage.SetRotation(id, rotationRadians);
	}

	public void SetPosition(BodyId id, nVector2 position)
	{
		using (syncMonitor.Enter())
			storage.SetPosition(id, position);
	}

	public void SetVelocity(BodyId id, nVector2 velocity)
	{
		using (syncMonitor.Enter())
			storage.SetVelocity(id, velocity);
	}

	public void SetAngularVelocity(BodyId id, float angularVelocity)
	{
		using (syncMonitor.Enter())
			storage.SetAngularVelocity(id, angularVelocity);
	}

	public void SetMass(BodyId id, float mass)
	{
		using (syncMonitor.Enter())
			storage.SetMass(id, mass);
	}

	public void SetGravityScale(BodyId id, float gravityScale)
	{
		using (syncMonitor.Enter())
			storage.SetGravityScale(id, gravityScale);
	}

	public void SetStatic(BodyId id, bool isStatic)
	{
		using (syncMonitor.Enter())
			storage.SetStatic(id, isStatic);
	}

	public void SetFreezeRotation(BodyId id, bool freezeRotation)
	{
		using (syncMonitor.Enter())
			storage.SetFreezeRotation(id, freezeRotation);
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
			storage.SetLinearDamping(id, damping);
	}

	public void SetAngularDamping(BodyId id, float damping)
	{
		using (syncMonitor.Enter())
			storage.SetAngularDamping(id, damping);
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
			storage.ApplyForce(id, force);
	}

	public void ApplyTorque(BodyId id, float torque)
	{
		using (syncMonitor.Enter())
			storage.ApplyTorque(id, torque);
	}

	public void ApplyForceAtPoint(BodyId id, nVector2 force, nVector2 worldPoint)
	{
		using (syncMonitor.Enter())
			storage.ApplyForceAtPoint(id, force, worldPoint);
	}

	public void ClearForces(BodyId id)
	{
		using (syncMonitor.Enter())
			storage.ClearForces(id);
	}

	public bool TryGetRenderTransform(BodyId id, float alpha, out nVector2 outPos, out float outRotation)
	{
		using (syncMonitor.Enter())
			return storage.TryGetRenderTransform(id, alpha, out outPos, out outRotation);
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

	private void Step(float deltaTime)
	{
		using (syncMonitor.Enter())
		{
			int count = storage.generations.Count;
			float linearSleepToleranceSq = PhysicsSettings.LinearSleepTolerance * PhysicsSettings.LinearSleepTolerance;

			// Semi-implicit Euler integration (linear + angular) with accumulated
			// forces/torques and per-body damping.
			for (int i = 0; i < count; i++)
			{
				if (!storage.active[i])
					continue;

				if (storage.flags[i].HasFlag(.IsStatic))
					continue;

				storage.prevPositions[i] = storage.positions[i];
				storage.prevRotations[i] = storage.rotations[i];

				bool freezeRotation = storage.flags[i].HasFlag(.FreezeRotation);

				nVector2 velocity = storage.velocities[i];
				velocity += (storage.forces[i] * storage.invMasses[i]
					+ .(0.0f, PhysicsSettings.GravityConstant * storage.gravityScales[i])) * deltaTime;

				float angularVelocity = storage.angularVelocities[i];
				if (!freezeRotation)
				{
					angularVelocity += storage.torques[i] * storage.invInertias[i] * deltaTime;
				}

				velocity *= 1.0f / (1.0f + storage.linearDampings[i] * deltaTime);
				angularVelocity *= 1.0f / (1.0f + storage.angularDampings[i] * deltaTime);

				storage.velocities[i] = velocity;
				storage.angularVelocities[i] = angularVelocity;

				nVector2 position = storage.positions[i];
				position += velocity * deltaTime;
				storage.positions[i] = position;

				if (!freezeRotation)
				{
					float rotation = storage.rotations[i];
					rotation += angularVelocity * deltaTime;
					storage.rotations[i] = rotation;
				}

				storage.forces[i] = .Zero;
				storage.torques[i] = 0.0f;

				// Rest duration for the sleeping system; P3a consumes this to put
				// bodies to sleep. The first version only tracks the timer.
				if (velocity.LengthSquared <= linearSleepToleranceSq
					&& Math.Abs(angularVelocity) <= PhysicsSettings.AngularSleepTolerance)
					storage.sleepTimers[i] += deltaTime;
				else
					storage.sleepTimers[i] = 0.0f;
			}

			if (useWorldBounds)
			{
				for (int i = 0; i < count; i++)
				{
					if (!storage.active[i])
						continue;
					ImpulseSolver.ResolveWorldBounds(storage, storage.GetId(i), worldBounds);
				}
			}

			for (int i = 0; i < count; i++)
			{
				if (!storage.active[i])
					continue;

				for (int j = i + 1; j < count; j++)
				{
					if (!storage.active[j])
						continue;

					if (storage.flags[i].HasFlag(.IsStatic) && storage.flags[j].HasFlag(.IsStatic))
						continue;

					if (storage.colliderTypes[i] == .None || storage.colliderTypes[j] == .None)
						continue;

					if (CollisionDetector.Detect(storage, storage.GetId(i), storage.GetId(j), var manifold))
						ImpulseSolver.ResolveContact(storage, manifold);
				}
			}

			storage.UpdateAABBs();
			storage.PublishRenderState();
			lastStepTime = stopwatch.Elapsed.TotalSeconds;
		}
	}

	public ~this()
	{
		Stop();
	}
}
