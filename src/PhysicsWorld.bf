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

	private BodyStorage storage = new .() ~ delete _;

	private Stopwatch stopwatch = new .() ~ delete _;
	private double lastStepTime = 0.0;

	public AABB worldBounds = .(.(0.0f, 0.0f), .(16.0f, 12.0f));
	public bool useWorldBounds = true;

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

			// Semi-implicit Euler integration (linear + angular)
			for (int i = 0; i < count; i++)
			{
				if (!storage.active[i])
					continue;

				if (storage.flags[i].HasFlag(.IsStatic))
					continue;

				storage.prevPositions[i] = storage.positions[i];
				storage.prevRotations[i] = storage.rotations[i];

				nVector2 velocity = storage.velocities[i];
				velocity.y += PhysicsSettings.GravityConstant * storage.gravityScales[i] * deltaTime;
				storage.velocities[i] = velocity;

				nVector2 position = storage.positions[i];
				position += velocity * deltaTime;
				storage.positions[i] = position;

				if (!storage.flags[i].HasFlag(.FreezeRotation))
				{
					float rotation = storage.rotations[i];
					rotation += storage.angularVelocities[i] * deltaTime;
					storage.rotations[i] = rotation;
				}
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

			storage.PublishRenderState();
			lastStepTime = stopwatch.Elapsed.TotalSeconds;
		}
	}

	public ~this()
	{
		Stop();
	}
}
