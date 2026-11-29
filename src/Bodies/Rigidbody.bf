using System;
using _2DPhysics.Colliders;

namespace _2DPhysics.Bodies;

// Lightweight engine-style handle to a body. It stores no simulation state; all
// data lives in the PhysicsWorld SoA storage and is reached through BodyId.
public struct Rigidbody
{
	public PhysicsWorld world;
	public BodyId id;

	public this(PhysicsWorld world, BodyId id)
	{
		this.world = world;
		this.id = id;
	}

	public bool IsValid => world != null && world.IsBodyValid(id);

	public BodyId bodyId => id;

	public nVector2 position
	{
		get
		{
			nVector2 result;
			if (world != null && world.TryGetPosition(id, out result))
				return result;
			return .Zero;
		}
		set
		{
			if (world != null)
				world.SetPosition(id, value);
		}
	}

	public float rotation
	{
		get
		{
			float result;
			if (world != null && world.TryGetRotation(id, out result))
				return result;
			return 0.0f;
		}
		set
		{
			if (world != null)
				world.SetRotation(id, value);
		}
	}

	public nVector2 velocity
	{
		get
		{
			nVector2 result;
			if (world != null && world.TryGetVelocity(id, out result))
				return result;
			return .Zero;
		}
		set
		{
			if (world != null)
				world.SetVelocity(id, value);
		}
	}

	public float angularVelocity
	{
		get
		{
			float result;
			if (world != null && world.TryGetAngularVelocity(id, out result))
				return result;
			return 0.0f;
		}
		set
		{
			if (world != null)
				world.SetAngularVelocity(id, value);
		}
	}

	public float mass
	{
		get
		{
			float result;
			if (world != null && world.TryGetMass(id, out result))
				return result;
			return 0.0f;
		}
		set
		{
			if (world != null)
				world.SetMass(id, value);
		}
	}

	// Compound rotational inertia about the body origin.
	public float inertia
	{
		get
		{
			float result;
			if (world != null && world.TryGetInertia(id, out result))
				return result;
			return 0.0f;
		}
	}

	// Compound body-local center of mass.
	public nVector2 centerOfMass
	{
		get
		{
			nVector2 result;
			if (world != null && world.TryGetCenterOfMass(id, out result))
				return result;
			return .Zero;
		}
	}

	public float gravityScale
	{
		get
		{
			float result;
			if (world != null && world.TryGetGravityScale(id, out result))
				return result;
			return 1.0f;
		}
		set
		{
			if (world != null)
				world.SetGravityScale(id, value);
		}
	}

	public float linearDamping
	{
		get
		{
			float result;
			if (world != null && world.TryGetLinearDamping(id, out result))
				return result;
			return 0.0f;
		}
		set
		{
			if (world != null)
				world.SetLinearDamping(id, value);
		}
	}

	public float angularDamping
	{
		get
		{
			float result;
			if (world != null && world.TryGetAngularDamping(id, out result))
				return result;
			return 0.0f;
		}
		set
		{
			if (world != null)
				world.SetAngularDamping(id, value);
		}
	}

	public bool isStatic
	{
		get => world != null && world.IsStatic(id);
		set
		{
			if (world != null)
				world.SetStatic(id, value);
		}
	}

	public bool freezeRotation
	{
		get => world != null && world.IsRotationFrozen(id);
		set
		{
			if (world != null)
				world.SetFreezeRotation(id, value);
		}
	}

	public int shapeCount => world != null ? world.GetShapeCount(id) : 0;

	public AABB GetAABB()
	{
		if (world != null)
			return world.GetBodyAABB(id);
		return .(.Zero, .Zero);
	}

	public void SetCircleShape(float radius, float restitution = 0.6f, float friction = 0.4f, nVector2 offset = .Zero)
	{
		if (world != null)
			world.SetCircleShape(id, radius, restitution, friction, offset);
	}

	public void SetBoxShape(float width, float height, float restitution = 0.5f, float friction = 0.4f, nVector2 offset = .Zero)
	{
		if (world != null)
			world.SetBoxShape(id, width, height, restitution, friction, offset);
	}

	public ShapeId AddCircleShape(float radius, float restitution = 0.6f, float friction = 0.4f, nVector2 offset = .Zero, CollisionFilter filter = CollisionFilter.Default)
	{
		if (world != null)
			return world.AddCircleShape(id, radius, restitution, friction, offset, filter);
		return ShapeId.Invalid;
	}

	public ShapeId AddBoxShape(float width, float height, float restitution = 0.5f, float friction = 0.4f, nVector2 offset = .Zero, CollisionFilter filter = CollisionFilter.Default)
	{
		if (world != null)
			return world.AddBoxShape(id, width, height, restitution, friction, offset, filter);
		return ShapeId.Invalid;
	}

	public ShapeId AddCapsuleShape(float halfLength, float radius, float restitution = 0.6f, float friction = 0.4f, nVector2 offset = .Zero, CollisionFilter filter = CollisionFilter.Default)
	{
		if (world != null)
			return world.AddCapsuleShape(id, halfLength, radius, restitution, friction, offset, filter);
		return ShapeId.Invalid;
	}

	public ShapeId AddPolygonShape(Span<nVector2> vertices, float restitution = 0.5f, float friction = 0.4f, CollisionFilter filter = CollisionFilter.Default)
	{
		if (world != null)
			return world.AddPolygonShape(id, vertices, restitution, friction, filter);
		return ShapeId.Invalid;
	}

	public ShapeId AddSegmentShape(nVector2 p1, nVector2 p2, float restitution = 0.5f, float friction = 0.4f, CollisionFilter filter = CollisionFilter.Default)
	{
		if (world != null)
			return world.AddSegmentShape(id, p1, p2, restitution, friction, filter);
		return ShapeId.Invalid;
	}

	public ShapeId AddChainShape(Span<nVector2> vertices, bool loop = false, float restitution = 0.5f, float friction = 0.4f, CollisionFilter filter = CollisionFilter.Default)
	{
		if (world != null)
			return world.AddChainShape(id, vertices, loop, restitution, friction, filter);
		return ShapeId.Invalid;
	}

	public bool RemoveShape(ShapeId shapeId)
	{
		return world != null && world.RemoveShape(shapeId);
	}

	public bool SetShapeSensor(ShapeId shapeId, bool isSensor)
	{
		return world != null && world.SetShapeSensor(shapeId, isSensor);
	}

	public void ApplyForce(nVector2 force)
	{
		if (world != null)
			world.ApplyForce(id, force);
	}

	public void ApplyTorque(float torque)
	{
		if (world != null)
			world.ApplyTorque(id, torque);
	}

	public void ApplyForceAtPoint(nVector2 force, nVector2 worldPoint)
	{
		if (world != null)
			world.ApplyForceAtPoint(id, force, worldPoint);
	}

	public void ApplyImpulse(nVector2 impulse)
	{
		if (world != null)
			world.ApplyImpulse(id, impulse);
	}

	public void ApplyAngularImpulse(float angularImpulse)
	{
		if (world != null)
			world.ApplyAngularImpulse(id, angularImpulse);
	}

	public void Wake()
	{
		if (world != null)
			world.WakeBody(id);
	}

	public bool IsSleeping => world != null && world.IsBodySleeping(id);

	public void ClearForces()
	{
		if (world != null)
			world.ClearForces(id);
	}

	public bool TryGetRenderTransform(float alpha, out nVector2 outPos, out float outRotation)
	{
		if (world != null)
			return world.TryGetRenderTransform(id, alpha, out outPos, out outRotation);

		outPos = .Zero;
		outRotation = 0.0f;
		return false;
	}

	public void Destroy()
	{
		if (world != null)
			world.DestroyBody(id);
	}
}
