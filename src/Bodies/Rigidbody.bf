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
