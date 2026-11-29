using System;
using Stampede2D.Colliders;
using Stampede2D.Joints;

namespace Stampede2D.Bodies;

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

	// Distance joint from this body to another body, anchored at two world points.
	public JointId AddDistanceJoint(Rigidbody other, nVector2 worldAnchorA, nVector2 worldAnchorB, float length = -1.0f, bool collideConnected = false)
	{
		if (world != null)
			return world.AddDistanceJoint(id, other.id, worldAnchorA, worldAnchorB, length, collideConnected);
		return JointId.Invalid;
	}

	// Distance joint from this body's center to a fixed world point.
	public JointId AddDistanceJointToWorld(nVector2 worldAnchor, float length = -1.0f, bool collideConnected = false)
	{
		if (world != null)
			return world.AddDistanceJoint(id, worldAnchor, length, collideConnected);
		return JointId.Invalid;
	}

	public JointId AddSpringJoint(Rigidbody other, nVector2 worldAnchorA, nVector2 worldAnchorB, float restLength, float frequency, float dampingRatio, bool collideConnected = false)
	{
		if (world != null)
			return world.AddSpringJoint(id, other.id, worldAnchorA, worldAnchorB, restLength, frequency, dampingRatio, collideConnected);
		return JointId.Invalid;
	}

	public JointId AddSpringJointToWorld(nVector2 worldAnchor, float restLength, float frequency, float dampingRatio, bool collideConnected = false)
	{
		if (world != null)
			return world.AddSpringJoint(id, worldAnchor, restLength, frequency, dampingRatio, collideConnected);
		return JointId.Invalid;
	}

	// Revolute hinge from this body to another, sharing one world anchor.
	public JointId AddRevoluteJoint(Rigidbody other, nVector2 worldAnchor, bool collideConnected = false)
	{
		if (world != null)
			return world.AddRevoluteJoint(id, other.id, worldAnchor, collideConnected);
		return JointId.Invalid;
	}

	// Revolute hinge pinned to a fixed world point.
	public JointId AddRevoluteJointToWorld(nVector2 worldAnchor, bool collideConnected = false)
	{
		if (world != null)
			return world.AddRevoluteJoint(id, worldAnchor, collideConnected);
		return JointId.Invalid;
	}

	// Slider between this body and another, sharing one world anchor.
	public JointId AddPrismaticJoint(Rigidbody other, nVector2 worldAnchor, nVector2 worldAxis, bool collideConnected = false)
	{
		if (world != null)
			return world.AddPrismaticJoint(id, other.id, worldAnchor, worldAxis, collideConnected);
		return JointId.Invalid;
	}

	// Slider pinned to a fixed world anchor.
	public JointId AddPrismaticJointToWorld(nVector2 worldAnchor, nVector2 worldAxis)
	{
		if (world != null)
			return world.AddPrismaticJoint(id, worldAnchor, worldAxis);
		return JointId.Invalid;
	}

	// Wheel joint between this body (chassis) and a wheel body.
	public JointId AddWheelJoint(Rigidbody other, nVector2 worldAnchor, nVector2 worldAxis, bool collideConnected = false)
	{
		if (world != null)
			return world.AddWheelJoint(id, other.id, worldAnchor, worldAxis, collideConnected);
		return JointId.Invalid;
	}

	// Wheel joint between this body and a fixed world anchor.
	public JointId AddWheelJointToWorld(nVector2 worldAnchor, nVector2 worldAxis)
	{
		if (world != null)
			return world.AddWheelJoint(id, worldAnchor, worldAxis);
		return JointId.Invalid;
	}

	// Rigid weld between this body and another, sharing one world anchor.
	public JointId AddWeldJoint(Rigidbody other, nVector2 worldAnchor, bool collideConnected = false)
	{
		if (world != null)
			return world.AddWeldJoint(id, other.id, worldAnchor, collideConnected);
		return JointId.Invalid;
	}

	// Rigid weld pinning this body to a fixed world point.
	public JointId AddWeldJointToWorld(nVector2 worldAnchor)
	{
		if (world != null)
			return world.AddWeldJoint(id, worldAnchor);
		return JointId.Invalid;
	}

	// Relative velocity damper between this body and another, sharing one world
	// anchor; maxForce/maxTorque cap each linear row and the angular row.
	public JointId AddFrictionJoint(Rigidbody other, nVector2 worldAnchor, float maxForce, float maxTorque, bool collideConnected = false)
	{
		if (world != null)
			return world.AddFrictionJoint(id, other.id, worldAnchor, maxForce, maxTorque, collideConnected);
		return JointId.Invalid;
	}

	// Relative velocity damper between this body and a fixed world point.
	public JointId AddFrictionJointToWorld(nVector2 worldAnchor, float maxForce, float maxTorque)
	{
		if (world != null)
			return world.AddFrictionJoint(id, worldAnchor, maxForce, maxTorque);
		return JointId.Invalid;
	}

	// Box2D-style motor joint driving the other body toward this body's origin
	// plus linearOffset (this body's local frame) and the requested relative
	// angle.
	public JointId AddMotorJoint(Rigidbody other, nVector2 linearOffset, float angularOffset, float maxForce = 1.0f, float maxTorque = 1.0f)
	{
		if (world != null)
			return world.AddMotorJoint(id, other.id, linearOffset, angularOffset, maxForce, maxTorque);
		return JointId.Invalid;
	}

	// Drag joint pulling this body towards a world target.
	public JointId AddMouseJoint(nVector2 target, float maxForce = 1000.0f, float frequency = 5.0f, float dampingRatio = 0.7f)
	{
		if (world != null)
			return world.AddMouseJoint(id, target, maxForce, frequency, dampingRatio);
		return JointId.Invalid;
	}

	// Pulley joint between this body and another. Each body anchor is pulled
	// toward its own fixed ground anchor; ratio > 1 gives the other body the
	// mechanical advantage.
	public JointId AddPulleyJoint(Rigidbody other, nVector2 groundAnchorA, nVector2 groundAnchorB,
		nVector2 worldAnchorA, nVector2 worldAnchorB, float ratio = 1.0f, bool collideConnected = false)
	{
		if (world != null)
			return world.AddPulleyJoint(id, other.id, groundAnchorA, groundAnchorB, worldAnchorA, worldAnchorB, ratio, collideConnected);
		return JointId.Invalid;
	}

	// Soft angular spring between this body and another.
	public JointId AddDampedRotarySpring(Rigidbody other, float restAngle, float frequency, float dampingRatio, bool collideConnected = false)
	{
		if (world != null)
			return world.AddDampedRotarySpring(id, other.id, restAngle, frequency, dampingRatio, collideConnected);
		return JointId.Invalid;
	}

	// Soft angular spring between this body and the fixed world orientation.
	public JointId AddDampedRotarySpringToWorld(float restAngle, float frequency, float dampingRatio)
	{
		if (world != null)
			return world.AddDampedRotarySpring(id, restAngle, frequency, dampingRatio);
		return JointId.Invalid;
	}

	// Angle-range limit between this body and another, without anchoring.
	public JointId AddRotaryLimit(Rigidbody other, float lowerAngle, float upperAngle, bool collideConnected = false)
	{
		if (world != null)
			return world.AddRotaryLimit(id, other.id, lowerAngle, upperAngle, collideConnected);
		return JointId.Invalid;
	}

	// Angle-range limit between this body and the fixed world orientation.
	public JointId AddRotaryLimitToWorld(float lowerAngle, float upperAngle)
	{
		if (world != null)
			return world.AddRotaryLimit(id, lowerAngle, upperAngle);
		return JointId.Invalid;
	}

	// Constant relative angular velocity between this body and another.
	public JointId AddSimpleMotor(Rigidbody other, float motorSpeed, float maxMotorTorque, bool collideConnected = false)
	{
		if (world != null)
			return world.AddSimpleMotor(id, other.id, motorSpeed, maxMotorTorque, collideConnected);
		return JointId.Invalid;
	}

	// Constant angular velocity of this body relative to the fixed world.
	public JointId AddSimpleMotorToWorld(float motorSpeed, float maxMotorTorque)
	{
		if (world != null)
			return world.AddSimpleMotor(id, motorSpeed, maxMotorTorque);
		return JointId.Invalid;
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
