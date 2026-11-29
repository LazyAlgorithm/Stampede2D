using System;
using Stampede2D.Bodies;
using Stampede2D.Globals;

namespace Stampede2D.Joints;

// Authoring data for a Distance / Rope / Spring joint. Local anchors are stored
// directly; FromWorldAnchors() converts a pair of world-space anchors into the
// local form using the body transforms at creation time. bodyB == Invalid means
// the joint is anchored to the fixed world point worldAnchorB.
public struct DistanceJointDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public nVector2 localAnchorA;
	public nVector2 localAnchorB;
	public nVector2 worldAnchorB;

	public float restLength;        // Negative = derive from the anchors
	public float minLength;         // Negative = 0
	public float maxLength;         // Negative = restLength
	public bool hasLengthBounds;    // false = hard equality at restLength

	public bool useSpring;
	public float frequency;
	public float dampingRatio;

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static DistanceJointDef Default()
	{
		DistanceJointDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.restLength = -1.0f;
		def.minLength = -1.0f;
		def.maxLength = -1.0f;
		def.hasLengthBounds = false;
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}

	// Rigid distance joint: the anchor distance is held exactly at restLength
	// (derived from the current anchors when negative).
	public static DistanceJointDef Hard(BodyId bodyA, BodyId bodyB, nVector2 localAnchorA, nVector2 localAnchorB, float restLength = -1.0f)
	{
		DistanceJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;
		def.localAnchorA = localAnchorA;
		def.localAnchorB = localAnchorB;
		def.restLength = restLength;
		return def;
	}

	// Rope joint: free to compress, pulls only when the length exceeds maxLength.
	public static DistanceJointDef Rope(BodyId bodyA, BodyId bodyB, nVector2 localAnchorA, nVector2 localAnchorB, float maxLength)
	{
		DistanceJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;
		def.localAnchorA = localAnchorA;
		def.localAnchorB = localAnchorB;
		def.minLength = 0.0f;
		def.maxLength = maxLength;
		def.restLength = maxLength;
		def.hasLengthBounds = true;
		return def;
	}

	// Soft spring joint targeting restLength with a frequency (Hz) and damping
	// ratio. frequency 0 falls back to a rigid joint.
	public static DistanceJointDef Spring(BodyId bodyA, BodyId bodyB, nVector2 localAnchorA, nVector2 localAnchorB, float restLength, float frequency, float dampingRatio)
	{
		DistanceJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;
		def.localAnchorA = localAnchorA;
		def.localAnchorB = localAnchorB;
		def.restLength = restLength;
		def.useSpring = true;
		def.frequency = frequency;
		def.dampingRatio = dampingRatio;
		return def;
	}

	// Converts a pair of world-space anchors into the body-local form. A missing
	// (invalid/stale) body B turns the joint into a world-anchored joint whose
	// fixed point is worldAnchorB.
	public static DistanceJointDef FromWorldAnchors(BodyStorage storage, BodyId bodyA, BodyId bodyB, nVector2 worldAnchorA, nVector2 worldAnchorB)
	{
		DistanceJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;

		int indexA;
		if (storage.TryGetIndex(bodyA, out indexA))
			def.localAnchorA = (worldAnchorA - storage.positions[indexA]).InvRotate(storage.rotations[indexA]);
		else
			def.localAnchorA = worldAnchorA;

		int indexB;
		if (storage.TryGetIndex(bodyB, out indexB))
		{
			def.localAnchorB = (worldAnchorB - storage.positions[indexB]).InvRotate(storage.rotations[indexB]);
		}
		else
		{
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = worldAnchorB;
		}

		def.restLength = (worldAnchorB - worldAnchorA).Length;
		return def;
	}
}

// Authoring data for a Revolute (hinge/pin) joint. The two body-local anchors
// become coincident; the relative angle may be limited and/or driven by a motor.
// bodyB == Invalid anchors the joint to worldAnchorB, in which case the joint
// angle follows body A's rotation relative to the captured reference angle.
public struct RevoluteJointDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public nVector2 localAnchorA;
	public nVector2 localAnchorB;
	public nVector2 worldAnchorB;

	public float referenceAngle;    // Used when captureReferenceAngle is false
	public bool captureReferenceAngle; // true = derive from the body rotations

	public bool enableLimit;
	public float lowerAngle;
	public float upperAngle;

	public bool enableMotor;
	public float motorSpeed;
	public float maxMotorTorque;

	public float frequency;         // Soft-limit frequency (0 = hard limit)
	public float dampingRatio;

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static RevoluteJointDef Default()
	{
		RevoluteJointDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.captureReferenceAngle = true;
		def.lowerAngle = -PhysicsMath.Pi;
		def.upperAngle = PhysicsMath.Pi;
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}

	// Converts a single shared world anchor into the body-local form. A missing
	// (invalid/stale) body B turns the joint into a world-anchored hinge whose
	// fixed point is worldAnchorB.
	public static RevoluteJointDef FromWorldAnchor(BodyStorage storage, BodyId bodyA, BodyId bodyB, nVector2 worldAnchor)
	{
		RevoluteJointDef def = Default();
		def.bodyA = bodyA;
		def.bodyB = bodyB;

		int indexA;
		if (storage.TryGetIndex(bodyA, out indexA))
			def.localAnchorA = (worldAnchor - storage.positions[indexA]).InvRotate(storage.rotations[indexA]);
		else
			def.localAnchorA = worldAnchor;

		int indexB;
		if (storage.TryGetIndex(bodyB, out indexB))
			def.localAnchorB = (worldAnchor - storage.positions[indexB]).InvRotate(storage.rotations[indexB]);
		else
		{
			def.bodyB = BodyId.Invalid;
			def.worldAnchorB = worldAnchor;
		}

		return def;
	}
}

// Authoring data for a DampedRotarySpring: one soft angular row pulls the
// relative angle to restAngle (measured from the reference angle captured at
// creation) with a frequency in Hz and a damping ratio. There is no anchor row,
// so the bodies' relative position is untouched. bodyB == Invalid makes the
// spring act between body A and the fixed world orientation.
public struct DampedRotarySpringDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public float referenceAngle;       // Used when captureReferenceAngle is false
	public bool captureReferenceAngle;

	public float restAngle;            // Target relative angle offset (radians)
	public float frequency;            // Spring frequency in Hz (0 = no row)
	public float dampingRatio;         // 0 = undamped, 1 = critical

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static DampedRotarySpringDef Default()
	{
		DampedRotarySpringDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.captureReferenceAngle = true;
		def.frequency = 2.0f;
		def.dampingRatio = 0.5f;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}
}

// Authoring data for a RotaryLimit: clamps the relative angle to
// [lowerAngle, upperAngle] without anchoring either body. bodyB == Invalid
// limits body A's rotation relative to its creation orientation.
public struct RotaryLimitDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public float referenceAngle;       // Used when captureReferenceAngle is false
	public bool captureReferenceAngle;

	public float lowerAngle;           // Lower bound (radians)
	public float upperAngle;           // Upper bound (radians)

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static RotaryLimitDef Default()
	{
		RotaryLimitDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.captureReferenceAngle = true;
		def.lowerAngle = -PhysicsMath.Pi;
		def.upperAngle = PhysicsMath.Pi;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}
}

// Authoring data for a SimpleMotor: drives the relative angular velocity to
// motorSpeed, with each tick's angular impulse capped at maxMotorTorque * dt.
// The motor adds no positional or angular constraint of its own.
public struct SimpleMotorDef
{
	public BodyId bodyA;
	public BodyId bodyB;

	public float referenceAngle;       // Used when captureReferenceAngle is false
	public bool captureReferenceAngle;

	public float motorSpeed;           // Target relative angular velocity (rad/s)
	public float maxMotorTorque;       // Torque cap (N m)

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static SimpleMotorDef Default()
	{
		SimpleMotorDef def = .();
		def.bodyA = BodyId.Invalid;
		def.bodyB = BodyId.Invalid;
		def.captureReferenceAngle = true;
		def.maxMotorTorque = 1.0f;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}
}

// Authoring data for a Mouse (drag) joint. The body-local anchor is pulled
// towards the world-space target by two soft rows; maxForce caps the impulse.
public struct MouseJointDef
{
	public BodyId body;

	public nVector2 localAnchor;    // Body-local grabbed point (Zero = center)
	public nVector2 target;         // World-space target

	public float maxForce;
	public float frequency;
	public float dampingRatio;

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static MouseJointDef Default()
	{
		MouseJointDef def = .();
		def.body = BodyId.Invalid;
		def.maxForce = 1000.0f;
		def.frequency = 5.0f;
		def.dampingRatio = 0.7f;
		def.collideConnected = false;
		def.breakable = false;
		def.breakForce = float.MaxValue;
		def.breakTorque = float.MaxValue;
		def.enabled = true;
		return def;
	}
}
