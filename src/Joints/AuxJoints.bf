using Stampede2D.Bodies;

namespace Stampede2D.Joints;

// Tuned data of the angular-only auxiliary joints: DampedRotarySpring,
// RotaryLimit and SimpleMotor. All three constrain exactly one angular degree of
// freedom and share the same bookkeeping, so a single pool backs them. The
// relative angle is measured against referenceAngle (captured at creation), and
// the accumulated spring/limit/motor impulses live here so warm starting,
// snapshots and the state hash carry them naturally. None of these joints has a
// linear anchor row.
public struct AuxJoint
{
	public float referenceAngle;       // Relative angle captured at creation

	public float restAngle;            // DampedRotarySpring target displacement
	public float lowerAngle;           // RotaryLimit lower bound (radians)
	public float upperAngle;           // RotaryLimit upper bound (radians)

	public float motorSpeed;           // SimpleMotor target relative angular speed
	public float maxMotorTorque;       // SimpleMotor torque cap (N m)

	public float frequency;            // Spring frequency in Hz (0 = no row)
	public float dampingRatio;         // Spring damping ratio

	public float springImpulse;        // Accumulated spring-row impulse
	public float lowerImpulse;         // Accumulated lower-limit impulse (>= 0)
	public float upperImpulse;         // Accumulated upper-limit impulse (<= 0)
	public float motorImpulse;         // Accumulated SimpleMotor impulse
	public float reactionTorqueImpulse; // Limit/motor/spring impulse magnitude
}

// Compact creation payload shared by the immediate PhysicsWorld APIs and the
// queued Create* commands. Typed defs (DampedRotarySpringDef, RotaryLimitDef,
// SimpleMotorDef) convert into this fixed-size value so the command queue stays
// a plain copyable record.
public struct AuxJointDef
{
	public JointType type;
	public BodyId bodyA;
	public BodyId bodyB;               // Invalid = angular reference is the world

	public float referenceAngle;       // Used when captureReferenceAngle is false
	public bool captureReferenceAngle;

	public float restAngle;            // DampedRotarySpring
	public float lowerAngle;           // RotaryLimit
	public float upperAngle;
	public float motorSpeed;           // SimpleMotor
	public float maxMotorTorque;
	public float frequency;
	public float dampingRatio;

	public bool collideConnected;
	public bool breakable;
	public float breakForce;
	public float breakTorque;
	public bool enabled;

	public static AuxJointDef FromDampedRotarySpring(DampedRotarySpringDef def)
	{
		AuxJointDef aux = Common(def.bodyA, def.bodyB, def.referenceAngle, def.captureReferenceAngle,
			def.collideConnected, def.breakable, def.breakForce, def.breakTorque, def.enabled);
		aux.type = .DampedRotarySpring;
		aux.restAngle = def.restAngle;
		aux.frequency = def.frequency;
		aux.dampingRatio = def.dampingRatio;
		return aux;
	}

	public static AuxJointDef FromRotaryLimit(RotaryLimitDef def)
	{
		AuxJointDef aux = Common(def.bodyA, def.bodyB, def.referenceAngle, def.captureReferenceAngle,
			def.collideConnected, def.breakable, def.breakForce, def.breakTorque, def.enabled);
		aux.type = .RotaryLimit;
		aux.lowerAngle = def.lowerAngle;
		aux.upperAngle = def.upperAngle;
		return aux;
	}

	public static AuxJointDef FromSimpleMotor(SimpleMotorDef def)
	{
		AuxJointDef aux = Common(def.bodyA, def.bodyB, def.referenceAngle, def.captureReferenceAngle,
			def.collideConnected, def.breakable, def.breakForce, def.breakTorque, def.enabled);
		aux.type = .SimpleMotor;
		aux.motorSpeed = def.motorSpeed;
		aux.maxMotorTorque = def.maxMotorTorque;
		return aux;
	}

	private static AuxJointDef Common(BodyId bodyA, BodyId bodyB, float referenceAngle, bool captureReferenceAngle,
		bool collideConnected, bool breakable, float breakForce, float breakTorque, bool enabled)
	{
		AuxJointDef aux = default;
		aux.bodyA = bodyA;
		aux.bodyB = bodyB;
		aux.referenceAngle = referenceAngle;
		aux.captureReferenceAngle = captureReferenceAngle;
		aux.collideConnected = collideConnected;
		aux.breakable = breakable;
		aux.breakForce = breakForce;
		aux.breakTorque = breakTorque;
		aux.enabled = enabled;
		return aux;
	}
}
