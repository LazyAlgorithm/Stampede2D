using _2DPhysics.Bodies;

namespace _2DPhysics.Collision;

public struct ContactManifold
{
	public BodyId bodyA;
	public BodyId bodyB;
	public nVector2 normal;       // Points from bodyB toward bodyA
	public float penetration;
	public nVector2 contactPoint;
}
