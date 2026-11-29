namespace Stampede2D.Joints;

// Tuned data of one Distance / Rope / Spring joint. Anchors are body-local and
// converted at creation; when the joint is anchored to the world, worldAnchorB
// holds the fixed world point instead. Impulse is the accumulated warm-start
// impulse of the joint's single row and lives here (not in the manifold cache),
// so snapshots and the state hash carry it naturally.
public struct DistanceJoint
{
	public nVector2 localAnchorA;
	public nVector2 localAnchorB;
	public nVector2 worldAnchorB;   // Fixed world point when bodyB is Invalid

	public float minLength;         // Lower length bound (0 for rope)
	public float maxLength;         // Upper length bound (rest length for hard joints)
	public float restLength;        // Spring rest length / hard equality target

	public float frequency;         // Spring frequency in Hz (0 = rigid)
	public float dampingRatio;      // Spring damping ratio

	public float impulse;           // Accumulated solver impulse (row 0, warm start)
	public float reactionImpulse;   // Accumulated impulse copied out at publish
}
