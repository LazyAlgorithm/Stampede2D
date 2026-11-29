namespace Stampede2D.Joints;

// Tuned data of one Weld (fixed) joint. Two point rows make the body-local
// anchors coincident and one angular row holds the relative angle at
// referenceAngle, so the two bodies behave as one rigid body. stiffness 0 keeps
// the weld fully rigid; a positive stiffness (N/m for the point rows, N m/rad
// for the angular row) with damping (N s/m, N m s/rad) turns every row into the
// Box2D soft row form (gamma/bias), which lets the weld deflect under load and
// recover. The accumulated impulses live here for warm starting, snapshots and
// the state hash.
public struct WeldJoint
{
	public nVector2 localAnchorA;
	public nVector2 localAnchorB;
	public nVector2 worldAnchorB;      // Fixed world point when bodyB is Invalid

	public float referenceAngle;       // Captured relative angle at creation

	public float stiffness;            // Soft-weld stiffness (0 = rigid)
	public float damping;              // Soft-weld damping

	public nVector2 pointImpulse;      // Accumulated point-row impulses (X/Y)
	public float angularImpulse;       // Accumulated angular-row impulse

	public float reactionImpulse;      // Point-impulse magnitude
	public float reactionTorqueImpulse; // Angular-impulse magnitude
}
