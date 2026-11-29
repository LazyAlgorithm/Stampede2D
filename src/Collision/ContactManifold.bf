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

// Cached solver impulses keyed by the canonical pair key. The P3b warm-started
// solver fills and consumes this cache; P1c only owns it so snapshot save and
// restore already round-trip the rollback-relevant state it will hold. Entries
// must be kept sorted by pairKey so snapshots and hashes stay deterministic.
public struct WarmStartImpulse
{
	public uint64 pairKey;
	public float normalImpulse;
	public float tangentImpulse;

	public this(uint64 pairKey, float normalImpulse, float tangentImpulse)
	{
		this.pairKey = pairKey;
		this.normalImpulse = normalImpulse;
		this.tangentImpulse = tangentImpulse;
	}
}
