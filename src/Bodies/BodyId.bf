namespace _2DPhysics.Bodies;

// Lightweight handle into the SoA body storage. The generation invalidates
// handles to slots that have since been destroyed and reused.
public struct BodyId
{
	public uint32 index;
	public uint32 generation;

	public this(uint32 index, uint32 generation)
	{
		this.index = index;
		this.generation = generation;
	}

	public bool IsValid => generation != 0 && index != uint32.MaxValue;

	public static BodyId Invalid => .(uint32.MaxValue, 0);

	public bool Equals(BodyId other)
	{
		return index == other.index && generation == other.generation;
	}
}
