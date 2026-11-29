namespace _2DPhysics.Colliders;

public struct AABB
{
	public nVector2 min;
	public nVector2 max;

	public this(nVector2 min, nVector2 max)
	{
		this.min = min;
		this.max = max;
	}
}