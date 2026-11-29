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

	public static AABB FromCenterExtents(nVector2 center, nVector2 halfExtents)
	{
		return .(center - halfExtents, center + halfExtents);
	}

	public nVector2 Center => (min + max) * 0.5f;

	// Half-size of the box (max - min) / 2.
	public nVector2 Extents => (max - min) * 0.5f;

	public float Width => max.x - min.x;
	public float Height => max.y - min.y;
	public float Area => Width * Height;
	public float Perimeter => 2.0f * (Width + Height);

	public bool IsValid => min.x <= max.x && min.y <= max.y;

	public bool Overlaps(AABB other)
	{
		return min.x <= other.max.x && max.x >= other.min.x
			&& min.y <= other.max.y && max.y >= other.min.y;
	}

	public bool Contains(nVector2 point)
	{
		return point.x >= min.x && point.x <= max.x
			&& point.y >= min.y && point.y <= max.y;
	}

	public bool Contains(AABB other)
	{
		return other.min.x >= min.x && other.max.x <= max.x
			&& other.min.y >= min.y && other.max.y <= max.y;
	}

	public AABB Expanded(float margin)
	{
		return .(.(min.x - margin, min.y - margin), .(max.x + margin, max.y + margin));
	}

	public AABB Expanded(nVector2 margin)
	{
		return .(.(min.x - margin.x, min.y - margin.y), .(max.x + margin.x, max.y + margin.y));
	}

	public AABB Combined(AABB other)
	{
		return .(nVector2.Min(min, other.min), nVector2.Max(max, other.max));
	}
}
