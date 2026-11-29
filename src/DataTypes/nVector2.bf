using System;

namespace _2DPhysics;

public struct nVector2
{
	public float x;
	public float y;

	public static Self Zero => .(0, 0);
	public static Self One => .(1, 1);

	public this(float x, float y)
	{
		this.x = x;
		this.y = y;
	}

	public float LengthSquared => x * x + y * y;
	public float Length => Math.Sqrt(LengthSquared);

	public Self Normalized
	{
		get
		{
			float len = Length;
			if (len > 0.00001f)
				return .(x / len, y / len);
			return .Zero;
		}
	}

	public static float Dot(Self a, Self b) => a.x * b.x + a.y * b.y;

	public static Self Lerp(Self a, Self b, float t)
	{
		return .(Math.Lerp(a.x, b.x, t), Math.Lerp(a.y, b.y, t));
	}

	public static Self operator+(Self a, Self b) => .(a.x + b.x, a.y + b.y);
	public static Self operator-(Self a, Self b) => .(a.x - b.x, a.y - b.y);
	public static Self operator-(Self a) => .(-a.x, -a.y);
	public static Self operator*(Self a, float scalar) => .(a.x * scalar, a.y * scalar);
	public static Self operator*(float scalar, Self a) => .(a.x * scalar, a.y * scalar);
	public static Self operator/(Self a, float scalar) => .(a.x / scalar, a.y / scalar);

	public void operator+=(Self rhs) mut
	{
		x += rhs.x;
		y += rhs.y;
	}

	public void operator-=(Self rhs) mut
	{
		x -= rhs.x;
		y -= rhs.y;
	}

	public void operator*=(float scalar) mut
	{
		x *= scalar;
		y *= scalar;
	}
}
