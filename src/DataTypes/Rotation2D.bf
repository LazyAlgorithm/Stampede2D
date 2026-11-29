using _2DPhysics.Globals;

namespace _2DPhysics;

// Cached cosine/sine pair. Bodies compute this once per step so narrowphase and
// the solver can transform points without repeated deterministic trig calls.
public struct Rotation2D
{
	public Scalar cos;
	public Scalar sin;

	public static Rotation2D Identity => .(1.0f, 0.0f);

	public this(Scalar angleRadians)
	{
		cos = PhysicsMath.Cos(angleRadians);
		sin = PhysicsMath.Sin(angleRadians);
	}

	public this(Scalar cos, Scalar sin)
	{
		this.cos = cos;
		this.sin = sin;
	}

	public bool IsIdentity => cos == 1.0f && sin == 0.0f;

	public Rotation2D Inverse => .(cos, -sin);

	public nVector2 XAxis => .(cos, sin);
	public nVector2 YAxis => .(-sin, cos);

	// Returns the angle in [-pi, pi].
	public Scalar Angle => PhysicsMath.Atan2(sin, cos);

	public nVector2 Rotate(nVector2 value)
	{
		return .(cos * value.x - sin * value.y, sin * value.x + cos * value.y);
	}

	public nVector2 InvRotate(nVector2 value)
	{
		return .(cos * value.x + sin * value.y, -sin * value.x + cos * value.y);
	}
}
