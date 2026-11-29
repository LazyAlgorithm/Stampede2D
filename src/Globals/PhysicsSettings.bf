namespace Stampede2D.Globals;

public class PhysicsSettings
{
	public const float GravityConstant = -9.81f;
	public const float DeltaTime = 1.0f / 60.0f;
	public const double MaxFrameTime = 0.25;

	// Sequential impulse solver iteration counts.
	public const int VelocityIterations = 8;
	public const int PositionIterations = 3;

	// Collision stabilization (meters).
	public const float LinearSlop = 0.005f;
	public const float BroadphaseMargin = 0.05f;

	// Joint stabilization: the length error a rigid distance joint may keep, and
	// the angular equivalent for limit rows added by later joint types.
	public const float JointLinearSlop = 0.005f;
	public const float JointAngularSlop = 0.01f;

	// Sleeping thresholds.
	public const float TimeToSleep = 0.5f;
	public const float LinearSleepTolerance = 0.05f;
	public const float AngularSleepTolerance = 0.05f;
}
