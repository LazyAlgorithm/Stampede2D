using System;
using RaylibBeef;
using Stampede2D;
using Stampede2D.Bodies;

namespace Example;

using static RaylibBeef.Raylib;

// Shared screen-space conversion and state tinting for every example visualizer.
// Physics positions are meters in a y-up world; Raylib draws pixels in a y-down
// window, so all drawing goes through ToScreen().
public class Visualizer
{
	public const float PixelsPerMeter = 50.0f;

	protected PhysicsWorld world;
	protected Rigidbody rb;
	protected Color baseColor;
	protected int32 screenHeight;
	protected bool sensor;
	protected bool ownsBody;

	public Rigidbody Rb => rb;
	public BodyId BodyId => rb.id;
	public bool IsSleeping => rb.IsSleeping;

	public this(PhysicsWorld world, Rigidbody rb, Color baseColor, int32 screenHeight, bool sensor = false, bool ownsBody = true)
	{
		this.world = world;
		this.rb = rb;
		this.baseColor = baseColor;
		this.screenHeight = screenHeight;
		this.sensor = sensor;
		this.ownsBody = ownsBody;
	}

	// Compound bodies share one Rigidbody between several visualizers, so only the
	// visualizer that created the body is allowed to destroy it.
	public ~this()
	{
		if (ownsBody && world != null)
			world.DestroyBody(rb);
	}

	public virtual void Draw(float alpha)
	{
	}

	protected bool TryGetBodyTransform(float alpha, out Vector2D worldPosition, out float worldRotation)
	{
		return rb.TryGetRenderTransform(alpha, out worldPosition, out worldRotation);
	}

	protected Vector2 ToScreen(Vector2D worldPosition)
	{
		return .(worldPosition.x * PixelsPerMeter, screenHeight - worldPosition.y * PixelsPerMeter);
	}

	// Sleeping bodies are blended toward a cool gray. Sensors keep their color but
	// drop to a translucent fill so the overlap volume stays readable.
	protected Color GetFillColor()
	{
		Color result = baseColor;

		if (rb.IsSleeping)
		{
			result.r = (uint8)((result.r + 120) / 2);
			result.g = (uint8)((result.g + 130) / 2);
			result.b = (uint8)((result.b + 150) / 2);
		}

		if (sensor)
			result.a = 70;

		return result;
	}

	protected Color GetOutlineColor()
	{
		Color result = GetFillColor();
		result.a = 220;
		return result;
	}
}
