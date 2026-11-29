using System;
using RaylibBeef;
using Stampede2D;
using Stampede2D.Bodies;

namespace Example;

using static RaylibBeef.Raylib;

public class Circle : Visualizer
{
	private float radiusPixels;
	private Vector2D localOffset;

	public this(PhysicsWorld world, Rigidbody rb, float radiusMeters, Color color, int32 screenHeight = 600, Vector2D offset = .Zero, bool sensor = false, bool ownsBody = true)
		: base(world, rb, color, screenHeight, sensor, ownsBody)
	{
		this.radiusPixels = radiusMeters * PixelsPerMeter;
		this.localOffset = offset;
	}

	public override void Draw(float alpha)
	{
		Vector2D worldPosition;
		float worldRotation;
		if (!TryGetBodyTransform(alpha, out worldPosition, out worldRotation))
			return;

		Vector2D shapeCenter = worldPosition + localOffset.Rotate(worldRotation);
		Vector2 screenCenter = ToScreen(shapeCenter);

		DrawCircleV(screenCenter, radiusPixels, GetFillColor());
		DrawCircleLinesV(screenCenter, radiusPixels, GetOutlineColor());

		// Radial spoke makes rotation visible even on a featureless disc.
		Vector2 rim = .(
			screenCenter.x + Math.Cos(worldRotation) * radiusPixels,
			screenCenter.y - Math.Sin(worldRotation) * radiusPixels);
		DrawLineEx(screenCenter, rim, 2.0f, RAYWHITE);
	}
}
