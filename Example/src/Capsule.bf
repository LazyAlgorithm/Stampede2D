using System;
using RaylibBeef;
using Stampede2D;
using Stampede2D.Bodies;

namespace Example;

using static RaylibBeef.Raylib;

// Renders a capsule as a rotated rectangle body plus its two circular caps.
public class Capsule : Visualizer
{
	private float halfLengthMeters;
	private float radiusMeters;
	private nVector2 localOffset;

	public this(PhysicsWorld world, Rigidbody rb, float halfLengthMeters, float radiusMeters, Color color, int32 screenHeight = 600, nVector2 offset = .Zero, bool sensor = false, bool ownsBody = true)
		: base(world, rb, color, screenHeight, sensor, ownsBody)
	{
		this.halfLengthMeters = halfLengthMeters;
		this.radiusMeters = radiusMeters;
		this.localOffset = offset;
	}

	public override void Draw(float alpha)
	{
		nVector2 worldPosition;
		float worldRotation;
		if (!TryGetBodyTransform(alpha, out worldPosition, out worldRotation))
			return;

		nVector2 axis = .(Math.Cos(worldRotation), Math.Sin(worldRotation));
		nVector2 shapeCenter = worldPosition + localOffset.Rotate(worldRotation);
		nVector2 capA = shapeCenter + axis * halfLengthMeters;
		nVector2 capB = shapeCenter - axis * halfLengthMeters;

		float halfLengthPixels = halfLengthMeters * PixelsPerMeter;
		float radiusPixels = radiusMeters * PixelsPerMeter;
		float angleDegrees = worldRotation * (180.0f / Math.PI_f);

		Vector2 screenCenter = ToScreen(shapeCenter);
		Vector2 screenCapA = ToScreen(capA);
		Vector2 screenCapB = ToScreen(capB);

		Color fill = GetFillColor();
		Color outline = GetOutlineColor();

		Rectangle body = .(screenCenter.x, screenCenter.y, halfLengthPixels * 2.0f, radiusPixels * 2.0f);
		Vector2 origin = .(halfLengthPixels, radiusPixels);
		DrawRectanglePro(body, origin, -angleDegrees, fill);

		DrawCircleV(screenCapA, radiusPixels, fill);
		DrawCircleV(screenCapB, radiusPixels, fill);

		// Side edges: the rectangle already covers the interior, so only the two
		// long tangent lines plus the cap rims need outlining.
		nVector2 perpendicular = axis.Perp * radiusMeters;
		DrawLineEx(ToScreen(capA + perpendicular), ToScreen(capB + perpendicular), 2.0f, outline);
		DrawLineEx(ToScreen(capA - perpendicular), ToScreen(capB - perpendicular), 2.0f, outline);
		DrawCircleLinesV(screenCapA, radiusPixels, outline);
		DrawCircleLinesV(screenCapB, radiusPixels, outline);

		// Centre line shows the capsule's orientation.
		DrawLineEx(screenCapB, screenCapA, 1.5f, RAYWHITE);
	}
}
