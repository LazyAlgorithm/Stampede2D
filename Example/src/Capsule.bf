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
	private Vector2D localOffset;

	public this(PhysicsWorld world, Rigidbody rb, float halfLengthMeters, float radiusMeters, Color color, int32 screenHeight = 600, Vector2D offset = .Zero, bool sensor = false, bool ownsBody = true)
		: base(world, rb, color, screenHeight, sensor, ownsBody)
	{
		this.halfLengthMeters = halfLengthMeters;
		this.radiusMeters = radiusMeters;
		this.localOffset = offset;
	}

	public override void Draw(float alpha)
	{
		Vector2D worldPosition;
		float worldRotation;
		if (!TryGetBodyTransform(alpha, out worldPosition, out worldRotation))
			return;

		Vector2D axis = .(Math.Cos(worldRotation), Math.Sin(worldRotation));
		Vector2D shapeCenter = worldPosition + localOffset.Rotate(worldRotation);
		Vector2D capA = shapeCenter + axis * halfLengthMeters;
		Vector2D capB = shapeCenter - axis * halfLengthMeters;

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
		Vector2D perpendicular = axis.Perp * radiusMeters;
		DrawLineEx(ToScreen(capA + perpendicular), ToScreen(capB + perpendicular), 2.0f, outline);
		DrawLineEx(ToScreen(capA - perpendicular), ToScreen(capB - perpendicular), 2.0f, outline);
		DrawCircleLinesV(screenCapA, radiusPixels, outline);
		DrawCircleLinesV(screenCapB, radiusPixels, outline);

		// Centre line shows the capsule's orientation.
		DrawLineEx(screenCapB, screenCapA, 1.5f, RAYWHITE);
	}
}
