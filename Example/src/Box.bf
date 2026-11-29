using System;
using RaylibBeef;
using Stampede2D;
using Stampede2D.Bodies;

namespace Example;

using static RaylibBeef.Raylib;

public class Box : Visualizer
{
	private float widthPixels;
	private float heightPixels;
	private Vector2D localOffset;

	public this(PhysicsWorld world, Rigidbody rb, float widthPixels, float heightPixels, Color color, int32 screenHeight = 600, Vector2D offset = .Zero, bool sensor = false, bool ownsBody = true)
		: base(world, rb, color, screenHeight, sensor, ownsBody)
	{
		this.widthPixels = widthPixels;
		this.heightPixels = heightPixels;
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
		float angleDegrees = worldRotation * (180.0f / Math.PI_f);

		Rectangle rectangle = .(screenCenter.x, screenCenter.y, widthPixels, heightPixels);
		Vector2 origin = .(widthPixels * 0.5f, heightPixels * 0.5f);

		// Draw a slightly larger slab first to give the rotated rectangle an
		// outline without an axis-aligned bounding rectangle.
		float outline = 3.0f;
		Rectangle outlineRectangle = .(screenCenter.x, screenCenter.y, widthPixels + outline, heightPixels + outline);
		Vector2 outlineOrigin = .((widthPixels + outline) * 0.5f, (heightPixels + outline) * 0.5f);

		DrawRectanglePro(outlineRectangle, outlineOrigin, -angleDegrees, GetOutlineColor());
		DrawRectanglePro(rectangle, origin, -angleDegrees, GetFillColor());
	}
}
