using System;
using RaylibBeef;
using _2DPhysics;
using _2DPhysics.Bodies;

namespace Example;

using static RaylibBeef.Raylib;

class Box
{
	private float width;
	private float height;
	private Color color;
	private int32 screenHeight;

	private PhysicsWorld world;
	public Rigidbody rb;

	public this(PhysicsWorld world, float centerX, float centerY, float width, float height, float angleDegrees, Color color, bool isStatic = true, int32 screenHeight = 600)
	{
		this.world = world;
		this.width = width;
		this.height = height;
		this.color = color;
		this.screenHeight = screenHeight;

		float ppm = Circle.PixelsPerMeter;

		float worldX = centerX / ppm;
		float worldY = (screenHeight - centerY) / ppm;
		float worldWidth = width / ppm;
		float worldHeight = height / ppm;

		rb = world.AddBody(.(worldX, worldY), mass: 2.0f, isStatic: isStatic);
		rb.rotation = angleDegrees * (Math.PI_f / 180.0f);
		rb.SetBoxShape(worldWidth, worldHeight, restitution: 0.65f, friction: 0.5f);
	}

	public ~this()
	{
		if (world != null)
			world.DestroyBody(rb);
	}

	public void Draw(float alpha = 1.0f)
	{
		if (!rb.TryGetRenderTransform(alpha, var worldPos, var worldRotation))
			return;

		float ppm = Circle.PixelsPerMeter;
		float screenCenterX = worldPos.x * ppm;
		float screenCenterY = screenHeight - (worldPos.y * ppm);
		float angleDegrees = worldRotation * (180.0f / Math.PI_f);

		Rectangle rect = .(screenCenterX, screenCenterY, width, height);
		Vector2 origin = .(width * 0.5f, height * 0.5f);

		DrawRectanglePro(rect, origin, -angleDegrees, color);
	}
}
