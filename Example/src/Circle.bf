using System;
using RaylibBeef;
using _2DPhysics;
using _2DPhysics.Bodies;

namespace Example;

using static RaylibBeef.Raylib;

class Circle
{
	public const float PixelsPerMeter = 50.0f;

	private int32 posX;
	private int32 posY;
	private float size;
	private Color color;
	private int32 screenHeight;

	private PhysicsWorld world;
	public Rigidbody rb;

	public this(PhysicsWorld world, int32 x, int32 y, float size, Color color, bool isStatic = false, int32 screenHeight = 600)
	{
		this.world = world;
		this.posX = x;
		this.posY = y;
		this.size = size;
		this.color = color;
		this.screenHeight = screenHeight;

		float worldX = x / PixelsPerMeter;
		float worldY = (screenHeight - y) / PixelsPerMeter;
		float worldRadius = size / PixelsPerMeter;

		rb = world.AddBody(.(worldX, worldY), mass: 1.0f, isStatic: isStatic);
		rb.SetCircleShape(worldRadius, restitution: 0.65f, friction: 0.5f);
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

		posX = (int32)(worldPos.x * PixelsPerMeter);
		posY = (int32)(screenHeight - (worldPos.y * PixelsPerMeter));

		DrawCircle(posX, posY, size, color);

		int32 lineEndX = posX + (int32)(Math.Cos(worldRotation) * size);
		int32 lineEndY = posY - (int32)(Math.Sin(worldRotation) * size);
		DrawLine(posX, posY, lineEndX, lineEndY, RAYWHITE);
	}
}
