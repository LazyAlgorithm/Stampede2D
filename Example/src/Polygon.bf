using System;
using RaylibBeef;
using _2DPhysics;
using _2DPhysics.Bodies;

namespace Example;

using static RaylibBeef.Raylib;

// Convex polygon visualizer. The engine caps polygons at 8 vertices, so the
// local vertex buffer here is fixed and needs no per-draw allocation.
public class Polygon : Visualizer
{
	private const int MaxVertices = 8;

	private nVector2[MaxVertices] localVertices;
	private int vertexCount;

	public this(PhysicsWorld world, Rigidbody rb, Span<nVector2> vertices, Color color, int32 screenHeight = 600, bool sensor = false, bool ownsBody = true)
		: base(world, rb, color, screenHeight, sensor, ownsBody)
	{
		vertexCount = Math.Min(vertices.Length, MaxVertices);
		for (int i = 0; i < vertexCount; i++)
			localVertices[i] = vertices[i];
	}

	public override void Draw(float alpha)
	{
		nVector2 worldPosition;
		float worldRotation;
		if (!TryGetBodyTransform(alpha, out worldPosition, out worldRotation))
			return;

		if (vertexCount < 3)
			return;

		Color fill = GetFillColor();
		Color outline = GetOutlineColor();

		Vector2 first = ScreenVertex(worldPosition, worldRotation, 0);
		for (int i = 1; i < vertexCount - 1; i++)
		{
			Vector2 second = ScreenVertex(worldPosition, worldRotation, i);
			Vector2 third = ScreenVertex(worldPosition, worldRotation, i + 1);
			DrawTriangle(first, second, third, fill);
		}

		for (int i = 0; i < vertexCount; i++)
		{
			int next = (i + 1) % vertexCount;
			DrawLineEx(ScreenVertex(worldPosition, worldRotation, i), ScreenVertex(worldPosition, worldRotation, next), 2.0f, outline);
		}
	}

	private Vector2 ScreenVertex(nVector2 worldPosition, float worldRotation, int index)
	{
		return ToScreen(worldPosition + localVertices[index].Rotate(worldRotation));
	}
}
