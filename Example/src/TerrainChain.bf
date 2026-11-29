using System;
using System.Collections;
using RaylibBeef;
using Stampede2D;
using Stampede2D.Bodies;

namespace Example;

using static RaylibBeef.Raylib;

// Polyline terrain visualizer for Chain colliders. Vertices are copied into a
// fixed buffer at construction so drawing never allocates.
public class TerrainChain : Visualizer
{
	private const int MaxVertices = 64;

	private nVector2[MaxVertices] localVertices;
	private int vertexCount;
	private bool loop;

	public this(PhysicsWorld world, Rigidbody rb, List<nVector2> vertices, bool loop, Color color, int32 screenHeight = 600)
		: base(world, rb, color, screenHeight)
	{
		this.loop = loop;
		vertexCount = Math.Min(vertices.Count, MaxVertices);
		for (int i = 0; i < vertexCount; i++)
			localVertices[i] = vertices[i];
	}

	public override void Draw(float alpha)
	{
		nVector2 worldPosition;
		float worldRotation;
		if (!TryGetBodyTransform(alpha, out worldPosition, out worldRotation))
			return;

		if (vertexCount < 2)
			return;

		Color fill = GetFillColor();
		Color outline = GetOutlineColor();
		int segmentCount = loop ? vertexCount : vertexCount - 1;

		for (int i = 0; i < segmentCount; i++)
		{
			int next = (i + 1) % vertexCount;
			Vector2 start = ToScreen(worldPosition + localVertices[i].Rotate(worldRotation));
			Vector2 end = ToScreen(worldPosition + localVertices[next].Rotate(worldRotation));
			DrawLineEx(start, end, 7.0f, fill);
			DrawLineEx(start, end, 2.0f, outline);
		}

		// Pegs make the authored vertices (and therefore chain seams) visible.
		for (int i = 0; i < vertexCount; i++)
		{
			Vector2 vertex = ToScreen(worldPosition + localVertices[i].Rotate(worldRotation));
			DrawCircleV(vertex, 3.5f, outline);
		}
	}
}

// One-sided Segment collider visualizer. Segment terrain is drawn as a thick
// line whose facing side matches the engine's left-of-p1-to-p2 surface.
public class TerrainSegment : Visualizer
{
	private nVector2 localP1;
	private nVector2 localP2;
	private float thickness;

	public this(PhysicsWorld world, Rigidbody rb, nVector2 p1, nVector2 p2, Color color, int32 screenHeight = 600, float thickness = 6.0f)
		: base(world, rb, color, screenHeight)
	{
		this.localP1 = p1;
		this.localP2 = p2;
		this.thickness = thickness;
	}

	public override void Draw(float alpha)
	{
		nVector2 worldPosition;
		float worldRotation;
		if (!TryGetBodyTransform(alpha, out worldPosition, out worldRotation))
			return;

		Vector2 start = ToScreen(worldPosition + localP1.Rotate(worldRotation));
		Vector2 end = ToScreen(worldPosition + localP2.Rotate(worldRotation));

		DrawLineEx(start, end, thickness, GetFillColor());
		DrawLineEx(start, end, 2.0f, GetOutlineColor());
		DrawCircleV(start, thickness * 0.5f, GetOutlineColor());
		DrawCircleV(end, thickness * 0.5f, GetOutlineColor());
	}
}
