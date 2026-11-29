using System;
using RaylibBeef;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;

namespace Example;

using static RaylibBeef.Raylib;

// Toggleable diagnostics drawn on top of the interactive scene: body AABBs,
// contact points and normals, sensor overlaps and a live simulation HUD.
public class DebugOverlay
{
	public bool showAabbs = true;
	public bool showContacts = true;
	public bool showHud = true;

	private const float PixelsPerMeter = Visualizer.PixelsPerMeter;
	private const float NormalLengthMeters = 0.35f;

	private int32 screenWidth;
	private int32 screenHeight;

	public this(int32 screenWidth, int32 screenHeight)
	{
		this.screenWidth = screenWidth;
		this.screenHeight = screenHeight;
	}

	public void ToggleAabbs()
	{
		showAabbs = !showAabbs;
	}

	public void ToggleContacts()
	{
		showContacts = !showContacts;
	}

	public void ToggleHud()
	{
		showHud = !showHud;
	}

	public void Draw(PhysicsWorld world, float alpha)
	{
		if (showAabbs)
			DrawAabbs(world);
		if (showContacts)
			DrawContacts(world);
		if (showHud)
			DrawHud(world);
	}

	private Vector2 ToScreen(Vector2D worldPosition)
	{
		return .(worldPosition.x * PixelsPerMeter, screenHeight - worldPosition.y * PixelsPerMeter);
	}

	private void DrawAabbs(PhysicsWorld world)
	{
		int slotCount = world.GetBodySlotCount();
		for (int i = 0; i < slotCount; i++)
		{
			BodyId id = world.GetBodyIdAtSlot(i);
			if (!id.IsValid)
				continue;

			AABB aabb;
			if (!world.TryGetBodyAABB(id, out aabb) || !aabb.IsValid)
				continue;

			Color color = .(40, 170, 90, 180);
			if (world.IsBodySleeping(id))
				color = .(120, 120, 120, 150);

			float minX = aabb.min.x * PixelsPerMeter;
			float minY = screenHeight - aabb.max.y * PixelsPerMeter;
			float width = (aabb.max.x - aabb.min.x) * PixelsPerMeter;
			float height = (aabb.max.y - aabb.min.y) * PixelsPerMeter;

			DrawRectangleLinesEx(.(minX, minY, width, height), 1.0f, color);
		}
	}

	private void DrawContacts(PhysicsWorld world)
	{
		int contactCount = world.GetContactEventCount();
		for (int i = 0; i < contactCount; i++)
		{
			ContactEvent contactEvent;
			if (!world.TryGetContactEvent(i, out contactEvent))
				continue;

			Vector2 point = ToScreen(contactEvent.point);
			Vector2 normalEnd = .(
				point.x + contactEvent.normal.x * NormalLengthMeters * PixelsPerMeter,
				point.y - contactEvent.normal.y * NormalLengthMeters * PixelsPerMeter);

			DrawCircleV(point, 3.5f, RED);
			DrawLineEx(point, normalEnd, 2.0f, ORANGE);
		}

		int sensorCount = world.GetSensorEventCount();
		for (int i = 0; i < sensorCount; i++)
		{
			SensorEvent sensorEvent;
			if (!world.TryGetSensorEvent(i, out sensorEvent))
				continue;

			Vector2 point = ToScreen(sensorEvent.point);
			Vector2 normalEnd = .(
				point.x + sensorEvent.normal.x * NormalLengthMeters * PixelsPerMeter,
				point.y - sensorEvent.normal.y * NormalLengthMeters * PixelsPerMeter);

			DrawCircleLinesV(point, 8.0f, SKYBLUE);
			DrawLineEx(point, normalEnd, 1.5f, SKYBLUE);
		}
	}

	private void DrawHud(PhysicsWorld world)
	{
		const int32 panelX = 12;
		const int32 panelY = 12;
		const int32 panelWidth = 620;
		const int32 lineHeight = 21;
		const int32 fontSize = 18;
		const int32 textX = panelX + 14;

		int32 textY = panelY + 10;
		DrawRectangle(panelX, panelY, panelWidth, 280, .(20, 24, 32, 205));
		DrawRectangleLines(panelX, panelY, panelWidth, 280, .(90, 110, 140, 230));

		DrawText(scope $"FPS {GetFPS()}   tick {world.TickCount}", textX, textY, fontSize, RAYWHITE);
		textY += lineHeight;

		int activeBodies = CountActiveBodies(world);
		int sleepingBodies = world.GetSleepingBodyCount();
		DrawText(scope $"bodies {activeBodies}   awake {activeBodies - sleepingBodies}   sleeping {sleepingBodies}", textX, textY, fontSize, RAYWHITE);
		textY += lineHeight;

		DrawText(scope $"manifolds {world.GetManifoldCacheCount()}   contact events {world.GetContactEventCount()}   sensor events {world.GetSensorEventCount()}", textX, textY, fontSize, RAYWHITE);
		textY += lineHeight;

		DrawText(scope $"constraints {world.GetSolverConstraintCount()}   warm started {world.GetWarmStartedConstraintCount()}   rows {world.GetConstraintRowCount()}", textX, textY, fontSize, RAYWHITE);
		textY += lineHeight;

		DrawText(scope $"joints {world.GetJointCount()}   colors {world.GetConstraintColorCount()}   breaks {world.GetTotalJointBreakCount()}", textX, textY, fontSize, RAYWHITE);
		textY += lineHeight;

		if (world.WorkerCount == 0)
			DrawText("workers 0 (single-thread parity mode)", textX, textY, fontSize, YELLOW);
		else
			DrawText(scope $"workers {world.WorkerCount} (multi-threaded)", textX, textY, fontSize, LIME);
		textY += lineHeight;

		char8[19] hashText = ?;
		FormatHash(world.ComputeStateHash(), &hashText[0]);
		DrawText(&hashText[0], textX + MeasureText("state hash ", fontSize), textY, fontSize, ORANGE);
		DrawText("state hash ", textX, textY, fontSize, RAYWHITE);
		textY += lineHeight;

		DrawText("[B] AABBs   [C] contacts   [J] joints   [H] HUD   [T] threads", textX, textY, fontSize, LIGHTGRAY);
		textY += lineHeight;

		DrawText("[1] circle [2] box [3] capsule [4] polygon", textX, textY, fontSize, LIGHTGRAY);
		textY += lineHeight;

		DrawText("[LMB] drag body / blast   [RMB] random spawn   [X] clear spawned", textX, textY, fontSize, LIGHTGRAY);

		// Unused in the HUD itself, but kept so a narrow window cannot clip the
		// controls into the scene unintentionally.
		if (screenWidth < panelWidth + 24)
			DrawText("window too narrow for full HUD", textX, textY + lineHeight, fontSize, RED);
	}

	private static int CountActiveBodies(PhysicsWorld world)
	{
		int32 count = 0;
		int slotCount = world.GetBodySlotCount();
		for (int i = 0; i < slotCount; i++)
		{
			if (world.GetBodyIdAtSlot(i).IsValid)
				count++;
		}
		return count;
	}

	private static void FormatHash(uint64 value, char8* buffer)
	{
		buffer[0] = '0';
		buffer[1] = 'x';
		for (int32 i = 0; i < 16; i++)
		{
			uint8 nibble = (uint8)((value >> (60 - i * 4)) & 0xF);
			buffer[2 + i] = nibble < 10
				? (char8)('0' + nibble)
				: (char8)('A' + (nibble - 10));
		}
		buffer[18] = 0;
	}
}
