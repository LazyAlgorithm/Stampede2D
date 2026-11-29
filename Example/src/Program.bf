using System;
using RaylibBeef;
using _2DPhysics;
using static RaylibBeef.Raylib;

namespace Example;

class Program
{
	public static int Main(String[] args)
	{
		for (int32 argIndex = 0; argIndex < args.Count; argIndex++)
		{
			if (args[argIndex] == "--test-compound")
				return CompoundTests.Run();

			if (args[argIndex] == "--test-determinism-basic")
				return DeterminismTests.Run();

			if (args[argIndex] == "--test-shapes-geometry")
				return ShapeGeometryTests.Run();

			if (args[argIndex] == "--test-narrowphase-basic")
				return NarrowphaseTests.Run();

			if (args[argIndex] == "--test-narrowphase-poly-chain")
				return PolyChainTests.Run();

			if (args[argIndex] == "--test-broadphase-sleep")
				return BroadphaseSleepTests.Run();

			if (args[argIndex] == "--test-solver-stack")
				return SolverStackTests.Run();

			if (args[argIndex] == "--test-jobsystem")
				return JobSystemTests.Run();

			if (args[argIndex] == "--test-mt-parity")
				return MTParityTests.Run();
		}

		const int32 screenWidth = 800;
		const int32 screenHeight = 600;

		SetConfigFlags(.FLAG_MSAA_4X_HINT | .FLAG_VSYNC_HINT);
		InitWindow(screenWidth, screenHeight, scope $"Raylib Beef {RAYLIB_VERSION_MAJOR}.{RAYLIB_VERSION_MINOR}.{RAYLIB_VERSION_PATCH}");
		InitAudioDevice();

		let beefMain = Color(165, 47, 78, 255);

		PhysicsWorld world = scope .();
		world.SetWorldBounds(screenWidth / Circle.PixelsPerMeter, screenHeight / Circle.PixelsPerMeter);

		// Circle rolling down the static ramp.
		Circle rampCircle = scope .(world, 150, 200, 20, ORANGE, isStatic: false, screenHeight);

		// Circle vs circle: the upper circle falls onto the one resting on the floor.
		Circle lowerCircle = scope .(world, 425, 580, 20, beefMain, isStatic: false, screenHeight);
		Circle upperCircle = scope .(world, 425, 380, 20, MAROON, isStatic: false, screenHeight);

		// Circle vs box: the circle falls onto the box resting on the floor.
		Circle boxCircle = scope .(world, 690, 380, 18, DARKGREEN, isStatic: false, screenHeight);

		// Angled static ramp.
		Box ramp = scope .(world, 220, 350, 300, 25, -20.0f, DARKGRAY, isStatic: true, screenHeight);

		// Rotated box falling onto the ramp.
		Box rampBox = scope .(world, 330, 120, 40, 40, 35.0f, GOLD, isStatic: false, screenHeight);

		// Box vs box: the rotated upper box falls onto the lower one.
		Box lowerBox = scope .(world, 500, 585, 70, 30, 0.0f, BLUE, isStatic: false, screenHeight);
		Box upperBox = scope .(world, 505, 300, 45, 45, 20.0f, GREEN, isStatic: false, screenHeight);

		// Box supporting the falling circle.
		Box restingBox = scope .(world, 690, 580, 70, 40, 0.0f, PURPLE, isStatic: false, screenHeight);

		world.Simulate();

		while (!WindowShouldClose())
		{
			BeginDrawing();
			ClearBackground(RAYWHITE);

			ramp.Draw(world.Alpha);

			rampCircle.Draw(world.Alpha);
			lowerCircle.Draw(world.Alpha);
			upperCircle.Draw(world.Alpha);
			boxCircle.Draw(world.Alpha);

			rampBox.Draw(world.Alpha);
			lowerBox.Draw(world.Alpha);
			upperBox.Draw(world.Alpha);
			restingBox.Draw(world.Alpha);

			DrawFPS(20, 20);
			EndDrawing();
		}

		world.Stop();

		CloseAudioDevice();
		CloseWindow();

		return 0;
	}
}
