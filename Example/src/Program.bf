using System;
using System.Collections;
using RaylibBeef;
using Stampede2D;
using Stampede2D.Bodies;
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

			if (args[argIndex] == "--test-determinism-basic" || args[argIndex] == "--test-determinism")
				return DeterminismTests.Run();

			if (args[argIndex] == "--test-all")
				return RunAllTests();

			if (args[argIndex] == "--test-shapes-geometry")
				return ShapeGeometryTests.Run();

			if (args[argIndex] == "--test-narrowphase-basic")
				return NarrowphaseTests.Run();

			if (args[argIndex] == "--test-narrowphase-poly-chain")
				return PolyChainTests.Run();

			if (args[argIndex] == "--test-broadphase-sleep")
				return BroadphaseSleepTests.Run();

			if (args[argIndex] == "--test-sleep-pile")
				return SleepPileTests.Run();

			if (args[argIndex] == "--test-solver-stack")
				return SolverStackTests.Run();

			if (args[argIndex] == "--test-jobsystem")
				return JobSystemTests.Run();

			if (args[argIndex] == "--test-mt-parity")
				return MTParityTests.Run();

			if (args[argIndex] == "--test-joint-distance")
				return JointDistanceTests.Run();

			if (args[argIndex] == "--test-joint-revolute-mouse")
				return JointRevoluteMouseTests.Run();

			if (args[argIndex] == "--test-joint-springs")
				return JointSpringTests.Run();

			if (args[argIndex] == "--test-joint-prismatic-wheel")
				return JointPrismaticWheelTests.Run();

			if (args[argIndex] == "--test-joint-weld-friction-motor")
				return JointWeldFrictionMotorTests.Run();

			if (args[argIndex] == "--test-joint-pulley-gear")
				return JointPulleyGearTests.Run();

			if (args[argIndex] == "--test-joint-groove-ratchet-breakable")
				return JointGrooveRatchetBreakableTests.Run();
		}

		const int32 screenWidth = 1200;
		const int32 screenHeight = 800;
		const float pixelsPerMeter = Visualizer.PixelsPerMeter;

		SetConfigFlags(.FLAG_MSAA_4X_HINT);
		InitWindow(screenWidth, screenHeight, scope $"Raylib Beef {RAYLIB_VERSION_MAJOR}.{RAYLIB_VERSION_MINOR}.{RAYLIB_VERSION_PATCH}");
		SetTargetFPS(60);
		InitAudioDevice();

		PhysicsWorld world = scope .();
		world.SetWorldBounds(screenWidth / pixelsPerMeter, screenHeight / pixelsPerMeter);

		// Draw order is insertion order: terrain, static geometry, the sensor, then
		// the dynamic showcase bodies and interactive spawns.
		List<Visualizer> sceneVisualizers = scope .();
		List<Visualizer> spawnedVisualizers = scope .();
		DebugOverlay overlay = scope .(screenWidth, screenHeight);
		int32 spawnSequence = 0;

		// Chain terrain: one static chain body with several shallow slopes. The
		// ghost-vertex narrowphase keeps bodies from snagging on the seams.
		List<nVector2> terrainVertices = scope .();
		terrainVertices.Add(.(0.0f, 2.8f));
		terrainVertices.Add(.(3.0f, 2.3f));
		terrainVertices.Add(.(6.0f, 1.6f));
		terrainVertices.Add(.(9.0f, 2.0f));
		terrainVertices.Add(.(12.0f, 1.4f));
		terrainVertices.Add(.(15.0f, 2.1f));
		terrainVertices.Add(.(18.0f, 1.5f));
		terrainVertices.Add(.(21.0f, 2.4f));
		terrainVertices.Add(.(24.0f, 2.9f));

		Rigidbody terrainBody = world.AddBody(.Zero, mass: 1.0f, isStatic: true);
		terrainBody.AddChainShape(terrainVertices, false, 0.15f, 0.85f);
		sceneVisualizers.Add(new TerrainChain(world, terrainBody, terrainVertices, false, DARKBROWN, screenHeight));

		// Segment colliders: two one-sided slides. Their surfaces face up because
		// vertices are authored left-to-right.
		Rigidbody leftSlideBody = world.AddBody(.(4.0f, 7.0f), mass: 1.0f, isStatic: true);
		leftSlideBody.rotation = 0.35f;
		leftSlideBody.AddSegmentShape(.(-2.4f, 0.0f), .(2.4f, 0.0f), 0.1f, 0.7f);
		sceneVisualizers.Add(new TerrainSegment(world, leftSlideBody, .(-2.4f, 0.0f), .(2.4f, 0.0f), BROWN, screenHeight));

		Rigidbody rightSlideBody = world.AddBody(.(19.5f, 8.0f), mass: 1.0f, isStatic: true);
		rightSlideBody.rotation = -0.4f;
		rightSlideBody.AddSegmentShape(.(-2.0f, 0.0f), .(2.0f, 0.0f), 0.1f, 0.7f);
		sceneVisualizers.Add(new TerrainSegment(world, rightSlideBody, .(-2.0f, 0.0f), .(2.0f, 0.0f), BROWN, screenHeight));

		// Static Box platform and ramp.
		Rigidbody platformBody = world.AddBody(.(12.0f, 5.0f), mass: 1.0f, isStatic: true);
		platformBody.AddBoxShape(4.0f, 0.4f, 0.1f, 0.7f);
		sceneVisualizers.Add(new Box(world, platformBody, 4.0f * pixelsPerMeter, 0.4f * pixelsPerMeter, DARKGRAY, screenHeight));

		Rigidbody rampBody = world.AddBody(.(7.5f, 9.5f), mass: 1.0f, isStatic: true);
		rampBody.rotation = 0.3f;
		rampBody.AddBoxShape(3.0f, 0.35f, 0.1f, 0.6f);
		sceneVisualizers.Add(new Box(world, rampBody, 3.0f * pixelsPerMeter, 0.35f * pixelsPerMeter, DARKGRAY, screenHeight));

		// Static sensor volume straddling the resting stack. It never deflects the
		// boxes, but their persistent overlap keeps live sensor events in the HUD.
		Rigidbody sensorBody = world.AddBody(.(11.0f, 6.8f), mass: 1.0f, isStatic: true);
		ShapeId sensorShape = sensorBody.AddBoxShape(2.6f, 2.2f, 0.0f, 0.4f);
		world.SetShapeSensor(sensorShape, true);
		sceneVisualizers.Add(new Box(world, sensorBody, 2.6f * pixelsPerMeter, 2.2f * pixelsPerMeter, SKYBLUE, screenHeight, .Zero, true));

		// Dynamic circle showcase.
		Rigidbody ballA = world.AddBody(.(2.0f, 13.0f), mass: 1.0f);
		ballA.SetCircleShape(0.4f, 0.62f, 0.45f);
		ballA.velocity = .(1.8f, -1.0f);
		ballA.angularVelocity = 1.5f;
		sceneVisualizers.Add(new Circle(world, ballA, 0.4f, ORANGE, screenHeight));

		Rigidbody ballB = world.AddBody(.(16.0f, 12.5f), mass: 0.8f);
		ballB.SetCircleShape(0.32f, 0.5f, 0.4f);
		sceneVisualizers.Add(new Circle(world, ballB, 0.32f, MAROON, screenHeight));

		// Dynamic Box showcase.
		Rigidbody squareA = world.AddBody(.(6.0f, 12.0f), mass: 1.2f);
		squareA.AddBoxShape(0.9f, 0.55f, 0.25f, 0.55f);
		squareA.rotation = 0.5f;
		sceneVisualizers.Add(new Box(world, squareA, 0.9f * pixelsPerMeter, 0.55f * pixelsPerMeter, BLUE, screenHeight));

		// Dynamic Capsule showcase.
		Rigidbody capsuleBody = world.AddBody(.(9.0f, 12.5f), mass: 1.0f);
		capsuleBody.AddCapsuleShape(0.45f, 0.25f, 0.3f, 0.5f);
		capsuleBody.rotation = 0.35f;
		sceneVisualizers.Add(new Capsule(world, capsuleBody, 0.45f, 0.25f, GREEN, screenHeight));

		// Dynamic Polygon showcase (regular hexagon).
		nVector2[6] hexagon = .(
			.(0.45f, 0.0f),
			.(0.225f, 0.39f),
			.(-0.225f, 0.39f),
			.(-0.45f, 0.0f),
			.(-0.225f, -0.39f),
			.(0.225f, -0.39f));
		Rigidbody polygonBody = world.AddBody(.(18.0f, 13.5f), mass: 1.0f);
		polygonBody.AddPolygonShape(Span<nVector2>(&hexagon[0], 6), 0.35f, 0.5f);
		polygonBody.rotation = 0.2f;
		sceneVisualizers.Add(new Polygon(world, polygonBody, Span<nVector2>(&hexagon[0], 6), VIOLET, screenHeight));

		// A small resting stack on the platform.
		for (int32 stackIndex = 0; stackIndex < 4; stackIndex++)
		{
			float stackY = 5.55f + 0.55f * (float)stackIndex;
			Rigidbody stackedBody = world.AddBody(.(11.0f, stackY), mass: 1.0f);
			stackedBody.AddBoxShape(0.5f, 0.5f, 0.05f, 0.6f);
			sceneVisualizers.Add(new Box(world, stackedBody, 0.5f * pixelsPerMeter, 0.5f * pixelsPerMeter, PURPLE, screenHeight));
		}

		// Compound body 1: a box handle with an offset circle head. Two visualizers
		// share the same Rigidbody, so only the first one owns (and destroys) it.
		Rigidbody hammerBody = world.AddBody(.(21.0f, 13.0f), mass: 1.4f);
		hammerBody.AddBoxShape(0.9f, 0.3f, 0.3f, 0.5f);
		hammerBody.AddCircleShape(0.32f, 0.45f, 0.5f, .(0.55f, 0.0f));
		hammerBody.rotation = 0.25f;
		hammerBody.angularVelocity = 0.6f;
		sceneVisualizers.Add(new Box(world, hammerBody, 0.9f * pixelsPerMeter, 0.3f * pixelsPerMeter, GOLD, screenHeight));
		sceneVisualizers.Add(new Circle(world, hammerBody, 0.32f, MAROON, screenHeight, .(0.55f, 0.0f), false, false));

		// Compound body 2: a bar with two offset circular weights.
		Rigidbody dumbbellBody = world.AddBody(.(4.0f, 15.0f), mass: 2.0f);
		dumbbellBody.AddBoxShape(1.0f, 0.22f, 0.2f, 0.5f);
		dumbbellBody.AddCircleShape(0.3f, 0.35f, 0.5f, .(-0.55f, 0.0f));
		dumbbellBody.AddCircleShape(0.3f, 0.35f, 0.5f, .(0.55f, 0.0f));
		dumbbellBody.rotation = -0.15f;
		sceneVisualizers.Add(new Box(world, dumbbellBody, 1.0f * pixelsPerMeter, 0.22f * pixelsPerMeter, LIGHTGRAY, screenHeight));
		sceneVisualizers.Add(new Circle(world, dumbbellBody, 0.3f, RED, screenHeight, .(-0.55f, 0.0f), false, false));
		sceneVisualizers.Add(new Circle(world, dumbbellBody, 0.3f, RED, screenHeight, .(0.55f, 0.0f), false, false));

		world.Simulate();

		while (!WindowShouldClose())
		{
			HandleInput(world, spawnedVisualizers, overlay, ref spawnSequence, screenHeight);

			float alpha = world.Alpha;

			BeginDrawing();
			ClearBackground(RAYWHITE);

			for (Visualizer visualizer in sceneVisualizers)
				visualizer.Draw(alpha);
			for (Visualizer visualizer in spawnedVisualizers)
				visualizer.Draw(alpha);

			overlay.Draw(world, alpha);

			EndDrawing();
		}

		world.Stop();

		// Destroy every visualizer before the world leaves scope. Compound-shape
		// visualizers that do not own their body just drop their reference.
		ClearVisualizers(spawnedVisualizers);
		ClearVisualizers(sceneVisualizers);

		CloseAudioDevice();
		CloseWindow();

		return 0;
	}

	// Headless CI entry point: every suite runs in process order and the process
	// exits non-zero if any single suite reports a failure.
	private static int32 RunAllTests()
	{
		const int32 suiteCount = 17;
		int32 suiteFailures = 0;

		Console.WriteLine("=== test-all: geometry ===");
		if (ShapeGeometryTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: narrowphase ===");
		if (NarrowphaseTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: poly-chain ===");
		if (PolyChainTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: broadphase-sleep ===");
		if (BroadphaseSleepTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: sleep-pile ===");
		if (SleepPileTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: solver-stack ===");
		if (SolverStackTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: jobsystem ===");
		if (JobSystemTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: compound ===");
		if (CompoundTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: mt-parity ===");
		if (MTParityTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: determinism ===");
		if (DeterminismTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: joint-distance ===");
		if (JointDistanceTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: joint-revolute-mouse ===");
		if (JointRevoluteMouseTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: joint-springs ===");
		if (JointSpringTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: joint-prismatic-wheel ===");
		if (JointPrismaticWheelTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: joint-weld-friction-motor ===");
		if (JointWeldFrictionMotorTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: joint-pulley-gear ===");
		if (JointPulleyGearTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: joint-groove-ratchet-breakable ===");
		if (JointGrooveRatchetBreakableTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine(scope $"test-all: {suiteCount - suiteFailures}/{suiteCount} suites passed");
		return suiteFailures == 0 ? 0 : 1;
	}

	private static void HandleInput(PhysicsWorld world, List<Visualizer> spawnedVisualizers, DebugOverlay overlay, ref int32 spawnSequence, int32 screenHeight)
	{
		if (IsKeyPressed(.KEY_B))
			overlay.ToggleAabbs();
		if (IsKeyPressed(.KEY_C))
			overlay.ToggleContacts();
		if (IsKeyPressed(.KEY_H))
			overlay.ToggleHud();

		if (IsKeyPressed(.KEY_T))
		{
			world.SetWorkerCount(world.WorkerCount == 0 ? -1 : 0);
			Console.WriteLine(scope $"Example worker count -> {world.WorkerCount}");
		}

		nVector2 mouseWorld = MouseWorldPosition(screenHeight);

		if (IsKeyPressed(.KEY_ONE))
			spawnedVisualizers.Add(SpawnCircle(world, mouseWorld, screenHeight, spawnSequence++));
		if (IsKeyPressed(.KEY_TWO))
			spawnedVisualizers.Add(SpawnBox(world, mouseWorld, screenHeight, spawnSequence++));
		if (IsKeyPressed(.KEY_THREE))
			spawnedVisualizers.Add(SpawnCapsule(world, mouseWorld, screenHeight, spawnSequence++));
		if (IsKeyPressed(.KEY_FOUR))
			spawnedVisualizers.Add(SpawnPolygon(world, mouseWorld, screenHeight, spawnSequence++));

		if (IsMouseButtonPressed(.MOUSE_BUTTON_RIGHT))
			spawnedVisualizers.Add(SpawnRandom(world, mouseWorld, screenHeight, spawnSequence++));

		if (IsMouseButtonPressed(.MOUSE_BUTTON_LEFT))
			ApplyBlastImpulse(world, mouseWorld, 4.5f, 12.0f);

		if (IsKeyPressed(.KEY_X))
			ClearVisualizers(spawnedVisualizers);
	}

	private static nVector2 MouseWorldPosition(int32 screenHeight)
	{
		return .(
			(float)GetMouseX() / Visualizer.PixelsPerMeter,
			(float)(screenHeight - GetMouseY()) / Visualizer.PixelsPerMeter);
	}

	private static void ApplyBlastImpulse(PhysicsWorld world, nVector2 center, float radius, float strength)
	{
		int slotCount = world.GetBodySlotCount();
		for (int i = 0; i < slotCount; i++)
		{
			BodyId id = world.GetBodyIdAtSlot(i);
			if (!id.IsValid || world.IsStatic(id))
				continue;

			nVector2 position;
			if (!world.TryGetPosition(id, out position))
				continue;

			nVector2 delta = position - center;
			float distance = delta.Length;
			if (distance > radius)
				continue;

			nVector2 direction = distance > 0.001f ? delta / distance : .(0.0f, 1.0f);
			float falloff = 1.0f - distance / radius;
			nVector2 impulse = direction * (strength * falloff) + .(0.0f, strength * 0.4f * falloff);
			world.ApplyImpulse(id, impulse);
		}
	}

	private static Visualizer SpawnRandom(PhysicsWorld world, nVector2 position, int32 screenHeight, int32 sequence)
	{
		switch (sequence % 4)
		{
		case 0: return SpawnCircle(world, position, screenHeight, sequence);
		case 1: return SpawnBox(world, position, screenHeight, sequence);
		case 2: return SpawnCapsule(world, position, screenHeight, sequence);
		default: return SpawnPolygon(world, position, screenHeight, sequence);
		}
	}

	private static Visualizer SpawnCircle(PhysicsWorld world, nVector2 position, int32 screenHeight, int32 sequence)
	{
		float radius = 0.28f + 0.07f * (float)(sequence % 3);
		Rigidbody body = world.AddBody(position, mass: radius * 3.0f);
		body.SetCircleShape(radius, restitution: 0.6f, friction: 0.5f);
		return new Circle(world, body, radius, SpawnColor(sequence), screenHeight);
	}

	private static Visualizer SpawnBox(PhysicsWorld world, nVector2 position, int32 screenHeight, int32 sequence)
	{
		float width = 0.5f + 0.12f * (float)(sequence % 3);
		float height = 0.35f + 0.08f * (float)(sequence % 2);
		Rigidbody body = world.AddBody(position, mass: 1.0f);
		body.AddBoxShape(width, height, 0.5f, 0.5f);
		body.rotation = 0.2f * (float)(sequence % 5);
		return new Box(world, body, width * Visualizer.PixelsPerMeter, height * Visualizer.PixelsPerMeter, SpawnColor(sequence), screenHeight);
	}

	private static Visualizer SpawnCapsule(PhysicsWorld world, nVector2 position, int32 screenHeight, int32 sequence)
	{
		float halfLength = 0.35f + 0.05f * (float)(sequence % 3);
		float radius = 0.22f;
		Rigidbody body = world.AddBody(position, mass: 1.1f);
		body.AddCapsuleShape(halfLength, radius, 0.5f, 0.5f);
		body.rotation = 0.3f * (float)(sequence % 4);
		return new Capsule(world, body, halfLength, radius, SpawnColor(sequence), screenHeight);
	}

	private static Visualizer SpawnPolygon(PhysicsWorld world, nVector2 position, int32 screenHeight, int32 sequence)
	{
		nVector2[6] vertices = .(
			.(0.42f, 0.0f),
			.(0.21f, 0.36f),
			.(-0.21f, 0.36f),
			.(-0.42f, 0.0f),
			.(-0.21f, -0.36f),
			.(0.21f, -0.36f));

		Rigidbody body = world.AddBody(position, mass: 1.0f);
		body.AddPolygonShape(Span<nVector2>(&vertices[0], 6), 0.4f, 0.5f);
		body.rotation = 0.25f * (float)(sequence % 4);
		return new Polygon(world, body, Span<nVector2>(&vertices[0], 6), SpawnColor(sequence), screenHeight);
	}

	private static Color SpawnColor(int32 sequence)
	{
		switch (sequence % 6)
		{
		case 0: return ORANGE;
		case 1: return BLUE;
		case 2: return GREEN;
		case 3: return VIOLET;
		case 4: return GOLD;
		default: return MAROON;
		}
	}

	private static void ClearVisualizers(List<Visualizer> visualizers)
	{
		for (int i = 0; i < visualizers.Count; i++)
			delete visualizers[i];
		visualizers.Clear();
	}
}
