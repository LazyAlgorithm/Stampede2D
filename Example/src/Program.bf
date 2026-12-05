using System;
using System.Collections;
using System.Diagnostics;
using System.Threading;
using RaylibBeef;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Joints;
using Stampede2D.Ropes;
using static RaylibBeef.Raylib;

namespace Example;

class Program
{
	public static int Main(String[] args)
	{
		for (int32 argIndex = 0; argIndex < args.Count; argIndex++)
		{
			if (args[argIndex] == "--bench")
				return Benchmarks.Run();

			if (args[argIndex] == "--test-baseline")
				return BaselineTests.Run();

			if (args[argIndex] == "--test-extension-certification")
				return ExtensionCertificationTests.Run();

			if (args[argIndex] == "--test-fracture-token-exhaustion")
				return ExtensionCertificationTests.CheckTokenExhaustion();

			if (args[argIndex] == "--extensions-trace" && argIndex + 1 < args.Count)
			{
				let workers = args[argIndex + 1];
				if (workers == "0" || workers == "1" || workers == "4")
					return ExtensionCertificationTests.Trace(workers[0] - '0', argIndex + 2 >= args.Count || args[argIndex + 2] != "direct");
				return 1;
			}

			if (args[argIndex] == "--test-soft-constraints")
				return SoftConstraintTests.Run();

			if (args[argIndex] == "--test-fluid-neighbors")
				return FluidNeighborTests.Run();

			if (args[argIndex] == "--test-fluid-solver")
				return FluidSolverTests.Run();

			if (args[argIndex] == "--test-fluid-gate")
				return FluidGateTests.Run();

			if (args[argIndex] == "--fluid-sample")
				return FluidSample.Run();

			if (args[argIndex] == "--test-cloth")
				return ClothTests.Run();

			if (args[argIndex] == "--sample-cloth")
				return ClothTests.Sample();

			if (args[argIndex] == "--test-soft-lifecycle")
				return SoftLifecycleTests.Run();

			if (args[argIndex] == "--sample-soft-body")
				return SoftBodySample.Run();

			if (args[argIndex] == "--test-soft-coupling")
				return SoftCouplingTests.Run();

			if (args[argIndex] == "--test-particle-storage")
				return ParticleStorageTests.Run();

			if (args[argIndex] == "--test-showcase")
				return ShowcaseTests.Run();

			if (args[argIndex] == "--test-readme-snippets")
				return ReadmeSnippets.Run();

			if (args[argIndex] == "--test-collider-frame")
				return ColliderFrameTests.Run();

			if (args[argIndex] == "--test-compound")
				return CompoundTests.Run();

			if (args[argIndex] == "--test-platform-snap")
				return PlatformSnapTests.Run();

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

			if (args[argIndex] == "--test-diagnostics")
				return DiagnosticsTests.Run();

			if (args[argIndex] == "--test-debug-lines")
				return DebugLineTests.Run();

			if (args[argIndex] == "--test-hosting")
				return HostingTests.Run();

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

			if (args[argIndex] == "--test-joint-stress")
				return JointStressTests.Run();

			if (args[argIndex] == "--test-rope")
				return RopeTests.Run();

			if (args[argIndex] == "--golden-hash")
			{
				bool check = args.Contains("--check");
				StringView path = "Example/golden/linux-x64.txt";
				for (int32 i = 0; i < args.Count - 1; i++)
				{
					if (args[i] == "--check")
						path = args[i + 1];
				}
				return DeterminismTests.GoldenHash(check, path);
			}

			if (args[argIndex] == "--test-broadphase-tree")
				return BroadphaseTreeTests.Run();

			if (args[argIndex] == "--test-motion")
				return MotionTests.Run();

			if (args[argIndex] == "--test-sleep-policy")
				return SleepPolicyTests.Run();

			if (args[argIndex] == "--test-refresh-contacts")
				return RefreshContactsTests.Run();

			if (args[argIndex] == "--test-pair-events")
				return PairEventTests.Run();
			if (args[argIndex] == "--test-contact-data")
				return ContactDataTests.Run();

			if (args[argIndex] == "--test-contact-modification")
				return ContactModificationTests.Run();

			if (args[argIndex] == "--test-joint-contract")
				return JointContractTests.Run();

			if (args[argIndex] == "--test-character")
				return CharacterTests.Run();

			if (args[argIndex] == "--test-portability")
				return PortabilityTests.Run();

			if (args[argIndex] == "--test-rollback")
				return RollbackTests.Run();

			if (args[argIndex] == "--test-tallow-contract")
				return TallowConformanceTests.Run();
			if (args[argIndex] == "--test-provider-state")
				return ProviderStateTests.Run();

			if (args[argIndex] == "--test-interpolation")
				return InterpolationTests.Run();

			if (args[argIndex] == "--test-effectors")
				return EffectorTests.Run();

			if (args[argIndex] == "--test-joint-live")
				return JointLiveTests.Run();

			if (args[argIndex] == "--test-solver-quality")
				return SolverQualityTests.Run();

			if (args[argIndex] == "--test-solver-fixtures")
				return SolverFixtureTests.Run();

			if (args[argIndex] == "--test-ccd")
				return ContinuousTests.Run();

			if (args[argIndex] == "--test-shape-query")
				return ShapeQueryTests.Run();

			if (args[argIndex] == "--test-raycast")
				return RaycastTests.Run();
			if (args[argIndex] == "--test-body-status")
				return BodyStatusTests.Run();

			if (args[argIndex] == "--test-com")
				return CenterOfMassTests.Run();

			if (args[argIndex] == "--test-mass-properties")
				return MassPropertiesTests.Run();

			if (args[argIndex] == "--test-snapshot-fuzz")
				return SnapshotFuzzTests.Run();

			if (args[argIndex] == "--test-config-fingerprint")
				return ConfigFingerprintTests.Run();

			if (args[argIndex] == "--test-capabilities")
				return CapabilityTests.Run();

			if (args[argIndex] == "--test-debug-replay")
				return DebugReplayTests.Run();

			if (args[argIndex] == "--write-debug-capture" || args[argIndex] == "--replay-capture")
			{
				if (argIndex + 1 >= args.Count)
				{
					Console.WriteLine("A capture file path is required.");
					return 1;
				}
				return args[argIndex] == "--write-debug-capture"
					? DebugReplayTests.WriteFixture(args[argIndex + 1])
					: DebugReplayTests.Reproduce(args[argIndex + 1]);
			}

			if (args[argIndex] == "--test-checkpoint")
				return CheckpointTests.Run();

			if (args[argIndex] == "--test-geometry-fuzz")
				return GeometryFuzzTests.Run();

			if (args[argIndex] == "--test-polygon-large")
				return PolygonLargeTests.Run();

			if (args[argIndex] == "--test-fracture-dynamics")
				return FractureDynamicsTests.Run();
			if (args[argIndex] == "--test-fracture-geometry")
				return FractureGeometryTests.Run();

			if (args[argIndex] == "--test-material-controls")
				return MaterialControlTests.Run();

			if (args[argIndex] == "--test-world-extent")
				return WorldExtentTests.Run();

			if (args[argIndex] == "--test-density")
				return DensityTests.Run();

			if (args[argIndex] == "--test-world-settings")
				return WorldSettingsTests.Run();
		}

		// `--scene N` opens the demo on that scene (0 = sandbox, as F1).
		int first = 0;
		for (int i < args.Count - 1)
			if (args[i] == "--scene" && int.Parse(args[i + 1]) case .Ok(let value))
				first = Math.Clamp(value, 0, SceneCount - 1);
		RunShowcase(first);
		return 0;
	}

	public const int SceneCount = 16;

	public static ShowcaseScene CreateScene(int index)
	{
		switch (index)
		{
		case 1: return new PlatformScene();
		case 2: return new OneWayScene();
		case 3: return new CharacterScene();
		case 4: return new FluidWindScene();
		case 5: return new QueryScene();
		case 6: return new TileScene();
		case 7: return new BulletScene();
		case 8: return new MaterialScene();
		case 9: return new RollbackScene();
		case 10: return new DebugLineScene();
		case 11: return new SoftBodyScene();
		case 12: return new ClothScene();
		case 13: return new ParticleFluidScene();
		case 14: return new FractureScene();
		case 15: return new ClothDrapeScene();
		default: return new SandboxScene();
		}
	}

	private static void RunShowcase(int firstScene)
	{
		const int32 screenHeight = ShowcaseScene.ScreenHeight;

		SetConfigFlags(.FLAG_MSAA_4X_HINT);
		InitWindow(ShowcaseScene.ScreenWidth, screenHeight, scope $"Raylib Beef {RAYLIB_VERSION_MAJOR}.{RAYLIB_VERSION_MINOR}.{RAYLIB_VERSION_PATCH}");
		InitAudioDevice();

		int sceneIndex = firstScene;
		ShowcaseScene scene = CreateScene(sceneIndex);
		FixedStepAccumulator clock = .();
		Stopwatch frameTimer = scope .(true);

		while (!WindowShouldClose())
		{
			int next = sceneIndex;
			bool reload = IsKeyPressed(.KEY_BACKSPACE);
			if (IsKeyPressed(.KEY_TAB) || IsKeyPressed(.KEY_PAGE_DOWN))
				next = (sceneIndex + 1) % SceneCount;
			if (IsKeyPressed(.KEY_PAGE_UP))
				next = (sceneIndex + SceneCount - 1) % SceneCount;
			for (int i <= (int)KeyboardKey.KEY_F12 - (int)KeyboardKey.KEY_F1)
				if (IsKeyPressed((.)((int)KeyboardKey.KEY_F1 + i)))
					next = i;
			if (next != sceneIndex || reload)
			{
				sceneIndex = next;
				delete scene;
				scene = CreateScene(sceneIndex);
				clock.Reset();
			}

			scene.mouse = scene.ToWorld(GetMouseX(), GetMouseY());
			scene.move = (IsKeyDown(.KEY_D) || IsKeyDown(.KEY_RIGHT) ? 1.0f : 0.0f)
				- (IsKeyDown(.KEY_A) || IsKeyDown(.KEY_LEFT) ? 1.0f : 0.0f);
			scene.rewind = IsKeyDown(.KEY_R);
			for (int32 key = GetKeyPressed(); key != 0; key = GetKeyPressed())
				if (key < 128)
					scene.Press((char8)key);
			scene.Interact();

			for (int32 i < clock.Advance(GetFrameTime()))
				scene.Tick();

			BeginDrawing();
			ClearBackground(RAYWHITE);
			scene.Draw(clock.Alpha);

			// The sandbox draws its own HUD.
			if (sceneIndex != 0)
			{
				String status = scope .();
				scene.Status(status);
				DrawText(scope $"{scene.Name}", 16, 12, 24, BLACK);
				DrawText(scope $"{scene.Help}", 16, 42, 18, DARKGRAY);
				DrawText(scope $"{status}", 16, 66, 18, MAROON);
			}
			DrawText(scope $"Scene {sceneIndex}   [Tab / PgDn] next   [PgUp] previous   [F1-F12] jump   [Backspace] reset",
				16, screenHeight - 24, 18, GRAY);
			EndDrawing();

			// Not SetTargetFPS: raylib busy-waits part of every frame, which alone
			// costs about 5% of a core.
			Thread.Sleep((int32)Math.Max(16 - frameTimer.ElapsedMilliseconds, 1));
			frameTimer.Restart();
		}

		delete scene;
		CloseAudioDevice();
		CloseWindow();
	}

	// The original free-play scene: every shape and joint type, spawning and dragging.
	private class SandboxScene : ShowcaseScene
	{
		private const float pixelsPerMeter = Visualizer.PixelsPerMeter;
		private const int32 screenHeight = ShowcaseScene.ScreenHeight;

		private List<Visualizer> sceneVisualizers = new .() ~ delete _;
		private List<Visualizer> spawnedVisualizers = new .() ~ delete _;
		private DebugOverlay overlay = new .(ShowcaseScene.ScreenWidth, screenHeight) ~ delete _;
		private JointVisualizer jointVisualizer ~ delete _;
		private JointId dragJoint = JointId.Invalid;
		private int32 spawnSequence = 0;

		public this()
		{
			world.SetWorldBounds(ShowcaseScene.ScreenWidth / pixelsPerMeter, screenHeight / pixelsPerMeter);
			jointVisualizer = new .(world, screenHeight);

			// Chain terrain: one static chain body with several shallow slopes. The
			// ghost-vertex narrowphase keeps bodies from snagging on the seams.
			List<Vector2D> terrainVertices = scope .();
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
			Vector2D[6] hexagon = .(
				.(0.45f, 0.0f),
				.(0.225f, 0.39f),
				.(-0.225f, 0.39f),
				.(-0.45f, 0.0f),
				.(-0.225f, -0.39f),
				.(0.225f, -0.39f));
			Rigidbody polygonBody = world.AddBody(.(18.0f, 13.5f), mass: 1.0f);
			polygonBody.AddPolygonShape(Span<Vector2D>(&hexagon[0], 6), 0.35f, 0.5f);
			polygonBody.rotation = 0.2f;
			sceneVisualizers.Add(new Polygon(world, polygonBody, Span<Vector2D>(&hexagon[0], 6), VIOLET, screenHeight));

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

			BuildJointShowcase(world, sceneVisualizers, screenHeight);
		}

		// Visualizers destroy their bodies, so they go before the world does.
		public ~this()
		{
			ClearVisualizers(spawnedVisualizers);
			ClearVisualizers(sceneVisualizers);
		}

		public override StringView Name => "Sandbox";
		public override StringView Help => "";

		public override void Interact()
		{
			HandleInput(world, spawnedVisualizers, overlay, jointVisualizer, ref dragJoint, ref spawnSequence, screenHeight);
		}

		public override void Draw(float alpha)
		{
			for (Visualizer visualizer in sceneVisualizers)
				visualizer.Draw(alpha);
			for (Visualizer visualizer in spawnedVisualizers)
				visualizer.Draw(alpha);

			jointVisualizer.Draw(alpha);
			overlay.Draw(world, alpha);
		}
	}

	// Headless CI entry point: every suite runs in process order and the process
	// exits non-zero if any single suite reports a failure.
	private static int32 RunAllTests()
	{
		const int32 suiteCount = 71;
		int32 suiteFailures = 0;

		Console.WriteLine("=== test-all: portability ===");
		if (PortabilityTests.Run() != 0)
			suiteFailures++;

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

		Console.WriteLine("=== test-all: collider-frame ===");
		if (ColliderFrameTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: platform-snap ===");
		if (PlatformSnapTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: compound ===");
		if (CompoundTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: debug-lines ===");
		if (DebugLineTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: diagnostics ===");
		if (DiagnosticsTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: hosting ===");
		if (HostingTests.Run() != 0)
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

		Console.WriteLine("=== test-all: ccd ===");
		if (ContinuousTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: joint-stress ===");
		if (JointStressTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: rope ===");
		if (RopeTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: density ===");
		if (DensityTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: world-settings ===");
		if (WorldSettingsTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: world-extent ===");
		if (WorldExtentTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: broadphase-tree ===");
		if (BroadphaseTreeTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: motion ===");
		if (MotionTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: com ===");
		if (CenterOfMassTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: mass-properties ===");
		if (MassPropertiesTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: sleep-policy ===");
		if (SleepPolicyTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: body-status ===");
		if (BodyStatusTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: material-controls ===");
		if (MaterialControlTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: polygon-large ===");
		if (PolygonLargeTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: fracture-geometry ===");
		if (FractureGeometryTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: fracture-dynamics ===");
		if (FractureDynamicsTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: extension-certification ===");
		if (ExtensionCertificationTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: geometry-fuzz ===");
		if (GeometryFuzzTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: snapshot-fuzz ===");
		if (SnapshotFuzzTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: config-fingerprint ===");
		if (ConfigFingerprintTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: checkpoint ===");
		if (CheckpointTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: capabilities ===");
		if (CapabilityTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: raycast ===");
		if (RaycastTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: shape-query ===");
		if (ShapeQueryTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: refresh-contacts ===");
		if (RefreshContactsTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: contact-data ===");
		if (ContactDataTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: pair-events ===");
		if (PairEventTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: contact-modification ===");
		if (ContactModificationTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: joint-contract ===");
		if (JointContractTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: joint-live ===");
		if (JointLiveTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: character ===");
		if (CharacterTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: provider-state ===");
		if (ProviderStateTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: tallow-contract ===");
		if (TallowConformanceTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: rollback ===");
		if (RollbackTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: interpolation ===");
		if (InterpolationTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: effectors ===");
		if (EffectorTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: solver-quality ===");
		if (SolverQualityTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: showcase ===");
		if (ShowcaseTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: readme-snippets ===");
		if (ReadmeSnippets.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: debug-replay ===");
		if (DebugReplayTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: particle-storage ===");
		if (ParticleStorageTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: soft-constraints ===");
		if (SoftConstraintTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: soft-coupling ===");
		if (SoftCouplingTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: soft-lifecycle ===");
		if (SoftLifecycleTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: cloth ===");
		if (ClothTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: fluid-neighbors ===");
		if (FluidNeighborTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: fluid-solver ===");
		if (FluidSolverTests.Run() != 0)
			suiteFailures++;

		Console.WriteLine("=== test-all: fluid-gate ===");
		if (FluidGateTests.Run() != 0)
			suiteFailures++;
		Console.WriteLine("=== test-all: fluid-sample ===");
		if (FluidSample.Run() != 0)
			suiteFailures++;

		Console.WriteLine(scope $"test-all: {suiteCount - suiteFailures}/{suiteCount} suites passed");
		return suiteFailures == 0 ? 0 : 1;
	}

	private static void HandleInput(PhysicsWorld world, List<Visualizer> spawnedVisualizers, DebugOverlay overlay,
		JointVisualizer jointVisualizer, ref JointId dragJoint, ref int32 spawnSequence, int32 screenHeight)
	{
		if (IsKeyPressed(.KEY_B))
			overlay.ToggleAabbs();
		if (IsKeyPressed(.KEY_C))
			overlay.ToggleContacts();
		if (IsKeyPressed(.KEY_H))
			overlay.ToggleHud();
		if (IsKeyPressed(.KEY_J))
			jointVisualizer.Toggle();

		if (IsKeyPressed(.KEY_T))
		{
			world.SetWorkerCount(world.WorkerCount == 0 ? -1 : 0);
			Console.WriteLine(scope $"Example worker count -> {world.WorkerCount}");
		}

		Vector2D mouseWorld = MouseWorldPosition(screenHeight);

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

		// Left mouse drags a dynamic body with a mouse joint; clicking empty
		// space keeps the old radial impulse blast control.
		if (IsMouseButtonPressed(.MOUSE_BUTTON_LEFT))
		{
			BodyId grabbed = FindBodyAt(world, mouseWorld);
			if (grabbed.IsValid)
				dragJoint = world.AddMouseJoint(grabbed, mouseWorld);
			else
				ApplyBlastImpulse(world, mouseWorld, 4.5f, 12.0f);
		}

		if (dragJoint.IsValid && IsMouseButtonDown(.MOUSE_BUTTON_LEFT))
			world.SetJointTarget(dragJoint, mouseWorld);

		if (dragJoint.IsValid && IsMouseButtonReleased(.MOUSE_BUTTON_LEFT))
		{
			world.DestroyJoint(dragJoint);
			dragJoint = .Invalid;
		}

		if (IsKeyPressed(.KEY_X))
			ClearVisualizers(spawnedVisualizers);
	}

	private static BodyId FindBodyAt(PhysicsWorld world, Vector2D point)
	{
		BodyId best = BodyId.Invalid;
		float bestDistance = float.MaxValue;
		int slotCount = world.GetBodySlotCount();
		for (int slot = 0; slot < slotCount; slot++)
		{
			BodyId id = world.GetBodyIdAtSlot(slot);
			if (!id.IsValid || world.IsStatic(id))
				continue;

			AABB aabb;
			if (!world.TryGetBodyAABB(id, out aabb) || !aabb.IsValid || !aabb.Contains(point))
				continue;

			Vector2D position;
			if (!world.TryGetPosition(id, out position))
				continue;

			float distance = (position - point).LengthSquared;
			if (distance < bestDistance)
			{
				bestDistance = distance;
				best = id;
			}
		}
		return best;
	}

	// One compact island per joint type. Every demo is anchored to static posts
	// or to the world so it keeps running inside the fixed showcase view.
	private static void BuildJointShowcase(PhysicsWorld world, List<Visualizer> visualizers, int32 screenHeight)
	{
		BuildRevoluteBridge(world, visualizers, screenHeight);
		BuildRopeBridge(world, visualizers, screenHeight);
		BuildMotorCar(world, visualizers, screenHeight);
		BuildRagdoll(world, visualizers, screenHeight);
		BuildPulleyCrane(world, visualizers, screenHeight);
		BuildGearPair(world, visualizers, screenHeight);
		BuildSpringOscillator(world, visualizers, screenHeight);
		BuildGrooveSlider(world, visualizers, screenHeight);
		BuildBreakableJoint(world, visualizers, screenHeight);
		BuildRopeDemo(world, visualizers, screenHeight);
	}

	// Five hinged planks suspended between two posts: a revolute chain that sags
	// under gravity while every plank stays pinned to its neighbours.
	private static void BuildRevoluteBridge(PhysicsWorld world, List<Visualizer> visualizers, int32 screenHeight)
	{
		const float pixelsPerMeter = Visualizer.PixelsPerMeter;

		Rigidbody postA = world.AddBody(.(0.9f, 4.8f), 1.0f, true);
		postA.AddBoxShape(0.2f, 0.5f, 0.0f, 0.7f);
		visualizers.Add(new Box(world, postA, 0.2f * pixelsPerMeter, 0.5f * pixelsPerMeter, DARKGRAY, screenHeight));

		Rigidbody postB = world.AddBody(.(4.9f, 4.8f), 1.0f, true);
		postB.AddBoxShape(0.2f, 0.5f, 0.0f, 0.7f);
		visualizers.Add(new Box(world, postB, 0.2f * pixelsPerMeter, 0.5f * pixelsPerMeter, DARKGRAY, screenHeight));

		Rigidbody previous = postA;
		float previousAnchorX = 0.9f;
		for (int plankIndex = 0; plankIndex < 5; plankIndex++)
		{
			float x = 1.3f + 0.8f * (float)plankIndex;
			Rigidbody plank = world.AddBody(.(x, 4.8f), 0.8f);
			plank.AddBoxShape(0.76f, 0.14f, 0.1f, 0.6f);
			visualizers.Add(new Box(world, plank, 0.76f * pixelsPerMeter, 0.14f * pixelsPerMeter, BLUE, screenHeight));

			world.AddRevoluteJoint(previous.id, plank.id, .(previousAnchorX, 4.8f));
			previous = plank;
			previousAnchorX = x + 0.4f;
		}

		world.AddRevoluteJoint(previous.id, postB.id, .(4.9f, 4.8f));
	}

	// Five planks tied end to end by rigid distance joints (the "rope") between
	// two static posts; the chain sags into a catenary but cannot stretch.
	private static void BuildRopeBridge(PhysicsWorld world, List<Visualizer> visualizers, int32 screenHeight)
	{
		const float pixelsPerMeter = Visualizer.PixelsPerMeter;

		Rigidbody postA = world.AddBody(.(5.9f, 5.4f), 1.0f, true);
		postA.AddBoxShape(0.18f, 0.45f, 0.0f, 0.7f);
		visualizers.Add(new Box(world, postA, 0.18f * pixelsPerMeter, 0.45f * pixelsPerMeter, DARKGRAY, screenHeight));

		Rigidbody postB = world.AddBody(.(9.2f, 5.4f), 1.0f, true);
		postB.AddBoxShape(0.18f, 0.45f, 0.0f, 0.7f);
		visualizers.Add(new Box(world, postB, 0.18f * pixelsPerMeter, 0.45f * pixelsPerMeter, DARKGRAY, screenHeight));

		Rigidbody previous = postA;
		for (int plankIndex = 0; plankIndex < 5; plankIndex++)
		{
			float x = 6.35f + 0.6f * (float)plankIndex;
			Rigidbody plank = world.AddBody(.(x, 5.4f), 0.6f);
			plank.AddBoxShape(0.56f, 0.12f, 0.1f, 0.6f);
			visualizers.Add(new Box(world, plank, 0.56f * pixelsPerMeter, 0.12f * pixelsPerMeter, PINK, screenHeight));

			float restLength = plankIndex == 0 ? 0.45f : 0.6f;
			DistanceJointDef link = DistanceJointDef.Hard(previous.id, plank.id, .Zero, .Zero, restLength);
			world.AddDistanceJoint(link);
			previous = plank;
		}

		DistanceJointDef endLink = DistanceJointDef.Hard(previous.id, postB.id, .Zero, .Zero, 0.45f);
		world.AddDistanceJoint(endLink);
	}

	// A suspending chassis on two wheel joints with motors: the car settles on the
	// chain terrain, tilts to follow the slope and drives to the right. The chassis
	// is free to rotate so each wheel can reach its own ground through the
	// suspension instead of the body staying flat.
	private static void BuildMotorCar(PhysicsWorld world, List<Visualizer> visualizers, int32 screenHeight)
	{
		const float pixelsPerMeter = Visualizer.PixelsPerMeter;

		Rigidbody chassis = world.AddBody(.(17.0f, 3.6f), 3.0f);
		chassis.AddBoxShape(1.8f, 0.42f, 0.15f, 0.6f);
		visualizers.Add(new Box(world, chassis, 1.8f * pixelsPerMeter, 0.42f * pixelsPerMeter, RED, screenHeight));

		float[2] wheelOffsets = .(-0.65f, 0.65f);
		for (int wheelIndex = 0; wheelIndex < 2; wheelIndex++)
		{
			Vector2D wheelPosition = .(17.0f + wheelOffsets[wheelIndex], 3.2f);
			Rigidbody wheel = world.AddBody(wheelPosition, 0.7f);
			wheel.SetCircleShape(0.34f, 0.05f, 0.95f);
			visualizers.Add(new Circle(world, wheel, 0.34f, DARKGRAY, screenHeight));

			JointId wheelJoint = world.AddWheelJoint(chassis.id, wheel.id, wheelPosition, .(0.0f, 1.0f));
			world.SetJointSuspension(wheelJoint, 5.0f, 0.7f);
			world.SetJointMotor(wheelJoint, true, -5.5f, 45.0f);
		}
	}

	// A torso pinned to the world with two limited shoulders and two limited hips,
	// so the ragdoll swings like a puppet instead of collapsing on the floor.
	private static void BuildRagdoll(PhysicsWorld world, List<Visualizer> visualizers, int32 screenHeight)
	{
		const float pixelsPerMeter = Visualizer.PixelsPerMeter;

		Rigidbody torso = world.AddBody(.(23.2f, 13.7f), 2.0f);
		torso.AddBoxShape(0.8f, 1.2f, 0.1f, 0.6f);
		visualizers.Add(new Box(world, torso, 0.8f * pixelsPerMeter, 1.2f * pixelsPerMeter, BEIGE, screenHeight));

		world.AddRevoluteJoint(torso.id, .(23.2f, 14.3f));

		float[2] sides = .(-1.0f, 1.0f);
		for (int sideIndex = 0; sideIndex < 2; sideIndex++)
		{
			float side = sides[sideIndex];

			Rigidbody arm = world.AddBody(.(23.2f + side * 0.45f, 13.25f), 0.6f);
			arm.AddBoxShape(0.16f, 0.7f, 0.1f, 0.6f);
			visualizers.Add(new Box(world, arm, 0.16f * pixelsPerMeter, 0.7f * pixelsPerMeter, MAROON, screenHeight));
			JointId shoulder = world.AddRevoluteJoint(torso.id, arm.id, .(23.2f + side * 0.4f, 13.6f));
			world.SetJointLimits(shoulder, true, -0.9f, 0.9f);

			Vector2D hipPosition = .(23.2f + side * 0.15f, 12.65f);
			Rigidbody leg = world.AddBody(hipPosition, 0.8f);
			leg.AddBoxShape(0.18f, 0.9f, 0.1f, 0.6f);
			visualizers.Add(new Box(world, leg, 0.18f * pixelsPerMeter, 0.9f * pixelsPerMeter, MAROON, screenHeight));
			JointId hip = world.AddRevoluteJoint(torso.id, leg.id, .(23.2f + side * 0.15f, 13.1f));
			world.SetJointLimits(hip, true, -0.7f, 0.7f);
		}
	}

	// Counterweight-driven block and tackle. The ratio-2 pulley is statically
	// balanced (2 * 2.5 kg counterweight = 5 kg load), so it simply hangs; an
	// initial downward nudge on the counterweight hauls the load up, and linear
	// damping brings the pair to rest before either rope reaches its ground
	// anchor (a passed anchor would flip the rope direction and destabilize it).
	private static void BuildPulleyCrane(PhysicsWorld world, List<Visualizer> visualizers, int32 screenHeight)
	{
		const float pixelsPerMeter = Visualizer.PixelsPerMeter;

		Rigidbody counterweight = world.AddBody(.(27.0f, 12.3f), 2.5f);
		counterweight.AddBoxShape(0.45f, 0.45f, 0.1f, 0.6f);
		counterweight.linearDamping = 0.5f;
		counterweight.velocity = .(0.0f, -0.8f);
		visualizers.Add(new Box(world, counterweight, 0.45f * pixelsPerMeter, 0.45f * pixelsPerMeter, GOLD, screenHeight));

		Rigidbody load = world.AddBody(.(29.2f, 11.5f), 5.0f);
		load.AddBoxShape(0.8f, 0.8f, 0.1f, 0.6f);
		load.linearDamping = 0.5f;
		visualizers.Add(new Box(world, load, 0.8f * pixelsPerMeter, 0.8f * pixelsPerMeter, PURPLE, screenHeight));

		world.AddPulleyJoint(counterweight.id, load.id,
			.(27.0f, 14.8f), .(29.2f, 14.8f),
			.(27.0f, 12.3f), .(29.2f, 11.5f), 2.0f);
	}

	// Two world-pinned discs coupled by a gear joint (ratio 2) and driven by a
	// simple motor on the left disc; the right disc turns at half speed backwards.
	private static void BuildGearPair(PhysicsWorld world, List<Visualizer> visualizers, int32 screenHeight)
	{
		Rigidbody gearA = world.AddBody(.(25.6f, 4.2f), 1.0f, false, 0.0f);
		gearA.SetCircleShape(0.45f, 0.2f, 0.6f);
		visualizers.Add(new Circle(world, gearA, 0.45f, BLUE, screenHeight));

		Rigidbody gearB = world.AddBody(.(27.3f, 4.2f), 1.0f, false, 0.0f);
		gearB.SetCircleShape(0.45f, 0.2f, 0.6f);
		visualizers.Add(new Circle(world, gearB, 0.45f, VIOLET, screenHeight));

		JointId pinA = world.AddRevoluteJoint(gearA.id, .(25.6f, 4.2f));
		JointId pinB = world.AddRevoluteJoint(gearB.id, .(27.3f, 4.2f));
		world.AddGearJoint(pinA, pinB, 2.0f);
		world.AddSimpleMotor(gearA.id, 2.0f, 30.0f);
	}

	// A body hanging from a fixed world anchor on a soft spring, launched sideways
	// so it visibly oscillates in both axes.
	private static void BuildSpringOscillator(PhysicsWorld world, List<Visualizer> visualizers, int32 screenHeight)
	{
		Rigidbody oscillator = world.AddBody(.(24.5f, 6.0f), 1.0f);
		oscillator.SetCircleShape(0.28f, 0.3f, 0.5f);
		oscillator.velocity = .(1.2f, 0.0f);
		visualizers.Add(new Circle(world, oscillator, 0.28f, GREEN, screenHeight));

		world.AddSpringJoint(oscillator.id, .(24.5f, 8.4f), 1.6f, 1.4f, 0.15f);
	}

	// A knob constrained to a static rail: it slides freely along the groove and
	// stops hard at both endpoints.
	private static void BuildGrooveSlider(PhysicsWorld world, List<Visualizer> visualizers, int32 screenHeight)
	{
		const float pixelsPerMeter = Visualizer.PixelsPerMeter;

		Rigidbody rail = world.AddBody(.(26.0f, 2.2f), 1.0f, true);
		rail.AddBoxShape(3.2f, 0.1f, 0.0f, 0.7f);
		visualizers.Add(new Box(world, rail, 3.2f * pixelsPerMeter, 0.1f * pixelsPerMeter, DARKGRAY, screenHeight));

		Rigidbody knob = world.AddBody(.(25.0f, 2.2f), 1.0f);
		knob.SetCircleShape(0.22f, 0.2f, 0.5f);
		knob.velocity = .(2.2f, 0.0f);
		visualizers.Add(new Circle(world, knob, 0.22f, ORANGE, screenHeight));

		world.AddGrooveJoint(rail.id, knob.id, .(24.5f, 2.2f), .(27.5f, 2.2f), .(25.0f, 2.2f));
	}

	// A real rope: capsule links pinned end-to-end by revolute joints, hanging from
	// a fixed world anchor and swinging after a sideways kick. Each link collides
	// with the world but not with the other links.
	private static void BuildRopeDemo(PhysicsWorld world, List<Visualizer> visualizers, int32 screenHeight)
	{
		const int linkCount = 12;
		const float radius = 0.08f;
		const float totalLength = 6.0f;

		List<Rigidbody> links = scope .();
		List<JointId> joints = scope .();
		Rope.Build(world, .(11.0f, 16.4f), .(11.0f, 10.4f), linkCount, radius, 0.18f, links, joints);

		float halfLength = totalLength / (float)linkCount * 0.5f;
		for (int i = 0; i < links.Count; i++)
			visualizers.Add(new Capsule(world, links[i], halfLength, radius, BROWN, screenHeight));

		if (links.Count > 0)
			links[links.Count - 1].velocity = .(3.5f, 0.0f);
	}

	// A heavy weight hanging from a static post on a hard, breakable distance
	// joint. It holds under gravity but snaps when blasted or hit; the flash is
	// drawn by JointVisualizer and the break count climbs in the HUD.
	private static void BuildBreakableJoint(PhysicsWorld world, List<Visualizer> visualizers, int32 screenHeight)
	{
		const float pixelsPerMeter = Visualizer.PixelsPerMeter;

		Rigidbody anchorPost = world.AddBody(.(29.3f, 16.6f), 1.0f, true);
		anchorPost.AddBoxShape(0.16f, 0.16f, 0.0f, 0.6f);
		visualizers.Add(new Box(world, anchorPost, 0.16f * pixelsPerMeter, 0.16f * pixelsPerMeter, DARKGRAY, screenHeight));

		Rigidbody weight = world.AddBody(.(29.3f, 15.0f), 2.0f);
		weight.AddBoxShape(0.5f, 0.5f, 0.1f, 0.6f);
		visualizers.Add(new Box(world, weight, 0.5f * pixelsPerMeter, 0.5f * pixelsPerMeter, MAROON, screenHeight));

		DistanceJointDef breakable = DistanceJointDef.Hard(anchorPost.id, weight.id, .Zero, .Zero, 1.6f);
		breakable.breakable = true;
		breakable.breakForce = 60.0f;
		breakable.breakTorque = float.MaxValue;
		world.AddDistanceJoint(breakable);
	}

	private static Vector2D MouseWorldPosition(int32 screenHeight)
	{
		return .(
			(float)GetMouseX() / Visualizer.PixelsPerMeter,
			(float)(screenHeight - GetMouseY()) / Visualizer.PixelsPerMeter);
	}

	private static void ApplyBlastImpulse(PhysicsWorld world, Vector2D center, float radius, float strength)
	{
		int slotCount = world.GetBodySlotCount();
		for (int i = 0; i < slotCount; i++)
		{
			BodyId id = world.GetBodyIdAtSlot(i);
			if (!id.IsValid || world.IsStatic(id))
				continue;

			Vector2D position;
			if (!world.TryGetPosition(id, out position))
				continue;

			Vector2D delta = position - center;
			float distance = delta.Length;
			if (distance > radius)
				continue;

			Vector2D direction = distance > 0.001f ? delta / distance : .(0.0f, 1.0f);
			float falloff = 1.0f - distance / radius;
			Vector2D impulse = direction * (strength * falloff) + .(0.0f, strength * 0.4f * falloff);
			world.ApplyImpulse(id, impulse);
		}
	}

	private static Visualizer SpawnRandom(PhysicsWorld world, Vector2D position, int32 screenHeight, int32 sequence)
	{
		switch (sequence % 4)
		{
		case 0: return SpawnCircle(world, position, screenHeight, sequence);
		case 1: return SpawnBox(world, position, screenHeight, sequence);
		case 2: return SpawnCapsule(world, position, screenHeight, sequence);
		default: return SpawnPolygon(world, position, screenHeight, sequence);
		}
	}

	private static Visualizer SpawnCircle(PhysicsWorld world, Vector2D position, int32 screenHeight, int32 sequence)
	{
		float radius = 0.28f + 0.07f * (float)(sequence % 3);
		Rigidbody body = world.AddBody(position, mass: radius * 3.0f);
		body.SetCircleShape(radius, restitution: 0.6f, friction: 0.5f);
		return new Circle(world, body, radius, SpawnColor(sequence), screenHeight);
	}

	private static Visualizer SpawnBox(PhysicsWorld world, Vector2D position, int32 screenHeight, int32 sequence)
	{
		float width = 0.5f + 0.12f * (float)(sequence % 3);
		float height = 0.35f + 0.08f * (float)(sequence % 2);
		Rigidbody body = world.AddBody(position, mass: 1.0f);
		body.AddBoxShape(width, height, 0.5f, 0.5f);
		body.rotation = 0.2f * (float)(sequence % 5);
		return new Box(world, body, width * Visualizer.PixelsPerMeter, height * Visualizer.PixelsPerMeter, SpawnColor(sequence), screenHeight);
	}

	private static Visualizer SpawnCapsule(PhysicsWorld world, Vector2D position, int32 screenHeight, int32 sequence)
	{
		float halfLength = 0.35f + 0.05f * (float)(sequence % 3);
		float radius = 0.22f;
		Rigidbody body = world.AddBody(position, mass: 1.1f);
		body.AddCapsuleShape(halfLength, radius, 0.5f, 0.5f);
		body.rotation = 0.3f * (float)(sequence % 4);
		return new Capsule(world, body, halfLength, radius, SpawnColor(sequence), screenHeight);
	}

	private static Visualizer SpawnPolygon(PhysicsWorld world, Vector2D position, int32 screenHeight, int32 sequence)
	{
		Vector2D[6] vertices = .(
			.(0.42f, 0.0f),
			.(0.21f, 0.36f),
			.(-0.21f, 0.36f),
			.(-0.42f, 0.0f),
			.(-0.21f, -0.36f),
			.(0.21f, -0.36f));

		Rigidbody body = world.AddBody(position, mass: 1.0f);
		body.AddPolygonShape(Span<Vector2D>(&vertices[0], 6), 0.4f, 0.5f);
		body.rotation = 0.25f * (float)(sequence % 4);
		return new Polygon(world, body, Span<Vector2D>(&vertices[0], 6), SpawnColor(sequence), screenHeight);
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
