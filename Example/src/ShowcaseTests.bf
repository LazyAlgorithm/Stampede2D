using System;
using System.Diagnostics;
using Stampede2D;
using Stampede2D.Bodies;

namespace Example;

// Builds every showcase scene, drives it 600 ticks without a window and checks
// that the feature it shows actually happens. Run with `Example --test-showcase`.
public static class ShowcaseTests
{
	private const int Ticks = 600;
	private static int checks;
	private static int failures;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		for (int i < Program.SceneCount)
		{
			Stopwatch timer = scope .(true);
			ShowcaseScene scene = Program.CreateScene(i);
			defer delete scene;
			Drive(scene);
			Console.WriteLine(scope $"{scene.Name}: tick {scene.world.TickCount}, {timer.ElapsedMilliseconds} ms");
			Check(scene.LineCount(.Shapes) > 0, scope $"{scene.Name}: has shapes");
			for (int slot < scene.world.GetBodySlotCount())
			{
				BodyId id = scene.world.GetBodyIdAtSlot(slot);
				if (!id.IsValid)
					continue;
				Vector2D position = scene.PositionOf(id);
				if (position.x != position.x || position.y != position.y)
				{
					Check(false, scope $"{scene.Name}: NaN position");
					break;
				}
			}
		}

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	private static void Check(bool condition, StringView message)
	{
		checks++;
		if (!condition)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {message}");
		}
	}

	private static void Run(ShowcaseScene scene, int ticks)
	{
		for (int i < ticks)
			scene.Tick();
	}

	// Exactly `Ticks` calls to Tick() per scene, toggles included.
	private static void Drive(ShowcaseScene scene)
	{
		if (let platforms = scene as PlatformScene)
		{
			Run(scene, 120);
			float offset = scene.PositionOf(platforms.rider).x - scene.PositionOf(platforms.shuttle).x;
			Check(scene.PositionOf(platforms.shuttle).x > 20 && Math.Abs(offset) < 1.5f, scope $"platforms: crate rides the shuttle ({offset})");
			Run(scene, 240);
			scene.Press(' ');
			Run(scene, 60);
			float x = scene.PositionOf(platforms.shuttle).x;
			Run(scene, 60);
			Check(scene.PositionOf(platforms.shuttle).x == x, "platforms: pause holds");
			scene.Press(' ');
			Run(scene, 120);
		}
		else if (let oneWay = scene as OneWayScene)
		{
			float start = scene.PositionOf(oneWay.cargo).x;
			Run(scene, 120);
			Check(scene.PositionOf(oneWay.jumper).y > 5.3f, scope $"one-way: ball passed up and landed ({scene.PositionOf(oneWay.jumper).y})");
			Check(scene.PositionOf(oneWay.cargo).x > start + 2, scope $"conveyor: cargo carried ({scene.PositionOf(oneWay.cargo).x})");
			scene.Press('C');
			Run(scene, 60);
			float x = scene.PositionOf(oneWay.cargo).x;
			Run(scene, 60);
			Check(scene.PositionOf(oneWay.cargo).x < x, "conveyor: reversed");
			scene.Press('O');
			scene.Press(' ');
			Run(scene, 360);
			Check(scene.PositionOf(oneWay.jumper).y < 5, "one-way off: ball stays under the ledge");
		}
		else if (let walker = scene as CharacterScene)
		{
			scene.move = 1;
			Run(scene, 200);
			Check(walker.character.position.y > 3.5f, scope $"character: climbed the 30 degree ramp ({walker.character.position.x}, {walker.character.position.y})");
			scene.Press(' ');
			Run(scene, 400);
			Check(walker.character.position.x < 27.5f, scope $"character: stopped by the steep ramp ({walker.character.position.x})");
		}
		else if (let fluid = scene as FluidWindScene)
		{
			float start = scene.PositionOf(fluid.drifter).x;
			Run(scene, 90);
			Check(scene.PositionOf(fluid.drifter).x > start + 1, "wind: ball pushed");
			scene.Press('W');
			Run(scene, 450);
			float y = scene.PositionOf(fluid.floater).y;
			Check(y > 4 && y < 6, scope $"buoyancy: crate floats at the surface ({y})");
			scene.Press('W');
			scene.Press(' ');
			Run(scene, 60);
		}
		else if (let queries = scene as QueryScene)
		{
			for (int mode < 4)
			{
				int found = 0;
				for (int tick < Ticks / 4)
				{
					float angle = tick * 0.05f;
					scene.mouse = .(15 + 8 * Math.Cos(angle), 9 + 8 * Math.Sin(angle));
					scene.Tick();
					found += queries.hitCount;
				}
				Check(found > 0, scope $"queries: mode {mode} hits");
				scene.Press(' ');
			}
		}
		else if (let tiles = scene as TileScene)
		{
			scene.mouse = .(10, 8);
			scene.Press(' ');
			scene.move = 1;
			Run(scene, Ticks);
			float y = scene.PositionOf(tiles.balls[0]).y;
			Check(scene.world.GetBodySlotCount() == TileScene.Columns * TileScene.Rows + tiles.balls.Count, "tiles: 100 000 tiles");
			Check(Math.Abs(y - 2.4f) < 0.05f, scope $"tiles: ball rests on the surface ({y})");
			// The balls roll for a while before sleeping.
			scene.move = 0;
			int ticks = 0;
			while (!tiles.Resting && ticks++ < 3600)
				scene.Tick();
			uint64 tick = scene.world.TickCount;
			scene.Tick();
			Check(tiles.Resting && scene.world.TickCount == tick, "tiles: a resting level is not stepped");
		}
		else if (let bullets = scene as BulletScene)
		{
			Run(scene, 30);
			Check(scene.PositionOf(bullets.bullet).x < scene.PositionOf(bullets.plate).x, "ccd on: plate stops the bullet");
			scene.Press('C');
			Run(scene, 7);
			Check(scene.PositionOf(bullets.bullet).x > scene.PositionOf(bullets.plate).x, "ccd off: bullet tunnels");
			scene.Press('C');
			Run(scene, 563);
		}
		else if (let materials = scene as MaterialScene)
		{
			float[MaterialScene.Lanes] peak = default;
			bool[MaterialScene.Lanes] bounced = default;
			for (int tick < 150)
			{
				scene.Tick();
				for (int i < MaterialScene.Lanes)
				{
					Vector2D velocity;
					scene.world.TryGetVelocity(materials.balls[i], out velocity);
					bounced[i] |= velocity.y > 0.1f;
					if (bounced[i])
						peak[i] = Math.Max(peak[i], scene.PositionOf(materials.balls[i]).y);
				}
			}
			// Average, Minimum, Multiply, Maximum.
			Check(peak[3] > peak[0] && peak[0] > peak[1] && peak[1] >= peak[2], scope $"restitution rules order ({peak[0]}, {peak[1]}, {peak[2]}, {peak[3]})");
			float averageX = scene.PositionOf(materials.sliders[0]).x - 5.5f;
			float minimumX = scene.PositionOf(materials.sliders[1]).x - 12.5f;
			Check(minimumX < averageX - 1, scope $"friction rules: minimum slides further ({averageX}, {minimumX})");
			scene.Press('M');
			Run(scene, 450);
		}
		else if (scene is RollbackScene)
		{
			Run(scene, 200);
			scene.Press(' ');
			Run(scene, 100);
			uint64 hash = scene.world.ComputeStateHash();
			scene.rewind = true;
			Run(scene, 150);
			Check(scene.world.TickCount == 150, scope $"rollback: rewound ({scene.world.TickCount})");
			scene.rewind = false;
			Run(scene, 150);
			Check(scene.world.TickCount == 300 && scene.world.ComputeStateHash() == hash, "rollback: replay reproduces the state");
		}
		else if (scene is DebugLineScene)
		{
			Run(scene, 20);
			for (let mode in DebugLineScene.Modes)
			{
				Check(scene.LineCount(mode) > 0, scope $"debug lines: {mode}");
			}
			for (char8 key = '1'; key <= '8'; key++)
				scene.Press(key);
			Run(scene, Ticks - 20);
		}
		else if (let softBody = scene as SoftBodyScene)
		{
			bool contacted = false;
			bool solved = true;
			for (int i < 180)
			{
				scene.Tick();
				solved &= scene.world.TryGetSoftBodyStatus(let status) && status.lastResult == .Success;
				contacted |= status.contactCount > 0;
			}
			Check(solved && contacted && scene.LineCount(.SoftBodies) > 0,
				"soft body: triangle falls onto a registered boundary");
			float landed = softBody.Vertex(0).y;
			scene.Press(' ');
			Check(softBody.Vertex(0).y > landed + 2, "soft body: Space drops the triangle again");
			Run(scene, Ticks - 180);
		}
		else if (let cloth = scene as ClothScene)
		{
			Run(scene, 120);
			Check(cloth.Tears == 0 && cloth.SeamOpening < 0.03f, "cloth: seam holds at rest");
			scene.Press(' ');
			Run(scene, 120);
			Check(cloth.Tears == 1 && cloth.SeamOpening > 0.5f,
				scope $"cloth: pulling opens one seam ({cloth.Tears} tears, {cloth.SeamOpening} m)");
			Run(scene, Ticks - 240);
			Check(scene.world.TryGetSoftBodyStatus(let status) && status.lastResult == .Success
				&& status.particles.count == 8 && status.anchorCount == 2 && cloth.Tears == 1,
				"cloth: torn panels retain their vertices and pins");
		}
		else if (let dam = scene as ParticleFluidScene)
		{
			Run(scene, 60);
			Check(scene.world.TryGetFluidStatus(let before) && before.result == .Success && before.boundaryCount == 4
				&& FluidParticlesPastGate(scene) == 0, "particle fluid: gate retains the water");
			scene.Press(' ');
			bool solved = true;
			bool contacted = false;
			float peakRise = 0;
			float settledSpeed = 0;
			for (int i < Ticks - 60)
			{
				scene.Tick();
				solved &= scene.world.TryGetFluidStatus(let status) && status.result == .Success
					&& status.particles.count == ParticleFluidScene.ParticleCount && status.boundaryCount == 4;
				contacted |= status.contactCount > 0;
				if (i == 29)
					Check(dam.GateOpening > 0.5f && dam.GateOpening < 0.8f, "particle fluid: gate rises gradually");
				if (i < 180)
					for (int particleIndex < ParticleFluidScene.ParticleCount)
						if (scene.world.TryGetFluidParticleAt(particleIndex, ?, let particle)
							&& particle.definition.position.x > ParticleFluidScene.GateX)
							peakRise = Math.Max(peakRise, particle.definition.velocity.y);
			}
			for (int i < ParticleFluidScene.ParticleCount)
				if (scene.world.TryGetFluidParticleAt(i, ?, let particle))
					settledSpeed += particle.definition.velocity.LengthSquared;
			settledSpeed = Math.Sqrt(settledSpeed / ParticleFluidScene.ParticleCount);
			Check(peakRise < 1.0f && settledSpeed < 0.25f,
				scope $"particle fluid: controlled splash and settling (rise {peakRise:F2} m/s, settled RMS {settledSpeed:F2} m/s)");
			int released = FluidParticlesPastGate(scene);
			Check(solved && contacted && dam.GateOpening > 1 && released > ParticleFluidScene.ParticleCount / 3
				&& scene.LineCount(.Fluids) > 0,
				scope $"particle fluid: water spreads through the open gate ({released} particles past it)");
		}
		else if (let fracture = scene as FractureScene)
		{
			Run(scene, 60);
			scene.mouse = .(16, 9);
			scene.Press(' ');
			scene.Tick();
			let cut = fracture.Cut;
			Check(fracture.CutCommitted && !scene.world.IsBodyValid(fracture.panel)
				&& scene.world.GetFractureJointBreaks(default) == 1
				&& cut.localStart.x > 0.9f && cut.localStart.x < 1.1f
				&& cut.positive.mass > cut.negative.mass
				&& Math.Abs(cut.source.mass - cut.positive.mass - cut.negative.mass) < 0.001f,
				"fracture: off-center cut replaces the panel, breaks its joint and conserves mass");
			Run(scene, Ticks - 61);
			Check(scene.world.IsBodyValid(cut.negative.body) && scene.world.IsBodyValid(cut.positive.body)
				&& scene.PositionOf(cut.negative.body).x > scene.PositionOf(cut.positive.body).x + 2,
				"fracture: both fragments separate");
		}
		else
			Run(scene, Ticks);
	}
	private static int FluidParticlesPastGate(ShowcaseScene scene)
	{
		int count = 0;
		for (int i < ParticleFluidScene.ParticleCount)
			if (scene.world.TryGetFluidParticleAt(i, ?, let particle) && particle.definition.position.x > ParticleFluidScene.GateX)
				count++;
		return count;
	}

}
