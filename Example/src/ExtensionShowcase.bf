using System;
using RaylibBeef;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Deformables;
using Stampede2D.Fluids;
using static RaylibBeef.Raylib;

namespace Example;

public class SoftBodyScene : ShowcaseScene
{
	private static readonly Vector2D[3] Start = .(.(12, 9), .(18, 9), .(15, 13));
	private const float Radius = 0.24f;
	private ParticleHandle[3] vertices;

	public this()
	{
		world.useWorldBounds = false;
		var solver = world.solverSettings;
		solver.subSteps = 2;
		world.SetSolverSettings(solver);

		let ground = Block(15, 1.5f, 24, 0.5f);
		let platform = Block(15, 4.5f, 5, 0.5f);
		platform.rotation = 0.18f;
		SoftBodySettings settings = .{ particleCapacity = 3, constraintCapacity = 4,
			boundaryCapacity = 2, contactCapacity = 6, friction = 0.6f };
		if (world.EnableSoftBodies(settings) != .Success
			|| world.RegisterSoftBoundary(world.GetColliderToken(world.GetColliderShape(ground.id, 0))) != .Success
			|| world.RegisterSoftBoundary(world.GetColliderToken(world.GetColliderShape(platform.id, 0))) != .Success)
			Runtime.FatalError("Could not set up the soft-body boundaries.");

		for (int i < vertices.Count)
			if (world.CreateSoftParticle(Definition(i), out vertices[i]) != .Success)
				Runtime.FatalError("Could not create a soft-body vertex.");
		for (int i < vertices.Count)
			if (world.AddSoftConstraint(.Stretch, vertices[i], vertices[(i + 1) % vertices.Count], default, 0.008f) != .Success)
				Runtime.FatalError("Could not create a soft-body edge.");
		if (world.AddSoftConstraint(.Area, vertices[0], vertices[1], vertices[2], 0.01f) != .Success)
			Runtime.FatalError("Could not create the soft-body area constraint.");
	}

	private static ParticleDef Definition(int index)
		=> .{ position = Start[index], radius = Radius, inverseMass = 1 };

	public override StringView Name => "Soft-body drop";
	public override StringView Help => "[Space] drop the triangle again";

	public override void Press(char8 key)
	{
		if (key == ' ')
			for (int i < vertices.Count)
				world.SetSoftParticle(vertices[i], Definition(i));
	}

	public Vector2D Vertex(int index)
	{
		world.TryGetSoftParticle(vertices[index], let particle);
		return particle.definition.position;
	}

	public override void Status(String output)
	{
		world.TryGetSoftBodyStatus(let status);
		output.AppendF($"Rigid contacts {status.contactCount}   Particle solver {status.lastResult}");
	}

	public override void Draw(float alpha)
	{
		base.Draw(alpha);
		DrawTriangle(ToScreen(Vertex(0)), ToScreen(Vertex(1)), ToScreen(Vertex(2)), Fade(SKYBLUE, 0.5f));
		DrawLines(.SoftBodies, DARKBLUE);
	}
}

public class ClothScene : ShowcaseScene
{
	private static readonly ClothTriangle[4] Faces = .(
		ClothTriangle { a = 0, b = 1, c = 2 }, ClothTriangle { a = 0, b = 2, c = 3 },
		ClothTriangle { a = 4, b = 5, c = 6 }, ClothTriangle { a = 4, b = 6, c = 7 });
	private const int PullTicks = 26;
	private int pull = 0;
	private ParticleHandle[8] vertices;
	public int Tears { get; private set; }

	public this()
	{
		world.useWorldBounds = false;
		world.gravity = .(0, -2.0f);
		var solver = world.solverSettings;
		solver.subSteps = 2;
		world.SetSolverSettings(solver);

		let support = Block(10, 8, 0.4f, 5);
		let floor = Block(15, 1.5f, 25, 0.5f);
		let wall = Block(27.5f, 6.75f, 0.5f, 10);
		SoftBodySettings settings = .{ particleCapacity = 8, constraintCapacity = 18,
			seamCapacity = 1, boundaryCapacity = 2, contactCapacity = 16, clothContactCapacity = 16, friction = 0.5f };
		if (world.EnableSoftBodies(settings) != .Success
			|| world.RegisterSoftBoundary(world.GetColliderToken(world.GetColliderShape(floor.id, 0))) != .Success
			|| world.RegisterSoftBoundary(world.GetColliderToken(world.GetColliderShape(wall.id, 0))) != .Success)
			Runtime.FatalError("Could not set up the cloth boundaries.");

		Vector2D[8] positions = .(.(10, 7), .(14, 7), .(14, 10), .(10, 10),
			.(14, 7), .(18, 7), .(18, 10), .(14, 10));
		ParticleDef[8] definitions = default;
		for (int i < definitions.Count)
			definitions[i] = .{ position = positions[i], radius = 0.12f, inverseMass = i == 0 || i == 3 ? 0 : 1 };

		ClothTriangle[4] faces = Faces;
		ClothSeamDef[1] seams = .(ClothSeamDef { a = 1, b = 2, copyA = 4, copyB = 7, reactionForce = 18 });
		uint32[1] seamIds = default;
		uint32 supportToken = world.GetBodyToken(support.id);
		if (world.BuildCloth(definitions, faces, .Default, vertices, seams, seamIds) != .Success
			|| world.SetSoftAnchor(vertices[0], supportToken, .(0, -1)) != .Success
			|| world.SetSoftAnchor(vertices[3], supportToken, .(0, 2)) != .Success)
			Runtime.FatalError("Could not build or pin the cloth.");
	}

	public override StringView Name => "Tearable cloth";
	public override StringView Help => "[Space] pull the right panel until the seam tears";

	public override void Press(char8 key)
	{
		if (key == ' ' && Tears == 0)
			pull = PullTicks;
	}

	public override void Tick()
	{
		if (pull > 0)
		{
			world.AddSoftForce(vertices[5], .(28, 0));
			world.AddSoftForce(vertices[6], .(28, 0));
			pull--;
		}
		base.Tick();
		Tears += world.ClothTearCount;
		if (Tears > 0)
			pull = 0;
	}

	private Vector2D Vertex(int index)
	{
		world.TryGetSoftParticle(vertices[index], let particle);
		return particle.definition.position;
	}

	public float SeamOpening => (Vertex(1) - Vertex(4)).Length;

	public override void Status(String output)
	{
		world.TryGetSoftBodyStatus(let status);
		output.AppendF($"Seam {Tears == 0 ? "intact" : "torn"}   Opening {SeamOpening:F2} m   Cloth contacts {status.clothContactCount}");
	}

	public override void Draw(float alpha)
	{
		base.Draw(alpha);
		for (int i < Faces.Count)
		{
			let face = Faces[i];
			DrawTriangle(ToScreen(Vertex(face.a)), ToScreen(Vertex(face.b)), ToScreen(Vertex(face.c)),
				i < 2 ? Fade(VIOLET, 0.55f) : Fade(SKYBLUE, 0.65f));
		}
		DrawLines(.SoftBodies, DARKPURPLE);
		Line(Vertex(1), Vertex(2), ORANGE);
		Line(Vertex(4), Vertex(7), ORANGE);
		DrawCircleV(ToScreen(Vertex(0)), 5, DARKPURPLE);
		DrawCircleV(ToScreen(Vertex(3)), 5, DARKPURPLE);
	}
}

public class ParticleFluidScene : ShowcaseScene
{
	private const int Columns = 19;
	private const int Rows = 16;
	public const int ParticleCount = Columns * Rows;
	public const float GateX = 2.35f;
	private const float Radius = 0.04f;
	private const float FloorY = 0.7f;
	private const float TankLeft = 0.7f;
	private const float TankRight = 5.55f;
	private const float TankHeight = 2;
	private const float WallThickness = 0.2f;
	private const float GateHeight = 1.35f;
	private const float GateTravel = 1.3f;
	private const int GateLiftTicks = 60;
	private const float VelocityRetention = 0.97f;
	private const float MaxRiseSpeed = 0.5f;
	private const float GateWidth = 0.12f;

	// The display field is independent of the solver's pressure kernel.
	private const int SamplesPerMeter = 60;
	private const int FieldWidth = (int)((TankRight - TankLeft) * SamplesPerMeter + 0.5f);
	private const int FieldHeight = (int)(TankHeight * SamplesPerMeter);
	private const float KernelRadius = 0.15f * SamplesPerMeter;
	private float[] density = new .[FieldWidth * FieldHeight] ~ delete _;
	private Color[] pixels = new .[FieldWidth * FieldHeight] ~ delete _;
	private Texture2D waterTexture;
	private Vector2D[ParticleCount] previousPositions;

	private readonly BodyId gate;
	private bool lifting = false;
	private int gateTicks = 0;

	public this()
	{
		viewScale = 240;
		world.useWorldBounds = false;
		world.gravity = .(0, -3.5f);
		var solver = world.solverSettings;
		solver.subSteps = 2;
		world.SetSolverSettings(solver);

		FluidSettings settings = .{ particleCapacity = ParticleCount, pairCapacity = FluidStorage.MaxPairCapacity(ParticleCount),
			boundaryCapacity = 4, contactCapacity = 512, friction = 0.2f,
			parameters = .{ particleMass = 0.0064f, particleRadius = Radius, supportRadius = 0.20f, restDensity = 1.04f, viscosity = 1 } };
		if (world.EnableFluids(settings) != .Success)
			Runtime.FatalError("Could not enable the particle fluid.");
		Boundary((TankLeft + TankRight) / 2, FloorY - WallThickness / 2, TankRight - TankLeft + 2 * WallThickness, WallThickness);
		Boundary(TankLeft - WallThickness / 2, FloorY + TankHeight / 2, WallThickness, TankHeight);
		Boundary(TankRight + WallThickness / 2, FloorY + TankHeight / 2, WallThickness, TankHeight);
		gate = Boundary(GateX, FloorY + GateHeight / 2, GateWidth, GateHeight, friction: 0);
		world.SetMotion(gate, .Kinematic);

		const float spacing = 2 * Radius;
		for (int y < Rows)
		{
			float startX = TankLeft + Radius + 0.015f + (y % 2) * spacing / 2;
			for (int x < Columns)
			{
				Vector2D position = .(startX + spacing * x, FloorY + Radius + spacing * y);
				if (world.CreateFluidParticle(position, .Zero, ?) != .Success)
					Runtime.FatalError("Could not fill the fluid tank.");
				previousPositions[y * Columns + x] = position;
			}
		}
	}

	private BodyId Boundary(float x, float y, float width, float height, float friction = 0.6f)
	{
		let body = world.AddBody(.(x, y), isStatic: true);
		let collider = body.AddBoxShape(width, height, friction: friction);
		if (world.RegisterFluidBoundary(world.GetColliderToken(collider)) != .Success)
			Runtime.FatalError("Could not register a fluid boundary.");
		return body.id;
	}

	public override StringView Name => "Particle fluid dam";
	public override StringView Help => "[Space] lift the dam gate and release the water";

	public override void Press(char8 key)
	{
		if (key == ' ' && gateTicks == 0)
			lifting = true;
	}

	public override void Tick()
	{
		if (lifting)
		{
			gateTicks++;
			float lift = GateTravel * gateTicks / GateLiftTicks;
			world.SetKinematicTarget(gate, .(GateX, FloorY + GateHeight / 2 + lift), 0);
			lifting = gateTicks < GateLiftTicks;
		}

		// Damp tank slosh between ticks. The fluid step still resolves pressure and rigid contacts.
		for (int i < ParticleCount)
		{
			if (!world.TryGetFluidParticleAt(i, let handle, let particle))
				continue;
			previousPositions[i] = particle.definition.position;
			world.SetFluidParticle(handle, particle.definition.position, particle.definition.velocity * VelocityRetention);
		}
		base.Tick();

		// Pressure projection can kick a particle upward, especially beside a wall.
		// Limit that rise in the display tank while retaining sideways flow and falls.
		for (int i < ParticleCount)
		{
			if (!world.TryGetFluidParticleAt(i, let handle, let particle))
				continue;
			var position = particle.definition.position;
			var velocity = particle.definition.velocity;
			float highest = previousPositions[i].y + MaxRiseSpeed * Dt;
			if (position.y > highest || velocity.y > MaxRiseSpeed)
			{
				position.y = Math.Min(position.y, highest);
				velocity.y = Math.Min(velocity.y, MaxRiseSpeed);
				world.SetFluidParticle(handle, position, velocity);
			}
		}
	}

	public float GateOpening => PositionOf(gate).y - FloorY - GateHeight / 2;

	public override void Status(String output)
	{
		world.TryGetFluidStatus(let status);
		StringView state = gateTicks == 0 ? "closed" : lifting ? "lifting" : "open";
		output.AppendF($"Gate {state}   Particles {status.particles.count}   Wall contacts {status.contactCount}   Fluid solver {status.result}");
	}

	public ~this()
	{
		if (waterTexture.id != 0)
			UnloadTexture(waterTexture);
	}

	public override void Draw(float alpha)
	{
		if (waterTexture.id == 0)
		{
			let image = GenImageColor(FieldWidth, FieldHeight, BLANK);
			waterTexture = LoadTextureFromImage(image);
			UnloadImage(image);
			SetTextureFilter(waterTexture, TextureFilter.TEXTURE_FILTER_BILINEAR);
		}

		let origin = ToScreen(.(TankLeft, FloorY + TankHeight));
		float scale = viewScale / SamplesPerMeter;
		DrawRectangleGradientV((.)origin.x, (.)origin.y, (.)(FieldWidth * scale), (.)(FieldHeight * scale),
			.(244, 249, 253, 255), .(217, 232, 241, 255));
		UpdateWaterTexture(alpha);
		DrawTextureEx(waterTexture, origin, 0, scale, WHITE);
		base.Draw(alpha);
		float gateBottom = FloorY + GateOpening;
		Line(.(GateX, gateBottom), .(GateX, gateBottom + GateHeight), ORANGE);
	}

	private void UpdateWaterTexture(float alpha)
	{
		for (int i < density.Count)
			density[i] = 0;

		// Overlapping particle kernels create a continuous free surface.
		for (int i < ParticleCount)
		{
			if (!world.TryGetFluidParticleAt(i, ?, let particle))
				continue;
			let position = Vector2D.Lerp(previousPositions[i], particle.definition.position, alpha);
			float centerX = (position.x - TankLeft) * SamplesPerMeter;
			float centerY = (FloorY + TankHeight - position.y) * SamplesPerMeter;
			int minX = Math.Max((int)Math.Floor(centerX - KernelRadius), 0);
			int maxX = Math.Min((int)Math.Ceiling(centerX + KernelRadius), FieldWidth - 1);
			int minY = Math.Max((int)Math.Floor(centerY - KernelRadius), 0);
			int maxY = Math.Min((int)Math.Ceiling(centerY + KernelRadius), FieldHeight - 1);
			for (int y = minY; y <= maxY; y++)
			{
				float dy = y + 0.5f - centerY;
				for (int x = minX; x <= maxX; x++)
				{
					float dx = x + 0.5f - centerX;
					float weight = Math.Max(1 - (dx * dx + dy * dy) / (KernelRadius * KernelRadius), 0);
					density[y * FieldWidth + x] += weight * weight;
				}
			}
		}

		int gateLeft = (int)((GateX - GateWidth / 2 - TankLeft) * SamplesPerMeter);
		int gateRight = (int)Math.Ceiling((GateX + GateWidth / 2 - TankLeft) * SamplesPerMeter);
		float opening = GateOpening;
		int gateTop = (int)((TankHeight - opening - GateHeight) * SamplesPerMeter);
		int gateBottom = (int)((TankHeight - opening) * SamplesPerMeter);
		for (int x < FieldWidth)
		{
			int depth = 0;
			bool gateColumn = x >= gateLeft && x < gateRight;
			for (int y < FieldHeight)
			{
				int index = y * FieldWidth + x;
				float value = gateColumn && y >= gateTop && y < gateBottom ? 0 : density[index];
				// An isolated particle contributes at most 1, so only overlapping kernels are visible.
				float coverage = Math.Clamp((value - 1.02f) / 0.48f, 0, 1);
				depth = coverage > 0 ? depth + 1 : 0;
				// The highlighted rim shades into darker water below the surface.
				float shade = Math.Clamp((depth - 1) / 9.0f, 0, 1);
				pixels[index] = .((uint8)(135 - 115 * shade), (uint8)(224 - 107 * shade),
					(uint8)(245 - 57 * shade), (uint8)(232 * coverage));
			}
		}
		UpdateTexture(waterTexture, pixels.Ptr);
	}
}

public class FractureScene : ShowcaseScene
{
	private const float HalfWidth = 3.0f;
	private const float HalfHeight = 1.5f;
	public readonly BodyId panel;
	private bool queued = false;
	public FractureEvent Cut { get; private set; }
	public bool CutCommitted { get; private set; }

	public this()
	{
		world.useWorldBounds = false;
		Block(15, 1.5f, 26, 0.5f);
		Block(15, 13, 1, 0.4f);
		let body = world.AddBody(.(15, 9), mass: 12);
		Vector2D[4] corners = .(.(-HalfWidth, -HalfHeight), .(HalfWidth, -HalfHeight),
			.(HalfWidth, HalfHeight), .(-HalfWidth, HalfHeight));
		body.AddPolygonShape(corners);
		panel = body.id;
		world.AddDistanceJoint(panel, .(15, 13));
		mouse = body.position;
	}

	private float CutX => Math.Clamp(mouse.x - PositionOf(panel).x, -HalfWidth + 0.4f, HalfWidth - 0.4f);

	public override StringView Name => "Rigid polygon fracture";
	public override StringView Help => "Move the mouse to place the cut   [Space] slice the suspended panel";

	public override void Press(char8 key)
	{
		if (key == ' ' && !queued && !CutCommitted)
		{
			float x = CutX;
			queued = world.TryQueueFracture(.(world, panel), .(x, -2), .(x, 2), 5, 3);
		}
	}

	public override void Tick()
	{
		base.Tick();
		if (!queued)
			return;
		queued = false;
		FractureEvent[1] events = default;
		if (world.GetFractureEvents(events) == 0)
			return;

		Cut = events[0];
		CutCommitted = true;
		// Separate the freshly cut faces so both fragments can be followed on screen.
		world.ApplyImpulse(Cut.negative.body, .(Cut.negative.mass * 1.5f, 0));
		world.ApplyImpulse(Cut.positive.body, .(-Cut.positive.mass * 1.5f, 0));
	}

	public override void Status(String output)
	{
		if (CutCommitted)
			output.AppendF($"Fragment masses {Cut.positive.mass:F1} kg and {Cut.negative.mass:F1} kg   Original mass {Cut.source.mass:F1} kg");
		else
			output.AppendF($"Local cut x {CutX:F2} m");
	}

	public override void Draw(float alpha)
	{
		base.Draw(alpha);
		DrawLines(.Joints, GRAY);
		if (!CutCommitted)
		{
			let origin = PositionOf(panel);
			float x = CutX;
			Line(origin + .(x, -2), origin + .(x, 2), ORANGE);
		}
	}
}
