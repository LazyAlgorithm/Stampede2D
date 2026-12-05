using System;
using RaylibBeef;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Deformables;
using static RaylibBeef.Raylib;

namespace Example;

public class ClothDrapeScene : ShowcaseScene
{
	private const int Columns = 21;
	private const int Rows = 5;
	public const int VertexCount = Columns * Rows;
	private const int FaceCount = 2 * (Columns - 1) * (Rows - 1);
	private const int LeftPin = 0;
	private const int RightPin = Columns - 1;
	private const float ColumnSpacing = 0.20f;
	private const float RowSpacing = 0.14f;
	private const float VertexRadius = 0.06f;
	private const float InverseMass = 25;
	private const float FloorY = 0.55f;
	private const float RollerRadius = 0.55f;
	private const float RollerY = 1.85f;
	private const float CenterX = 4.55f;
	private const float GrabStep = 2.5f * Dt;

	private ParticleHandle[VertexCount] vertices;
	private ClothTriangle[FaceCount] faces;
	private readonly BodyId grabBody;
	private readonly uint32 grabToken;
	public readonly BodyId roller;
	public readonly uint32 rollerCollider;
	private bool hung = true;
	private bool showMesh = false;
	public int GrabbedVertex { get; private set; } = -1;

	public this()
	{
		viewScale = 165;
		world.useWorldBounds = false;
		var solver = world.solverSettings;
		solver.subSteps = 2;
		world.SetSolverSettings(solver);

		SoftBodySettings settings = .{ particleCapacity = VertexCount, constraintCapacity = 8 * VertexCount,
			boundaryCapacity = 2, contactCapacity = 2 * VertexCount, clothContactCapacity = 2 * VertexCount,
			friction = 0.85f };
		if (world.EnableSoftBodies(settings) != .Success)
			Runtime.FatalError("Could not enable the cloth simulation.");
		let floor = Block(CenterX, FloorY - 0.13f, 7.8f, 0.26f, 0.8f);
		let cylinder = world.AddBody(.(CenterX, RollerY), isStatic: true);
		rollerCollider = world.GetColliderToken(cylinder.AddCircleShape(RollerRadius, friction: 0.8f));
		roller = cylinder.id;
		world.SetMotion(roller, .Kinematic);
		if (world.RegisterSoftBoundary(world.GetColliderToken(world.GetColliderShape(floor.id, 0))) != .Success
			|| world.RegisterSoftBoundary(rollerCollider) != .Success)
			Runtime.FatalError("Could not register the cloth supports.");

		grabBody = world.AddBody(.Zero, isStatic: true).id;
		world.SetMotion(grabBody, .Kinematic);
		grabToken = world.GetBodyToken(grabBody);

		ParticleDef[VertexCount] definitions = default;
		for (int row < Rows)
		{
			for (int column < Columns)
			{
				int i = row * Columns + column;
				float x = CenterX + (column - (Columns - 1) / 2.0f) * ColumnSpacing;
				definitions[i] = .{ position = .(x, 3.75f - row * RowSpacing), radius = VertexRadius,
					inverseMass = i == LeftPin || i == RightPin ? 0 : InverseMass };
				if (column == Columns - 1 || row == Rows - 1)
					continue;
				int face = 2 * (row * (Columns - 1) + column);
				faces[face] = .{ a = i + Columns, b = i + Columns + 1, c = i + 1 };
				faces[face + 1] = .{ a = i + Columns, b = i + 1, c = i };
			}
		}

		ClothMaterial material = .{ stretchCompliance = 0.00018f, areaCompliance = 0.0006f,
			bendCompliance = 0.025f, dampingRate = 6 };
		if (world.BuildCloth(definitions, faces, material, vertices) != .Success)
			Runtime.FatalError("Could not build the cloth sheet.");
	}

	public Vector2D Vertex(int i)
	{
		world.TryGetSoftParticle(vertices[i], let particle);
		return particle.definition.position;
	}

	public override StringView Name => "Cloth drape";
	public override StringView Help => "[Space] release both pins   [A/D or arrows] move the roller   [Left drag] grab the cloth   [M] show mesh";

	public override void Press(char8 key)
	{
		if (key == ' ' && hung)
		{
			hung = false;
			ReleaseVertex(LeftPin);
			ReleaseVertex(RightPin);
		}
		else if (key == 'M')
			showMesh = !showMesh;
	}

	private void ReleaseVertex(int index)
	{
		let handle = vertices[index];
		world.TryGetSoftParticle(handle, let particle);
		var definition = particle.definition;
		definition.inverseMass = InverseMass;
		if (world.SetSoftAnchor(handle, 0) != .Success || world.SetSoftParticle(handle, definition) != .Success)
			Runtime.FatalError("Could not release the cloth vertex.");
	}

	public void BeginGrab()
	{
		if (GrabbedVertex >= 0)
			return;
		int nearest = -1;
		float best = 0.16f * 0.16f;
		for (int i < VertexCount)
		{
			if (hung && (i == LeftPin || i == RightPin))
				continue;
			float distance = (Vertex(i) - mouse).LengthSquared;
			if (distance < best)
			{
				best = distance;
				nearest = i;
			}
		}
		if (nearest < 0)
			return;

		let handle = vertices[nearest];
		world.TryGetSoftParticle(handle, let particle);
		var definition = particle.definition;
		definition.inverseMass = 0;
		definition.velocity = .Zero;
		world.SetPosition(grabBody, definition.position);
		if (world.SetSoftParticle(handle, definition) != .Success || world.SetSoftAnchor(handle, grabToken) != .Success)
			Runtime.FatalError("Could not grab the cloth vertex.");
		GrabbedVertex = nearest;
	}

	public void EndGrab()
	{
		if (GrabbedVertex < 0)
			return;
		ReleaseVertex(GrabbedVertex);
		GrabbedVertex = -1;
	}

	public override void Interact()
	{
		if (IsMouseButtonPressed(.MOUSE_BUTTON_LEFT))
			BeginGrab();
		if (IsMouseButtonReleased(.MOUSE_BUTTON_LEFT))
			EndGrab();
	}

	public override void Tick()
	{
		let center = PositionOf(roller);
		float x = Math.Clamp(center.x + 1.6f * move * Dt, 2.3f, 6.8f);
		world.SetKinematicTarget(roller, .(x, RollerY), 0);

		if (GrabbedVertex >= 0)
		{
			let position = PositionOf(grabBody);
			let mouseTarget = mouse.Clamp(.(0.8f, FloorY + VertexRadius), .(8.3f, 4.65f));
			let delta = mouseTarget - position;
			var target = delta.LengthSquared > GrabStep * GrabStep ? position + delta.Normalized * GrabStep : mouseTarget;
			let fromRoller = target - Vector2D(x, RollerY);
			const float clearance = RollerRadius + VertexRadius;
			if (fromRoller.LengthSquared < clearance * clearance)
			{
				let direction = fromRoller == .Zero ? Vector2D(0, 1) : fromRoller.Normalized;
				target = .(x, RollerY) + direction * clearance;
			}
			world.SetKinematicTarget(grabBody, target, 0);
		}

		base.Tick();
	}

	public override void Status(String output)
	{
		world.TryGetSoftBodyStatus(let status);
		StringView state = hung ? "Pinned" : "Released";
		output.AppendF($"{state}   Cloth vertices {status.particles.count}   Rigid contacts {status.contactCount}   Self-contacts {status.clothContactCount}");
	}

	public override void Draw(float alpha)
	{
		let floor = ToScreen(.(CenterX - 3.9f, FloorY));
		DrawRectangleGradientV((.)floor.x, (.)floor.y, (.)(7.8f * viewScale), (.)(0.26f * viewScale),
			.(163, 178, 186, 255), .(223, 231, 234, 255));

		let center = ToScreen(PositionOf(roller));
		float radius = RollerRadius * viewScale;
		DrawCircleV(center, radius, .(158, 180, 189, 255));
		DrawCircleV(center, radius - 6, .(220, 232, 236, 255));
		DrawCircleLinesV(center, radius, .(72, 97, 110, 255));
		DrawCircleLinesV(center, radius * 0.28f, .(158, 180, 189, 255));
		DrawCircleV(center, 7, .(92, 117, 129, 255));

		Vector2D[VertexCount] positions = default;
		for (int i < VertexCount)
			positions[i] = Vertex(i);
		for (int i < FaceCount)
		{
			let face = faces[i];
			let a = positions[face.a];
			let b = positions[face.b];
			let c = positions[face.c];
			int column = i / 2 % (Columns - 1);
			bool stripe = column == 1 || column == Columns - 3;
			float tilt = Math.Clamp(Math.Abs((b - a).Normalized.y) * 0.2f + Math.Abs((c - b).Normalized.y) * 0.16f, 0, 1);
			Color fabric = stripe ? .((uint8)(182 - 85 * tilt), (uint8)(223 - 70 * tilt), (uint8)(218 - 62 * tilt), 255)
				: .((uint8)(37 - 32 * tilt), (uint8)(150 - 102 * tilt), (uint8)(156 - 86 * tilt), 255);
			if (Vector2D.Cross(b - a, c - a) > 0)
				DrawTriangle(ToScreen(a), ToScreen(b), ToScreen(c), fabric);
			else
				DrawTriangle(ToScreen(a), ToScreen(c), ToScreen(b), fabric);

			if (showMesh)
				DrawTriangleLines(ToScreen(a), ToScreen(b), ToScreen(c), .(26, 79, 87, 160));
		}

		let hem = Color(22, 80, 90, 255);
		for (int column < Columns - 1)
		{
			Line(positions[column], positions[column + 1], hem);
			int bottom = (Rows - 1) * Columns + column;
			Line(positions[bottom], positions[bottom + 1], hem);
		}
		for (int row < Rows - 1)
		{
			int left = row * Columns;
			Line(positions[left], positions[left + Columns], hem);
			int right = left + Columns - 1;
			Line(positions[right], positions[right + Columns], hem);
		}

		if (hung)
		{
			DrawCircleV(ToScreen(positions[LeftPin]), 5, GOLD);
			DrawCircleV(ToScreen(positions[RightPin]), 5, GOLD);
		}
		if (GrabbedVertex >= 0)
			DrawCircleLinesV(ToScreen(positions[GrabbedVertex]), 9, GOLD);
	}
}
