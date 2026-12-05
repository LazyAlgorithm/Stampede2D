using System;
using System.Collections;
using RaylibBeef;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Globals;
using Stampede2D.Joints;
using static RaylibBeef.Raylib;

namespace Example;

// One interactive scene per feature. Scenes read input only through Press and the
// held-input fields, and call raylib only from Draw/Interact, so --test-showcase
// drives them headless.
public abstract class ShowcaseScene
{
	public const int32 ScreenWidth = 1500;
	public const int32 ScreenHeight = 900;
	protected const float Scale = Visualizer.PixelsPerMeter;
	protected const float Dt = PhysicsSettings.DeltaTime;

	public PhysicsWorld world = new .(0) ~ delete _;

	// Held input, refreshed every frame.
	public Vector2D mouse = .Zero;
	public float move = 0.0f;
	public bool rewind = false;

	protected Vector2D camera = .Zero;
	protected float viewScale = Scale;
	private List<DebugLine2D> lines = new .() ~ delete _;

	public abstract StringView Name { get; }
	public abstract StringView Help { get; }

	// key is the raylib key code: ' ', 'A'-'Z' or '0'-'9'.
	public virtual void Press(char8 key) {}
	public virtual void Tick() => world.Step();
	public virtual void Status(String output) {}
	// Extra raylib-only input.
	public virtual void Interact() {}
	public virtual void Draw(float alpha) => DrawLines(.Shapes, DARKGRAY);

	public int LineCount(DebugLineMode mode) => world.DebugLines(mode, default);

	protected Rigidbody Block(float x, float y, float width, float height, float friction = 0.6f)
	{
		Rigidbody body = world.AddBody(.(x, y), 1.0f, true);
		body.AddBoxShape(width, height, 0.1f, friction);
		return body;
	}

	protected Rigidbody Crate(float x, float y, float size = 0.8f, float mass = 1.0f)
	{
		Rigidbody body = world.AddBody(.(x, y), mass);
		body.AddBoxShape(size, size, 0.1f, 0.6f);
		return body;
	}

	protected Rigidbody Ball(float x, float y, float radius = 0.4f, float restitution = 0.4f)
	{
		Rigidbody body = world.AddBody(.(x, y), 1.0f);
		body.SetCircleShape(radius, restitution, 0.5f);
		return body;
	}

	public Vector2D PositionOf(BodyId id)
	{
		Vector2D position;
		world.TryGetPosition(id, out position);
		return position;
	}

	protected void Teleport(BodyId id, Vector2D position, Vector2D velocity = .Zero)
	{
		world.SetPosition(id, position);
		world.SetVelocity(id, velocity);
		world.WakeBody(id);
	}

	protected Vector2 ToScreen(Vector2D point) => .((point.x - camera.x) * viewScale, ScreenHeight - (point.y - camera.y) * viewScale);

	public Vector2D ToWorld(float x, float y) => .(x / viewScale + camera.x, (ScreenHeight - y) / viewScale + camera.y);

	protected void Line(Vector2D a, Vector2D b, Color color) => DrawLineV(ToScreen(a), ToScreen(b), color);

	protected void DrawLines(DebugLineMode mode, Color color)
	{
		int count = world.DebugLines(mode, .(lines.Ptr, lines.Count));
		if (count > lines.Count)
		{
			lines.Count = count;
			count = world.DebugLines(mode, .(lines.Ptr, lines.Count));
		}
		for (int i < count)
			Line(lines[i].a, lines[i].b, color);
	}
}

public class PlatformScene : ShowcaseScene
{
	public BodyId lift;
	public BodyId shuttle;
	public BodyId rider;
	private bool paused = false;
	private int32 time = 0;
	private bool snap = false;
	private BodyId liftCrate;
	public CharacterController2D character = .();
	private float fall = 0.0f;

	public this()
	{
		character.snapToPlatform = false;
		character.position = .(18.5f, 6.1f);
		Block(15, 0.5f, 30, 1);
		lift = Block(5, 3, 3, 0.4f, 0.9f).id;
		shuttle = Block(17, 5, 4, 0.4f, 0.9f).id;
		world.SetMotion(lift, .Kinematic);
		world.SetMotion(shuttle, .Kinematic);
		liftCrate = Crate(5, 3.7f).id;
		rider = Crate(17, 5.7f).id;
	}

	public override StringView Name => "Kinematic platforms";
	public override StringView Help => "[Space] pause the platforms  [S] snap to platform  [A/D or arrows] run";

	public override void Press(char8 key)
	{
		if (key == ' ')
			paused = !paused;
		if (key == 'S')
		{
			snap = !snap;
			character.snapToPlatform = snap;
			world.SetSnapToPlatform(rider, snap);
			world.SetSnapToPlatform(liftCrate, snap);
			world.WakeBody(rider);
			world.WakeBody(liftCrate);
		}
	}

	public override void Status(String output) => output.AppendF($"snap to platform {snap}");

	public override void Draw(float alpha)
	{
		base.Draw(alpha);
		Vector2D half = .(0, character.halfLength);
		DrawCircleLinesV(ToScreen(character.position + half), character.radius * Scale, DARKGREEN);
		DrawCircleLinesV(ToScreen(character.position - half), character.radius * Scale, DARKGREEN);
		for (float side in float[2](-character.radius, character.radius))
			Line(character.position + half + .(side, 0), character.position - half + .(side, 0), DARKGREEN);
	}

	public override void Tick()
	{
		if (!paused)
		{
			time++;
			float phase = time * Dt * 0.8f;
			world.SetKinematicTarget(lift, .(5, 3 + 2 * PhysicsMath.Sin(phase)), 0);
			world.SetKinematicTarget(shuttle, .(17 + 5 * PhysicsMath.Sin(phase), 5), 0);
		}
		world.Step();
		if (character.grounded && fall <= 0.0f)
			fall = 0.0f;
		fall -= 9.81f * Dt;
		character.Move(world, .(move * 4.0f, fall), Dt);
	}
}

public class OneWayScene : ShowcaseScene
{
	public BodyId jumper;
	public BodyId cargo;
	private ShapeId ledge;
	private ShapeId conveyor;
	private bool oneWay = true;
	private float speed = 2.0f;

	public this()
	{
		Block(15, 0.5f, 30, 1);
		Rigidbody ledgeBody = world.AddBody(.(6, 5), 1.0f, true);
		ledge = ledgeBody.AddBoxShape(5, 0.3f, 0.1f, 0.6f);
		world.SetShapeOneWay(ledge, .(0, 1));
		jumper = Ball(6, 2).id;
		world.SetVelocity(jumper, .(0, 10));

		Rigidbody belt = world.AddBody(.(19, 3), 1.0f, true);
		conveyor = belt.AddBoxShape(10, 0.4f, 0.1f, 0.8f);
		world.SetShapeSurfaceVelocity(conveyor, speed);
		cargo = Crate(15, 3.7f).id;
		Crate(18, 3.7f);
		Crate(21, 3.7f);
	}

	public override StringView Name => "One-way platform and conveyor";
	public override StringView Help => "[Space] relaunch ball  [O] toggle one-way  [C] reverse conveyor";

	public override void Press(char8 key)
	{
		if (key == ' ')
			Teleport(jumper, .(6, 2), .(0, 10));
		if (key == 'O')
		{
			oneWay = !oneWay;
			world.SetShapeOneWay(ledge, oneWay ? .(0, 1) : .Zero);
		}
		if (key == 'C')
		{
			speed = -speed;
			world.SetShapeSurfaceVelocity(conveyor, speed);
		}
	}

	public override void Tick()
	{
		// Recycle whatever rode off either end.
		for (int slot < world.GetBodySlotCount())
		{
			BodyId id = world.GetBodyIdAtSlot(slot);
			if (!id.IsValid || world.IsStatic(id) || id == jumper)
				continue;
			Vector2D position = PositionOf(id);
			if (position.y < 2.0f)
				Teleport(id, .(speed > 0 ? 15.0f : 23.0f, 4.5f));
		}
		world.Step();
	}

	public override void Status(String output) => output.AppendF($"one-way {oneWay}   conveyor {speed} m/s");
}

public class CharacterScene : ShowcaseScene
{
	public CharacterController2D character = .();
	private float fall = 0.0f;
	private bool jump = false;

	public this()
	{
		Block(15, 0.5f, 30, 1);
		Ramp(8, 5, 2.887f);	// 30 degrees: walkable
		Block(15, 2.3865f, 4, 3.0f);
		Ramp(26, 2, 3.464f);	// 60 degrees: too steep
		Block(4, 1.1f, 1, 0.2f);	// step
		Crate(20, 1.5f, 1.0f, 20.0f);
		character.position = .(2, 1.81f);
	}

	private void Ramp(float x, float run, float height)
	{
		Rigidbody body = world.AddBody(.(x, 1), 1.0f, true);
		Vector2D[3] corners = .(.(0, 0), .(run, 0), .(run, height));
		body.AddPolygonShape(Span<Vector2D>(&corners[0], 3));
	}

	public override StringView Name => "Character controller";
	public override StringView Help => "[A/D or arrows] run  [Space] jump  (30 degree ramp walkable, 60 degree not)";

	public override void Press(char8 key)
	{
		if (key == ' ')
			jump = true;
	}

	public override void Tick()
	{
		world.Step();
		if ((character.grounded && fall <= 0.0f) || (character.onCeiling && fall > 0.0f))
			fall = 0.0f;
		if (jump && character.grounded)
			fall = 6.0f;
		jump = false;
		fall -= 9.81f * Dt;
		character.Move(world, .(move * 4.0f, fall), Dt);
	}

	public override void Status(String output) => output.AppendF($"grounded {character.grounded}   wall {character.onWall}");

	public override void Draw(float alpha)
	{
		base.Draw(alpha);
		Color color = character.grounded ? DARKGREEN : ORANGE;
		float radius = character.radius;
		Vector2D half = .(0, character.halfLength);
		DrawCircleLinesV(ToScreen(character.position + half), radius * Scale, color);
		DrawCircleLinesV(ToScreen(character.position - half), radius * Scale, color);
		for (float side in float[2](-radius, radius))
			Line(character.position + half + .(side, 0), character.position - half + .(side, 0), color);
	}
}

public class FluidWindScene : ShowcaseScene
{
	public BodyId floater;
	public BodyId drifter;
	private ShapeId windShape;
	private bool windOn = true;

	public this()
	{
		Block(15, 0.5f, 30, 1);
		Block(2.75f, 3, 0.5f, 4);
		Block(13.25f, 3, 0.5f, 4);
		Rigidbody water = world.AddBody(.(8, 3), 1.0f, true);
		ShapeId waterShape = water.AddBoxShape(10, 4);
		world.SetShapeSensor(waterShape, true);
		world.SetShapeEffector(waterShape, .Fluid(1.0f, 1.5f, 0.5f));
		floater = Crate(6, 7, 1.0f, 0.5f).id;
		Crate(9, 8, 1.0f, 0.8f);
		Crate(11, 6, 0.6f, 1.0f);	// denser than the water: sinks

		Rigidbody wind = world.AddBody(.(20, 6), 1.0f, true);
		windShape = wind.AddBoxShape(8, 10);
		world.SetShapeSensor(windShape, true);
		world.SetShapeEffector(windShape, .Wind(.(5, 0)));
		drifter = Ball(18, 10).id;
	}

	public override StringView Name => "Buoyancy pool and wind";
	public override StringView Help => "[Space] drop again  [W] toggle wind";

	public override void Press(char8 key)
	{
		if (key == ' ')
		{
			Teleport(floater, .(6, 7));
			Teleport(drifter, .(18, 10));
		}
		if (key == 'W')
		{
			windOn = !windOn;
			world.SetShapeEffector(windShape, windOn ? .Wind(.(5, 0)) : .());
			world.WakeBody(drifter);
		}
	}

	public override void Status(String output) => output.AppendF($"wind {windOn}");
}

public class QueryScene : ShowcaseScene
{
	private const int MaxHits = 32;
	private static readonly Vector2D Origin = .(15, 9);
	private static readonly StringView[4] Modes = .("closest ray", "all ray hits", "circle cast", "box cast");

	public RayHit[MaxHits] hits;
	public int hitCount = 0;
	private int32 mode = 0;

	public this()
	{
		world.gravity = .Zero;
		for (int i < 10)
		{
			float angle = i * PhysicsMath.Pi * 0.2f;
			Rigidbody body = world.AddBody(Origin + .(PhysicsMath.Cos(angle) * 9, PhysicsMath.Sin(angle) * 6), 1.0f, true);
			if (i % 3 == 0)
				body.AddCircleShape(1.0f);
			else if (i % 3 == 1)
				body.AddBoxShape(1.6f, 1.2f);
			else
				body.AddCapsuleShape(0.8f, 0.4f);
		}
		mouse = .(24, 9);
	}

	public override StringView Name => "Ray and shape casts";
	public override StringView Help => "move the mouse to aim  [Space] cycle cast type";

	public override void Press(char8 key)
	{
		if (key == ' ')
			mode = (mode + 1) % 4;
	}

	private ColliderDesc CastShape => mode == 2 ? .Circle(0.5f) : .Box(1.0f, 0.6f);

	public override void Tick()
	{
		world.Step();
		Vector2D direction = mouse - Origin;
		if (direction == .Zero)
			direction = .(1, 0);
		float distance = 14.0f;
		if (mode == 0)
			hitCount = world.Raycast(Origin, direction, distance, ref hits[0]);
		else if (mode == 1)
			hitCount = world.RaycastAll(Origin, direction, distance, .(&hits[0], MaxHits));
		else
			hitCount = world.QueryShape(CastShape, Origin, 0, direction, distance, .(&hits[0], MaxHits));
		hitCount = Math.Clamp(hitCount, 0, MaxHits);
	}

	public override void Status(String output) => output.AppendF($"{Modes[mode]}: {hitCount} hit(s)");

	public override void Draw(float alpha)
	{
		base.Draw(alpha);
		Vector2D direction = (mouse - Origin).Normalized;
		float reach = mode != 1 && hitCount > 0 ? hits[0].distance : 14.0f;
		Vector2D end = Origin + direction * reach;
		Line(Origin, end, BLUE);
		if (mode == 2)
			DrawCircleLinesV(ToScreen(end), 0.5f * Scale, BLUE);
		else if (mode == 3)
		{
			Vector2 corner = ToScreen(end + .(-0.5f, 0.3f));
			DrawRectangleLines((.)corner.x, (.)corner.y, (.)Scale, (.)(0.6f * Scale), BLUE);
		}
		for (int i < hitCount)
		{
			DrawCircleV(ToScreen(hits[i].point), 4, RED);
			Line(hits[i].point, hits[i].point + hits[i].normal * 0.6f, ORANGE);
		}
	}
}

public class TileScene : ShowcaseScene
{
	public const int Columns = 1000;
	public const int Rows = 100;
	private const int MaxBalls = 200;

	public List<BodyId> balls = new .() ~ delete _;

	public this()
	{
		world.broadphaseKind = .Tree;
		// One body per tile; the surface is at y = 2.
		for (int row < Rows)
			for (int column < Columns)
				Block(column + 0.5f, 1.5f - row, 1, 1);
		for (int i < 40)
			balls.Add(Ball(3 + i * 0.65f, 6 + (i % 4)).id);
	}

	public override StringView Name => "100 000-tile level";
	public override StringView Help => "[A/D or Left/Right, W/S] pan  [Space] drop a ball at the mouse";

	public override void Press(char8 key)
	{
		if (key == ' ' && balls.Count < MaxBalls)
			balls.Add(Ball(mouse.x, mouse.y).id);
		if (key == 'W')
			camera.y += 4;
		if (key == 'S')
			camera.y -= 4;
	}

	public override void Tick()
	{
		camera.x = Math.Clamp(camera.x + move * 20 * Dt, 0.0f, Columns - ScreenWidth / Scale);
		if (!Resting)
			world.Step();
	}

	// A step walks all 100 000 bodies, so a level with nothing moving is not stepped.
	public bool Resting
	{
		get
		{
			for (BodyId id in balls)
				if (!world.IsBodySleeping(id))
					return false;
			return true;
		}
	}

	public override void Status(String output) => output.AppendF($"{Columns * Rows} static tiles, {balls.Count} balls, camera x {(int)camera.x}");

	public override void Draw(float alpha)
	{
		// Only the visible tiles: DebugLines would emit all 100 000.
		int first = Math.Max((int)camera.x, 0);
		int last = Math.Min((int)(camera.x + ScreenWidth / Scale) + 1, Columns);
		for (int column = first; column < last; column++)
		{
			for (int row < Rows)
			{
				Vector2 corner = ToScreen(.(column, 2.0f - row));
				if (corner.y >= ScreenHeight)
					break;
				DrawRectangleLines((.)corner.x, (.)corner.y, (.)Scale, (.)Scale, GRAY);
			}
		}
		for (BodyId id in balls)
			DrawCircleLinesV(ToScreen(PositionOf(id)), 0.4f * Scale, MAROON);
	}
}

public class BulletScene : ShowcaseScene
{
	public BodyId bullet;
	public BodyId plate;
	private bool continuous = true;

	public this()
	{
		world.gravity = .Zero;
		// Dynamic: static walls are caught by speculative contacts even without CCD.
		Rigidbody target = world.AddBody(.(20, 9), 100.0f);
		target.linearDamping = 3.0f;
		target.AddBoxShape(0.05f, 4);
		plate = target.id;
		// Keep the bullet on screen.
		Block(1, 9, 0.5f, 8);
		Block(29, 9, 0.5f, 8);
		bullet = Ball(3, 9, 0.1f, 0.0f).id;
		Fire();
	}

	private void Fire()
	{
		world.SetContinuous(bullet, continuous);
		world.SetRotation(plate, 0);
		world.SetAngularVelocity(plate, 0);
		Teleport(plate, .(20, 9));
		Teleport(bullet, .(3, 9), .(200, 0));
	}

	public override StringView Name => "CCD bullet";
	public override StringView Help => "[Space] fire at the loose 5 cm plate  [C] toggle CCD and fire";

	public override void Press(char8 key)
	{
		if (key == 'C')
			continuous = !continuous;
		if (key == ' ' || key == 'C')
			Fire();
	}

	public override void Status(String output) => output.AppendF($"CCD {continuous}   bullet x {PositionOf(bullet).x:F1}");
}

public class MaterialScene : ShowcaseScene
{
	public const int Lanes = 4;
	private static readonly CombineRule[Lanes] Rules = .(.Average, .Minimum, .Multiply, .Maximum);
	private static readonly float[3] Values = .(0.9f, 0.5f, 0.1f);

	public BodyId[Lanes] balls;
	public BodyId[Lanes] sliders;
	private int32 value = 0;

	public this()
	{
		for (int i < Lanes)
		{
			float x = 4 + i * 7;
			Rigidbody floor = Block(x, 0.5f, 5, 1);
			world.SetBodyRestitution(floor.id, 0.2f);
			world.SetBodyRestitutionCombine(floor.id, Rules[i]);
			balls[i] = Ball(x, 6, 0.4f, Values[0]).id;

			Rigidbody ramp = world.AddBody(.(x, 10), 1.0f, true);
			ramp.rotation = 0.4f;
			ramp.AddBoxShape(5, 0.3f, 0.1f, 0.05f);
			world.SetBodyFrictionCombine(ramp.id, Rules[i]);
			sliders[i] = world.AddBody(SliderStart(i), 1.0f).id;
			world.SetRotation(sliders[i], 0.4f);
			world.AddBoxShape(sliders[i], 0.6f, 0.6f, 0.0f, Values[0]);
		}
	}

	private static Vector2D SliderStart(int lane) => .(4 + lane * 7 + 1.5f, 11.2f);

	public override StringView Name => "Material combine playground";
	public override StringView Help => "lanes: Average, Minimum, Multiply, Maximum  [Space] reset  [M] change the moving bodies' material";

	public override void Press(char8 key)
	{
		if (key == 'M')
			value = (value + 1) % 3;
		if (key != ' ' && key != 'M')
			return;
		for (int i < Lanes)
		{
			world.SetBodyRestitution(balls[i], Values[value]);
			world.SetBodyFriction(sliders[i], Values[value]);
			Teleport(balls[i], .(4 + i * 7, 6));
			world.SetRotation(sliders[i], 0.4f);
			world.SetAngularVelocity(sliders[i], 0);
			Teleport(sliders[i], SliderStart(i));
		}
	}

	public override void Status(String output) => output.AppendF($"ball restitution and slider friction {Values[value]}");

	public override void Draw(float alpha)
	{
		base.Draw(alpha);
		for (int i < Lanes)
		{
			Vector2 label = ToScreen(.(3 + i * 7, 8));
			DrawText(scope $"{Rules[i]}", (.)label.x, (.)label.y, 20, DARKGRAY);
		}
	}
}

public class RollbackScene : ShowcaseScene
{
	public SnapshotRing ring = new .(300) ~ delete _;
	private CommandLog log = new .() ~ delete _;
	private BodyId ball;
	// First tick whose input has not been generated yet.
	private uint64 liveTick = 0;
	private bool rewinding = false;

	public this()
	{
		Block(15, 0.5f, 30, 1);
		for (int i < 8)
			Crate(18, 1.5f + i * 0.85f);
		ball = Ball(6, 4, 0.6f).id;
		Rigidbody anchor = Block(10, 10, 0.2f, 0.2f);
		Rigidbody arm = world.AddBody(.(12, 10), 1.0f);
		arm.AddBoxShape(2, 0.3f);
		world.CreateHingeJoint(anchor.id, arm.id, .Zero, .(-2, 0));
		ring.Save(world);
	}

	public override StringView Name => "Rollback";
	public override StringView Help => "[Space] kick the ball  hold [R] to rewind; release to replay the same inputs";

	public override void Press(char8 key)
	{
		if (key == ' ' && world.TickCount >= liveTick)
			log.Queue(world, PhysicsCommand.ApplyImpulse(ball, .(6, 5)));
	}

	public override void Tick()
	{
		if (rewind)
		{
			if (world.TickCount > 0 && ring.Restore(world, world.TickCount - 1))
				rewinding = true;
			return;
		}
		if (rewinding)
		{
			rewinding = false;
			log.Replay(world, world.TickCount);
		}
		if (world.TickCount >= liveTick)
		{
			if (world.TickCount % 90 == 0)
			{
				float push = ((world.TickCount / 90) % 2) == 0 ? 5.0f : -5.0f;
				log.Queue(world, PhysicsCommand.ApplyImpulse(ball, .(push, 4)));
			}
			liveTick = world.TickCount + 1;
		}
		world.Step();
		ring.Save(world);
		log.DiscardBefore(ring.OldestTick);
	}

	public override void Status(String output)
	{
		StringView state = rewind ? "REWINDING" : world.TickCount < liveTick ? "REPLAYING" : "live";
		output.AppendF($"{state}   tick {world.TickCount}   history {ring.Count}/{ring.Capacity}   {ring.StoredBytes / 1024} KiB");
	}
}

public class DebugLineScene : ShowcaseScene
{
	public static readonly DebugLineMode[8] Modes = .(.Shapes, .Axes, .Joints, .Solver, .Contacts, .AABBs, .Tree, .Islands);
	private static readonly Color[8] Colors = .(DARKGRAY, DARKGREEN, BLUE, RED, ORANGE, LIME, SKYBLUE, VIOLET);

	private bool[8] shown = .(true, false, true, true, true, false, false, false);

	public this()
	{
		Block(15, 0.5f, 30, 1);
		for (int i < 6)
			Crate(6, 1.5f + i * 0.85f);
		for (int i < 5)
			Ball(10 + i * 0.5f, 3 + i);
		Rigidbody previous = Block(17, 9, 0.3f, 0.3f);
		for (int i < 6)
		{
			Rigidbody link = world.AddBody(.(17.5f + i, 9), 0.5f);
			link.AddBoxShape(0.9f, 0.2f);
			world.AddRevoluteJoint(previous.id, link.id, .(17.0f + i, 9));
			previous = link;
		}
	}

	public override StringView Name => "Debug-line overlay";
	public override StringView Help => "[1-8] Shapes Axes Joints Solver Contacts AABBs Tree Islands";

	public override void Press(char8 key)
	{
		if (key >= '1' && key <= '8')
			shown[key - '1'] = !shown[key - '1'];
	}

	public override void Draw(float alpha)
	{
		for (int i < 8)
			if (shown[i])
				DrawLines(Modes[i], Colors[i]);
	}
}
