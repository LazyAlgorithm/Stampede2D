using System;
using System.Collections;
using RaylibBeef;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Joints;

namespace Example;

using static RaylibBeef.Raylib;

// Draws every active joint of the scene on top of the shape visualizers: anchor
// points, joint lines (springs as zigzags), slider/wheel axes, revolute/rotary
// limit arcs, motor arrows, reaction-force vectors and a short flash at every
// break. Toggled with [J] from the interactive scene.
public class JointVisualizer
{
	private struct BreakFlash
	{
		public Vector2D position;
		public float age;
	}

	private const float PixelsPerMeter = Visualizer.PixelsPerMeter;
	private const float AnchorRadius = 3.5f;
	private const float ReactionScale = 0.012f;
	private const float MaxReactionLength = 1.1f;
	private const float FlashDuration = 0.8f;

	private PhysicsWorld world;
	private int32 screenHeight;
	private bool visible = true;
	private List<BreakFlash> breakFlashes = new .() ~ delete _;
	private int lastBreakCount = 0;

	public this(PhysicsWorld world, int32 screenHeight)
	{
		this.world = world;
		this.screenHeight = screenHeight;
	}

	public bool Visible => visible;

	public void Toggle()
	{
		visible = !visible;
	}

	public void Draw(float alpha)
	{
		if (visible)
		{
			int slotCount = world.GetJointSlotCount();
			for (int slot = 0; slot < slotCount; slot++)
			{
				JointId id = world.GetJointIdAtSlot(slot);
				if (!id.IsValid)
					continue;

				JointMeta meta;
				if (!world.TryGetJointMeta(id, out meta))
					continue;

				DrawJoint(id, meta);
			}
		}

		UpdateBreakFlashes();
		DrawBreakFlashes();
	}

	private void DrawJoint(JointId id, JointMeta meta)
	{
		Color color = TypeColor(meta.type);

		Vector2D anchorA;
		Vector2D anchorB;
		bool hasAnchors = world.TryGetJointWorldAnchors(id, out anchorA, out anchorB);
		if (!hasAnchors)
		{
			if (!world.TryGetPosition(meta.bodyA, out anchorA))
				return;

			if (meta.bodyB.IsValid)
				world.TryGetPosition(meta.bodyB, out anchorB);
			else
				anchorB = anchorA;
		}

		switch (meta.type)
		{
		case .Pulley:
			DrawPulley(id, meta, anchorA, anchorB, color);
		case .Groove:
			DrawGroove(id, meta, color);
		default:
			if (meta.flags.HasFlag(.UseSpring))
				DrawSpringLine(ToScreen(anchorA), ToScreen(anchorB), color);
			else
				DrawLineEx(ToScreen(anchorA), ToScreen(anchorB), 2.0f, color);

			DrawAnchors(anchorA, anchorB, meta);
		}

		if (meta.type == .Prismatic || meta.type == .Wheel)
			DrawSliderAxis(id, meta, anchorA, color);

		if (meta.type == .Revolute)
			DrawRevoluteDetails(id, meta, color);
		else if (meta.type == .Prismatic)
			DrawPrismaticLimits(id, meta, anchorA, color);
		else if (meta.type == .RotaryLimit)
			DrawAuxLimits(id, meta, color);
		else if (meta.type == .Ratchet)
			DrawRatchet(id, meta, color);
		else if (meta.type == .Gear)
			DrawGear(id, meta, color);

		if (meta.flags.HasFlag(.EnableMotor))
			DrawMotor(id, meta, anchorA, color);

		DrawReaction(id, meta, anchorA, anchorB);
	}

	private void DrawAnchors(Vector2D anchorA, Vector2D anchorB, JointMeta meta)
	{
		Vector2 screenA = ToScreen(anchorA);
		Vector2 screenB = ToScreen(anchorB);

		DrawCircleV(screenA, AnchorRadius, .(255, 230, 120, 240));

		if (!meta.bodyB.IsValid)
			DrawRectangle((int32)screenB.x - 4, (int32)screenB.y - 4, 8, 8, .(120, 230, 255, 240));
		else
			DrawCircleV(screenB, AnchorRadius, .(120, 230, 255, 240));
	}

	private void DrawSliderAxis(JointId id, JointMeta meta, Vector2D anchorA, Color color)
	{
		Vector2D localAxis;
		if (meta.type == .Prismatic)
		{
			PrismaticJoint joint;
			if (!world.TryGetPrismaticJoint(id, out joint))
				return;
			localAxis = joint.localAxisA;
		}
		else
		{
			WheelJoint joint;
			if (!world.TryGetWheelJoint(id, out joint))
				return;
			localAxis = joint.localAxisA;
		}

		float rotation;
		if (!world.TryGetRotation(meta.bodyA, out rotation))
			return;

		Vector2D axis = localAxis.Rotate(rotation);
		Vector2D normal = axis.Perp;
		Vector2 start = ToScreen(anchorA - axis * 0.75f);
		Vector2 end = ToScreen(anchorA + axis * 0.75f);
		DrawLineEx(start, end, 1.5f, Fade(color, 0.7f));
		DrawLineEx(ToScreen(anchorA - normal * 0.12f), ToScreen(anchorA + normal * 0.12f), 2.0f, color);
	}

	private void DrawRevoluteDetails(JointId id, JointMeta meta, Color color)
	{
		RevoluteJoint joint;
		if (!world.TryGetRevoluteJoint(id, out joint))
			return;

		Vector2D anchorA;
		Vector2D anchorB;
		if (!world.TryGetJointWorldAnchors(id, out anchorA, out anchorB))
			return;

		Vector2 center = ToScreen(anchorA);
		DrawCircleLinesV(center, 0.14f * PixelsPerMeter, color);

		if (!meta.flags.HasFlag(.EnableLimit))
			return;

		float rotation;
		if (!world.TryGetRotation(meta.bodyA, out rotation))
			return;

		bool worldAnchored = !meta.bodyB.IsValid;
		DrawLimitArc(center, rotation, joint.referenceAngle, joint.lowerAngle, joint.upperAngle, worldAnchored, color);
	}

	private void DrawPrismaticLimits(JointId id, JointMeta meta, Vector2D anchorA, Color color)
	{
		if (!meta.flags.HasFlag(.EnableLimit))
			return;

		PrismaticJoint joint;
		if (!world.TryGetPrismaticJoint(id, out joint))
			return;

		float rotation;
		if (!world.TryGetRotation(meta.bodyA, out rotation))
			return;

		Vector2D axis = joint.localAxisA.Rotate(rotation);
		Vector2D normal = axis.Perp;

		Vector2D lower = anchorA + axis * joint.lowerTranslation;
		Vector2D upper = anchorA + axis * joint.upperTranslation;
		DrawLineEx(ToScreen(lower - normal * 0.16f), ToScreen(lower + normal * 0.16f), 2.0f, color);
		DrawLineEx(ToScreen(upper - normal * 0.16f), ToScreen(upper + normal * 0.16f), 2.0f, color);
	}

	private void DrawAuxLimits(JointId id, JointMeta meta, Color color)
	{
		if (!meta.flags.HasFlag(.EnableLimit))
			return;

		AuxJoint joint;
		if (!world.TryGetAuxJoint(id, out joint))
			return;

		Vector2D centerWorld;
		if (!world.TryGetPosition(meta.bodyA, out centerWorld))
			return;

		if (meta.bodyB.IsValid)
		{
			Vector2D bodyB;
			if (world.TryGetPosition(meta.bodyB, out bodyB))
				centerWorld = (centerWorld + bodyB) * 0.5f;
		}

		float rotation = 0.0f;
		world.TryGetRotation(meta.bodyA, out rotation);

		bool worldAnchored = !meta.bodyB.IsValid;
		DrawLimitArc(ToScreen(centerWorld), rotation, joint.referenceAngle, joint.lowerAngle, joint.upperAngle, worldAnchored, color);
	}

	private void DrawLimitArc(Vector2 center, float rotationA, float referenceAngle, float lowerAngle, float upperAngle, bool worldAnchored, Color color)
	{
		float baseAngle = worldAnchored ? 0.0f : rotationA;
		float startWorld = baseAngle + referenceAngle + lowerAngle;
		float endWorld = baseAngle + referenceAngle + upperAngle;

		// World angles are CCW and y-up; Raylib's screen angles are clockwise and
		// y-down, so both bounds negate and the order flips.
		float startScreen = -endWorld * RAD2DEG;
		float endScreen = -startWorld * RAD2DEG;

		DrawRingLines(center, 0.22f * PixelsPerMeter, 0.29f * PixelsPerMeter, startScreen, endScreen, 20, color);
	}

	private void DrawRatchet(JointId id, JointMeta meta, Color color)
	{
		Vector2D bodyA;
		if (!world.TryGetPosition(meta.bodyA, out bodyA))
			return;

		Vector2D center = bodyA;
		if (meta.bodyB.IsValid)
		{
			Vector2D bodyB;
			if (world.TryGetPosition(meta.bodyB, out bodyB))
				center = (bodyA + bodyB) * 0.5f;
		}

		DrawMotorArrow(ToScreen(center), 1.0f, color);
	}

	private void DrawGear(JointId id, JointMeta meta, Color color)
	{
		GearJoint joint;
		if (!world.TryGetGearJoint(id, out joint))
			return;

		Vector2D bodyA;
		Vector2D bodyB;
		if (!world.TryGetPosition(meta.bodyA, out bodyA))
			return;
		if (!world.TryGetPosition(meta.bodyB, out bodyB))
			return;

		DrawCircleV(ToScreen(bodyA), 5.0f, color);
		DrawCircleV(ToScreen(bodyB), 5.0f, color);

		Vector2 middle = ToScreen((bodyA + bodyB) * 0.5f);
		DrawText(scope $"gear x{joint.ratio}", (int32)middle.x + 8, (int32)middle.y - 20, 16, color);
	}

	private void DrawPulley(JointId id, JointMeta meta, Vector2D anchorA, Vector2D anchorB, Color color)
	{
		PulleyJoint joint;
		if (!world.TryGetPulleyJoint(id, out joint))
			return;

		Vector2 groundA = ToScreen(joint.groundAnchorA);
		Vector2 groundB = ToScreen(joint.groundAnchorB);
		DrawLineEx(groundA, ToScreen(anchorA), 2.0f, color);
		DrawLineEx(groundB, ToScreen(anchorB), 2.0f, color);
		DrawLineEx(groundA, groundB, 1.5f, Fade(color, 0.6f));
		DrawCircleV(groundA, 5.0f, color);
		DrawCircleV(groundB, 5.0f, color);

		Vector2 middle = ToScreen((joint.groundAnchorA + joint.groundAnchorB) * 0.5f);
		DrawText(scope $"pulley x{joint.ratio}", (int32)middle.x - 44, (int32)middle.y - 22, 16, color);

		DrawAnchors(anchorA, anchorB, meta);
	}

	private void DrawGroove(JointId id, JointMeta meta, Color color)
	{
		GrooveJoint joint;
		if (!world.TryGetGrooveJoint(id, out joint))
			return;

		Vector2D positionA;
		if (!world.TryGetPosition(meta.bodyA, out positionA))
			return;

		float rotation;
		if (!world.TryGetRotation(meta.bodyA, out rotation))
			return;

		Vector2D grooveStart = positionA + joint.localAnchorA.Rotate(rotation);
		Vector2D grooveEnd = positionA + joint.localGrooveB.Rotate(rotation);
		Vector2D axis = (grooveEnd - grooveStart).Normalized;
		Vector2D normal = axis.Perp;

		DrawLineEx(ToScreen(grooveStart), ToScreen(grooveEnd), 3.0f, Fade(color, 0.7f));
		DrawLineEx(ToScreen(grooveStart - normal * 0.14f), ToScreen(grooveStart + normal * 0.14f), 2.0f, color);
		DrawLineEx(ToScreen(grooveEnd - normal * 0.14f), ToScreen(grooveEnd + normal * 0.14f), 2.0f, color);

		Vector2D anchorA;
		Vector2D anchorB;
		if (world.TryGetJointWorldAnchors(id, out anchorA, out anchorB))
		{
			DrawLineEx(ToScreen(grooveStart), ToScreen(anchorB), 1.5f, Fade(color, 0.8f));
			DrawAnchors(grooveStart, anchorB, meta);
		}
	}

	private void DrawMotor(JointId id, JointMeta meta, Vector2D anchorA, Color color)
	{
		if (meta.type == .Revolute)
		{
			RevoluteJoint joint;
			if (world.TryGetRevoluteJoint(id, out joint))
				DrawMotorArrow(ToScreen(anchorA), joint.motorSpeed, color);
		}
		else if (meta.type == .Wheel)
		{
			WheelJoint joint;
			if (world.TryGetWheelJoint(id, out joint))
				DrawMotorArrow(ToScreen(anchorA), joint.motorSpeed, color);
		}
		else if (meta.type == .Prismatic)
		{
			PrismaticJoint joint;
			if (!world.TryGetPrismaticJoint(id, out joint))
				return;

			float rotation;
			if (!world.TryGetRotation(meta.bodyA, out rotation))
				return;

			Vector2D axis = joint.localAxisA.Rotate(rotation);
			float direction = joint.motorSpeed >= 0.0f ? 1.0f : -1.0f;
			DrawWorldArrow(anchorA, anchorA + axis * (0.5f * direction), color);
		}
		else if (meta.type == .SimpleMotor)
		{
			AuxJoint joint;
			if (world.TryGetAuxJoint(id, out joint))
				DrawMotorArrow(ToScreen(anchorA), joint.motorSpeed, color);
		}
	}

	private void DrawMotorArrow(Vector2 center, float speed, Color color)
	{
		float radius = 0.32f * PixelsPerMeter;
		float startAngle = speed >= 0.0f ? -45.0f : 45.0f;
		float endAngle = speed >= 0.0f ? 45.0f : -45.0f;
		DrawRingLines(center, radius - 5.0f, radius + 5.0f, Math.Min(startAngle, endAngle), Math.Max(startAngle, endAngle), 16, color);

		float tipAngle = endAngle * DEG2RAD;
		Vector2 tip = .(center.x + Math.Cos(tipAngle) * radius, center.y + Math.Sin(tipAngle) * radius);
		Vector2 tangent = speed >= 0.0f
			? .(-Math.Sin(tipAngle), Math.Cos(tipAngle))
			: .(Math.Sin(tipAngle), -Math.Cos(tipAngle));
		Vector2 normal = .(-tangent.y, tangent.x);
		Vector2 tail = .(tip.x - tangent.x * 10.0f, tip.y - tangent.y * 10.0f);
		DrawTriangle(tip, .(tail.x + normal.x * 5.0f, tail.y + normal.y * 5.0f), .(tail.x - normal.x * 5.0f, tail.y - normal.y * 5.0f), color);
	}

	private void DrawReaction(JointId id, JointMeta meta, Vector2D anchorA, Vector2D anchorB)
	{
		float force;
		float torque;
		if (!world.TryGetJointReaction(id, out force, out torque))
			return;

		if (force < 2.0f)
			return;

		Vector2D direction = anchorB - anchorA;
		float directionLength = direction.Length;
		if (directionLength < 0.02f)
		{
			Vector2D bodyB;
			if (meta.bodyB.IsValid && world.TryGetPosition(meta.bodyB, out bodyB))
				direction = bodyB - anchorA;
			else
				direction = .(0.0f, 1.0f);

			directionLength = direction.Length;
			if (directionLength < 0.001f)
				return;
		}

		float magnitude = Math.Min(force * ReactionScale, MaxReactionLength);
		Vector2D unit = direction / directionLength;
		Vector2D middle = (anchorA + anchorB) * 0.5f;
		Vector2 start = ToScreen(middle - unit * (magnitude * 0.5f));
		Vector2 end = ToScreen(middle + unit * (magnitude * 0.5f));

		Color reactionColor = .(255, 90, 70, 230);
		DrawLineEx(start, end, 2.5f, reactionColor);

		Vector2 delta = .(end.x - start.x, end.y - start.y);
		float length = (float)Math.Sqrt(delta.x * delta.x + delta.y * delta.y);
		if (length < 0.001f)
			return;

		Vector2 unitScreen = .(delta.x / length, delta.y / length);
		Vector2 side = .(-unitScreen.y, unitScreen.x);
		Vector2 tail = .(end.x - unitScreen.x * 9.0f, end.y - unitScreen.y * 9.0f);
		DrawTriangle(end, .(tail.x + side.x * 4.5f, tail.y + side.y * 4.5f), .(tail.x - side.x * 4.5f, tail.y - side.y * 4.5f), reactionColor);
	}

	private void DrawWorldArrow(Vector2D from, Vector2D to, Color color)
	{
		Vector2 start = ToScreen(from);
		Vector2 end = ToScreen(to);
		DrawLineEx(start, end, 2.0f, color);

		Vector2 delta = .(end.x - start.x, end.y - start.y);
		float length = (float)Math.Sqrt(delta.x * delta.x + delta.y * delta.y);
		if (length < 0.001f)
			return;

		Vector2 unit = .(delta.x / length, delta.y / length);
		Vector2 side = .(-unit.y, unit.x);
		Vector2 tail = .(end.x - unit.x * 9.0f, end.y - unit.y * 9.0f);
		DrawTriangle(end, .(tail.x + side.x * 4.5f, tail.y + side.y * 4.5f), .(tail.x - side.x * 4.5f, tail.y - side.y * 4.5f), color);
	}

	private void DrawSpringLine(Vector2 start, Vector2 end, Color color)
	{
		Vector2 delta = .(end.x - start.x, end.y - start.y);
		float length = (float)Math.Sqrt(delta.x * delta.x + delta.y * delta.y);
		if (length < 1.0f)
			return;

		Vector2 unit = .(delta.x / length, delta.y / length);
		Vector2 side = .(-unit.y, unit.x);
		float amplitude = Math.Min(6.0f, length * 0.12f);
		int segments = Math.Max(8, (int32)(length / 10.0f));
		Vector2 previous = start;

		for (int i = 1; i <= segments; i++)
		{
			float t = (float)i / (float)segments;
			Vector2 point = .(start.x + delta.x * t, start.y + delta.y * t);
			if (i != segments)
			{
				float zig = ((i & 1) == 0) ? amplitude : -amplitude;
				point.x += side.x * zig;
				point.y += side.y * zig;
			}

			DrawLineEx(previous, point, 1.5f, color);
			previous = point;
		}
	}

	private void UpdateBreakFlashes()
	{
		int totalBreaks = world.GetTotalJointBreakCount();
		int newBreaks = totalBreaks - lastBreakCount;
		lastBreakCount = totalBreaks;

		if (newBreaks > 0)
		{
			int eventCount = world.GetJointBreakEventCount();
			for (int i = 0; i < eventCount && i < newBreaks; i++)
			{
				JointBreakEvent breakEvent;
				if (!world.TryGetJointBreakEvent(i, out breakEvent))
					continue;

				Vector2D position = .Zero;
				Vector2D other;
				if (world.TryGetJointWorldAnchors(breakEvent.joint, out position, out other))
					position = (position + other) * 0.5f;
				else
				{
					JointMeta meta;
					if (world.TryGetJointMeta(breakEvent.joint, out meta))
						world.TryGetPosition(meta.bodyA, out position);
				}

				BreakFlash flash = .();
				flash.position = position;
				flash.age = 0.0f;
				breakFlashes.Add(flash);
			}
		}

		float deltaTime = GetFrameTime();
		for (int i = breakFlashes.Count - 1; i >= 0; i--)
		{
			breakFlashes[i].age += deltaTime;
			if (breakFlashes[i].age >= FlashDuration)
				breakFlashes.RemoveAt(i);
		}
	}

	private void DrawBreakFlashes()
	{
		for (int i = 0; i < breakFlashes.Count; i++)
		{
			BreakFlash flash = breakFlashes[i];
			float progress = flash.age / FlashDuration;
			Vector2 center = ToScreen(flash.position);
			float radius = 12.0f + 90.0f * progress;

			DrawCircleLinesV(center, radius, Fade(ORANGE, 1.0f - progress));
			DrawCircleLinesV(center, radius * 0.55f, Fade(RED, (1.0f - progress) * 0.8f));
			DrawText("BREAK", (int32)center.x - 26, (int32)center.y - 10, 18, Fade(ORANGE, 1.0f - progress));
		}
	}

	private Vector2 ToScreen(Vector2D worldPosition)
	{
		return .(worldPosition.x * PixelsPerMeter, screenHeight - worldPosition.y * PixelsPerMeter);
	}

	private static Color TypeColor(JointType type)
	{
		switch (type)
		{
		case .Distance: return .(255, 120, 190, 235);
		case .Revolute: return .(255, 210, 60, 245);
		case .Prismatic: return .(70, 220, 230, 245);
		case .Wheel: return .(90, 220, 120, 245);
		case .Weld: return .(255, 140, 60, 245);
		case .Friction: return .(190, 120, 255, 245);
		case .Mouse: return WHITE;
		case .Pulley: return GOLD;
		case .Gear: return LIME;
		case .Motor: return RED;
		case .Groove: return SKYBLUE;
		case .Ratchet: return MAGENTA;
		case .RotaryLimit: return .(255, 170, 210, 245);
		case .DampedRotarySpring: return .(240, 160, 220, 245);
		case .SimpleMotor: return .(255, 90, 90, 245);
		case .Generic: return .(180, 200, 230, 245);
		default: return GRAY;
		}
	}
}
