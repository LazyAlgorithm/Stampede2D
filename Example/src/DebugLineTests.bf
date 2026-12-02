using System;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;
using Stampede2D.Joints;

namespace Example;

// P16a: debug line counts and geometry per mode bit.
public static class DebugLineTests
{
	private static int checks;
	private static int failures;
	private static DebugLine2D[1024] lines;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		Shapes();
		BodiesAndTree();
		Joints();
		ContactsAndIslands();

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

	private static bool Near(Vector2D a, Vector2D b) => (a - b).LengthSquared < 0.000001f;

	private static bool Has(int count, Vector2D a, Vector2D b)
	{
		for (int i = 0; i < Math.Min(count, lines.Count); i++)
		{
			if ((Near(lines[i].a, a) && Near(lines[i].b, b)) || (Near(lines[i].a, b) && Near(lines[i].b, a)))
				return true;
		}
		return false;
	}

	private static int Lines(PhysicsWorld world, DebugLineMode mode) => world.DebugLines(mode, .(&lines[0], lines.Count));

	private static PhysicsWorld NewWorld()
	{
		PhysicsWorld world = new .(0);
		world.gravity = .Zero;
		return world;
	}

	private static void Shapes()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		Check(Lines(world, (.)0x1FF) == 0, "empty world has no lines");

		BodyId body = world.CreateBody(.(2, 3), 1.0f, true);
		world.AddCircleShape(body, 0.5f);
		Check(Lines(world, .Shapes) == 16, "circle is 16 lines");
		Check(Near(lines[0].a, .(2.5f, 3)) && Near(lines[15].b, .(2.5f, 3)), "circle closes");

		world.AddBoxShape(body, 2, 1, 0.5f, 0.4f, .(4, 0));
		Check(Lines(world, .Shapes) == 20, "compound adds the box");
		Check(Has(20, .(5, 2.5f), .(7, 2.5f)), "box bottom edge, after the circle");

		world.AddCapsuleShape(body, 1.0f, 0.25f);
		Check(Lines(world, .Shapes) == 38, "capsule is 18 lines");
		Check(Has(38, .(1, 2.75f), .(3, 2.75f)) && Has(38, .(1, 3.25f), .(3, 3.25f)), "capsule sides");

		Check(Has(38, .(3.25f, 3), .(3 + 0.25f * Math.Cos(Math.PI_f / 8), 3 + 0.25f * Math.Sin(Math.PI_f / 8))), "capsule cap bulges outward");

		BodyId rounded = world.CreateBody(.(10, 0), 1.0f, true);
		Vector2D[4] square = .(.(-1, -1), .(1, -1), .(1, 1), .(-1, 1));
		PolygonShape polygon;
		Check(PolygonShape.TryCreate(.(&square[0], 4), out polygon, 0.5f, 0.4f, 0.2f), "rounded square");
		world.AddPolygonShape(rounded, polygon);
		Check(Lines(world, .Shapes) == 38 + 4 * 5, "rounded polygon: edge plus 4 corner lines per side");
		Check(Has(58, .(9, -1.2f), .(11, -1.2f)), "edge pushed out by the radius");
		bool outward = true;
		for (int i = 38; i < 58; i++)
		{
			float reach = Math.Max(Math.Abs(lines[i].a.x - 10), Math.Abs(lines[i].a.y));
			outward &= reach > 0.999f && reach < 1.201f;
		}
		Check(outward, "corner arcs stay outside the core");

		BodyId terrain = world.CreateBody(.(0, -5), 1.0f, true);
		Vector2D[3] path = .(.(0, 0), .(1, 0), .(1, 1));
		world.AddChainShape(terrain, .(&path[0], 3));
		Check(Lines(world, .Shapes) == 60, "open chain has count - 1 lines");
		Check(Has(60, .(0, -5), .(1, -5)) && Has(60, .(1, -5), .(1, -4)), "chain segments");
		world.AddSegmentShape(terrain, .(3, 0), .(4, 0));
		Check(Lines(world, .Shapes) == 61 && Has(61, .(3, -5), .(4, -5)), "segment");

		DebugLine2D[5] small = default;
		small[4].a = .(99, 99);
		Check(world.DebugLines(.Shapes, .(&small[0], 4)) == 61, "truncated call returns the total");
		Check(Near(small[0].a, lines[0].a) && Near(small[3].b, lines[3].b), "prefix written");
		Check(Near(small[4].a, .(99, 99)), "nothing past capacity");
		Check(world.DebugLines(.Shapes, .()) == 61, "empty span counts");
	}

	private static void BodiesAndTree()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId body = world.CreateBody(.(1, 1), 1.0f, true);
		world.AddBoxShape(body, 2, 2);
		world.AddCircleShape(world.CreateBody(.(8, 1)), 1.0f);

		Check(Lines(world, .Axes) == 4, "two axes per body");
		Check(Has(4, .(1, 1), .(1.5f, 1)) && Has(4, .(1, 1), .(1, 1.5f)), "axis geometry");
		Check(Lines(world, .AABBs) == 8, "one rectangle per body");
		Check(Has(8, .(0, 0), .(2, 0)) && Has(8, .(9, 2), .(7, 2)), "AABB geometry");
		Check(Lines(world, .Tree) == 8, "one leaf in each tree");
		Check(Lines(world, .Shapes | .Axes | .AABBs | .Tree) == 20 + 4 + 8 + 8, "bits add up");
		Check(lines[0].a.x < 3, "first body slot first");
		Check(Lines(world, .None) == 0, "no bits, no lines");

		world.AddCircleShape(world.CreateBody(.(15, 1)), 1.0f);
		Check(Lines(world, .Tree) == 4 * 4, "two dynamic leaves add a parent node");
	}

	private static void Joints()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId a = world.CreateBody(.(0, 0), 1.0f, true);
		BodyId b = world.CreateBody(.(2, 0));

		JointId joint = world.AddDistanceJoint(a, b, .(0, 1), .(2, 1));
		Check(Lines(world, .Joints) == 3, "distance: link and two arms");
		Check(Has(3, .(0, 1), .(2, 1)) && Has(3, .(0, 0), .(0, 1)) && Has(3, .(2, 0), .(2, 1)), "distance anchors");
		world.DestroyJoint(joint);

		joint = world.AddRevoluteJoint(a, b, .(1, 0));
		Check(Lines(world, .Joints) == 3, "unlimited hinge");
		world.SetJointLimits(joint, true, 0.0f, Math.PI_f * 0.5f);
		world.Step();
		Check(Lines(world, .Joints) == 5, "limited hinge adds two rays");
		Check(Has(5, .(1, 0), .(1.5f, 0)) && Has(5, .(1, 0), .(1, 0.5f)), "hinge limit rays");
		world.DestroyJoint(joint);

		joint = world.AddPrismaticJoint(a, b, .(1, 0), .(1, 0));
		Check(Lines(world, .Joints) == 4 && Has(4, .(0.5f, 0), .(1.5f, 0)), "slider axis");
		world.SetJointLimits(joint, true, -1.0f, 2.0f);
		world.Step();
		Check(Lines(world, .Joints) == 6, "slider limit: range and two stops");
		Check(Has(6, .(0, 0), .(3, 0)) && Has(6, .(3, -0.1f), .(3, 0.1f)), "slider limit geometry");
		world.DestroyJoint(joint);

		Vector2D groundA = .(0, 5);
		Vector2D groundB = .(2, 5);
		PulleyJointDef pulley = .Default();
		pulley.bodyA = a;
		pulley.bodyB = b;
		pulley.groundAnchorA = groundA;
		pulley.groundAnchorB = groundB;
		pulley.localAnchorA = .Zero;
		pulley.localAnchorB = .Zero;
		joint = world.AddPulleyJoint(pulley);
		Check(Lines(world, .Joints) == 5 && Has(5, groundA, .(0, 0)) && Has(5, groundB, .(2, 0)) && Has(5, groundA, groundB), "pulley ropes");
		world.DestroyJoint(joint);

		GrooveJointDef groove = .Default();
		groove.bodyA = a;
		groove.bodyB = b;
		groove.localAnchorA = .(1, 0);
		groove.localGrooveB = .(3, 0);
		groove.localAnchorB = .Zero;
		joint = world.AddGrooveJoint(groove);
		Check(Lines(world, .Joints) == 4 && Has(4, .(1, 0), .(3, 0)), "groove segment");
		world.DestroyJoint(joint);

		joint = world.AddWheelJoint(a, b, .(2, 0), .(0, 1));
		Check(Lines(world, .Joints) == 4 && Has(4, .(2, -0.5f), .(2, 0.5f)), "wheel axle");
		world.DestroyJoint(joint);

		GenericJointDef generic = .Default();
		generic.bodyA = a;
		generic.bodyB = b;
		generic.localAnchorA = .(2, 0);
		generic.localAnchorB = .Zero;
		generic.linearX = .LimitedAxis(-1, 1);
		generic.angular = .LimitedAxis(0, 1);
		joint = world.AddGenericJoint(generic);
		Check(joint.IsValid && Lines(world, .Joints) == 8, "generic: one linear range and the angle rays");
		world.DestroyJoint(joint);

		joint = world.AddRotaryLimit(a, b, 0.0f, Math.PI_f * 0.5f);
		Check(Lines(world, .Joints) == 3 && Has(3, .(2, 0), .(2, 0.5f)), "rotary limit: link and two rays");
		world.DestroyJoint(joint);

		world.AddMouseJoint(b, .(2, 0));
		world.Step();
		Check(Lines(world, .Joints) == 2, "world joint has one arm");
		world.AddSimpleMotor(a, b, 1.0f, 1.0f);
		world.Step();
		Check(Lines(world, .Joints) == 3, "joints accumulate");
	}

	private static void ContactsAndIslands()
	{
		PhysicsWorld world = NewWorld();
		defer delete world;
		BodyId ground = world.CreateBody(.(0, 0), 1.0f, true);
		world.AddBoxShape(ground, 10, 1);
		BodyId lower = world.CreateBody(.(0, 0.99f));
		world.AddBoxShape(lower, 1, 1);
		BodyId upper = world.CreateBody(.(0, 1.98f));
		world.AddBoxShape(upper, 1, 1);
		Check(Lines(world, .Contacts | .Solver) == 0, "no contacts before the first step");
		world.Step();

		int contacts = Lines(world, .Contacts);
		Check(contacts == 4, "two points per touching pair");
		bool unit = true;
		for (int i = 0; i < contacts; i++)
			unit &= Math.Abs((lines[i].b - lines[i].a).Length - 0.25f) < 0.001f && Math.Abs(lines[i].a.x - lines[i].b.x) < 0.001f;
		Check(unit, "vertical normals of fixed length");
		Check(Lines(world, .Solver) == 8, "a cross per solver point");

		Check(Lines(world, .Islands) == 1, "the stacked pair is one island, ground excluded");
		Check(Near(lines[0].a, Position(world, lower)) && Near(lines[0].b, Position(world, upper)), "island geometry");

		// Warm every buffer, then repeated calls must not grow any of them or change state.
		Lines(world, (.)0x1FF);
		world.Step();
		int total = Lines(world, (.)0x1FF);
		int capacity = world.GetReusableBufferCapacity();
		uint64 hash = world.ComputeStateHash();
		for (int i = 0; i < 10; i++)
			Check(Lines(world, (.)0x1FF) == total, "stable count");
		Check(world.GetReusableBufferCapacity() == capacity, "no buffer growth");
		Check(world.ComputeStateHash() == hash, "state untouched");
	}

	private static Vector2D Position(PhysicsWorld world, BodyId id)
	{
		Vector2D position;
		world.TryGetPosition(id, out position);
		return position;
	}
}
