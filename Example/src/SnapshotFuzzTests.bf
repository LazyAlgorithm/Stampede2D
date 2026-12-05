using System;
using System.Collections;
using System.Diagnostics;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;
using Stampede2D.Joints;
using Stampede2D.Serialization;

namespace Example;

// Seeded truncated, corrupt and adversarial state input. Every damaged state is
// resealed with a correct length and checksum, so it reaches the parser. All
// seeds and case counts are fixed. Run with `Example --test-snapshot-fuzz`.
public static class SnapshotFuzzTests
{
	private const int HeaderSize = 20;
	private static int checks;
	private static int failures;
	private static uint32 state;
	private static int accepted;
	private static int rejected;

	public static int Run()
	{
		checks = 0;
		failures = 0;
		accepted = 0;
		rejected = 0;
		state = 0x5EED17;
		Stopwatch watch = scope .();
		watch.Start();

		Damage();
		Invariants();
		Atomic();
		RingAndDiff();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures), damaged states accepted {accepted} rejected {rejected}, {watch.ElapsedMilliseconds} ms");
		return failures == 0 ? 0 : 1;
	}

	private static void Check(bool condition, StringView message)
	{
		checks++;
		if (!condition)
		{
			failures++;
			if (failures <= 40)
				Console.WriteLine(scope $"FAIL: {message}");
		}
	}

	private static int Index(int count)
	{
		state ^= state << 13;
		state ^= state >> 17;
		state ^= state << 5;
		return (int)(state % (uint32)count);
	}

	private static void Build(PhysicsWorld world)
	{
		world.gravity = .(0.0f, -10.0f);
		Rigidbody ground = world.AddBody(.(0.0f, -1.0f), isStatic: true);
		ground.AddBoxShape(40.0f, 1.0f);
		ground.AddSegmentShape(.(-20.0f, 0.0f), .(-18.0f, 2.0f));
		ground.AddChainShape(Vector2D[](.(10.0f, 0.0f), .(12.0f, 1.0f), .(14.0f, 0.0f), .(16.0f, 2.0f)));

		Rigidbody doomed = world.AddBody(.(-8.0f, 2.0f));
		doomed.AddCircleShape(0.3f);
		doomed.AddChainShape(Vector2D[](.(0.0f, 0.0f), .(1.0f, 0.0f), .(2.0f, 1.0f), .(3.0f, 1.0f)));

		Rigidbody a = world.AddBody(.(0.0f, 1.0f));
		a.AddCircleShape(0.5f);
		a.AddBoxShape(0.4f, 0.4f, offset: .(0.6f, 0.0f));
		Rigidbody b = world.AddBody(.(2.0f, 1.0f));
		b.AddCapsuleShape(0.4f, 0.2f);
		Rigidbody c = world.AddBody(.(4.0f, 1.0f));
		c.AddPolygonShape(Vector2D[](.(-0.5f, -0.5f), .(0.5f, -0.5f), .(0.0f, 0.5f)));

		JointId gone = world.CreateHingeJoint(a.id, b.id, .Zero, .(-2.0f, 0.0f));
		world.CreateHingeJoint(ground.id, a.id, .(0.0f, 2.0f), .Zero);
		world.CreateRopeJoint(a.id, b.id, .Zero, .Zero, 3.0f);
		world.CreateSpringJoint(b.id, c.id, .Zero, .Zero, 2.0f, 20.0f, 1.0f);
		world.CreateFixedJoint(c.id, doomed.id, .(.Zero, 0.0f), .(.Zero, 0.0f));
		for (int i < 30)
			world.Step();

		// Leave entries on the free lists.
		world.DestroyJoint(gone);
		world.DestroyBody(doomed.id);
		world.Step();
	}

	private static void Save(PhysicsWorld world, List<uint8> output)
	{
		output.Resize(world.StateSize);
		world.SaveState(output);
	}

	// Everything but the header and the process-wide token counter and last flag.
	private static bool SameWorld(List<uint8> a, List<uint8> b)
		=> a.Count == b.Count && Internal.MemCmp(a.Ptr + HeaderSize, b.Ptr + HeaderSize, a.Count - HeaderSize - 5) == 0;

	private static void Put(List<uint8> data, int offset, uint32 value)
	{
		for (int i < 4)
			data[offset + i] = (uint8)(value >> (i * 8));
	}

	private static void Seal(List<uint8> data)
	{
		Put(data, 8, (uint32)data.Count);
		uint64 hash = 0xCBF29CE484222325UL;
		for (int i = HeaderSize; i < data.Count; i++)
			hash = (hash ^ data[i]) &* 0x100000001B3UL;
		Put(data, 12, (uint32)hash);
		Put(data, 16, (uint32)(hash >> 32));
	}

	// A refused state must leave the world byte-identical. An accepted one (only
	// payload values changed) is undone with the good state.
	private static void Load(PhysicsWorld world, List<uint8> input, List<uint8> good, List<uint8> scratch, bool mustReject, StringView what)
	{
		if (world.RestoreState(input))
		{
			accepted++;
			Check(!mustReject, scope $"accepted {what}");
			Check(world.RestoreState(good), "good state reloads");
		}
		else
		{
			rejected++;
			Save(world, scratch);
			Check(SameWorld(scratch, good), scope $"world changed by refused {what}");
		}
	}

	private static void Damage()
	{
		PhysicsWorld world = scope .(0);
		Build(world);
		List<uint8> good = scope .();
		List<uint8> input = scope .();
		List<uint8> scratch = scope .();
		Save(world, good);
		Check(world.RestoreState(good), "built state loads");

		for (int length = HeaderSize; length < good.Count; length += 7)
		{
			input.Clear();
			input.AddRange(Span<uint8>(good.Ptr, length));
			Seal(input);
			Load(world, input, good, scratch, true, scope $"truncation to {length}");
		}

		// Absurd counts and indices at every offset.
		for (uint32 value in uint32[](0xFFFFFFFF, 0x7FFFFFFF, 0x80000000, 1000000))
		{
			for (int offset = HeaderSize; offset + 4 <= good.Count; offset += 3)
			{
				input.Clear();
				input.AddRange(good);
				Put(input, offset, value);
				Seal(input);
				Load(world, input, good, scratch, false, scope $"value {value} at {offset}");
			}
		}

		for (int round < 4000)
		{
			input.Clear();
			input.AddRange(good);
			for (int i <= Index(4))
				input[HeaderSize + Index(input.Count - HeaderSize)] = (uint8)Index(256);
			Seal(input);
			Load(world, input, good, scratch, false, scope $"random round {round}");
		}

		// Small index edits are the likeliest to pass the checks, so step those.
		for (int offset = HeaderSize; offset + 4 <= good.Count; offset += 1)
		{
			uint32 old = (uint32)good[offset] | ((uint32)good[offset + 1] << 8) | ((uint32)good[offset + 2] << 16) | ((uint32)good[offset + 3] << 24);
			if (old > 16 && old != 0xFFFFFFFF)
				continue;
			input.Clear();
			input.AddRange(good);
			Put(input, offset, old &+ 1);
			Seal(input);
			if (world.RestoreState(input))
			{
				accepted++;
				world.Step();
				Check(world.RestoreState(good), "good state reloads after stepping");
			}
			else
				rejected++;
		}

		input.Clear();
		input.AddRange(good);
		Put(input, input.Count - 5, 0xFFFFFFFF);
		Seal(input);
		Load(world, input, good, scratch, true, "absurd token counter");

		world.maxStateBytes = good.Count - 1;
		Load(world, good, good, scratch, true, "state over maxStateBytes");
	}

	private static void Invariants()
	{
		PhysicsWorld world = scope .(0);
		Build(world);
		List<uint8> good = scope .();
		List<uint8> bad = scope .();
		List<uint8> scratch = scope .();
		Save(world, good);

		// Corrupts a copy of the world through its internals and offers its state.
		void Reject(StringView what, delegate void(PhysicsWorld) corrupt)
		{
			PhysicsWorld source = scope .(0);
			Check(source.RestoreState(good), "copy loads");
			corrupt(source);
			Save(source, bad);
			// Save refreshed the token counter, which may differ from good's.
			Save(world, good);
			Load(world, bad, good, scratch, true, what);
		}

		// Slot 1 is the removed hinge or a live joint; pick live ones.
		int Joint(PhysicsWorld w, JointType type)
		{
			for (int i < w.[Friend]joints.metas.Count)
				if (w.[Friend]joints.metas[i].active && w.[Friend]joints.metas[i].type == type)
					return i;
			return 0;
		}
		int Shape(PhysicsWorld w, ColliderType type)
		{
			for (int i < w.[Friend]shapes.metas.Count)
				if (w.[Friend]shapes.metas[i].active && w.[Friend]shapes.metas[i].type == type)
					return i;
			return 0;
		}

		Reject("joint type", scope (w) => w.[Friend]joints.metas[Joint(w, .Revolute)].type = (JointType)99);
		Reject("joint pool index", scope (w) => w.[Friend]joints.metas[Joint(w, .Revolute)].poolIndex = 999);
		Reject("joint body", scope (w) => w.[Friend]joints.metas[Joint(w, .Revolute)].bodyA.index = 999);
		Reject("joint list cycle", scope (w) =>
			{
				int j = Joint(w, .Revolute);
				w.[Friend]joints.metas[j].nextJointIndexA = j;
				w.[Friend]joints.metas[j].nextJointIndexB = j;
			});
		Reject("joint list head", scope (w) => w.[Friend]storage.firstJointIndices[0] = 999);
		Reject("joint free list live slot", scope (w) => w.[Friend]joints.freeMetas.Add(Joint(w, .Revolute)));
		Reject("joint pool double free", scope (w) => w.[Friend]joints.freeRevoluteJoints.Add(w.[Friend]joints.freeRevoluteJoints[0]));
		Reject("shape body", scope (w) => w.[Friend]shapes.metas[Shape(w, .Circle)].bodyIndex = -7);
		Reject("shape type", scope (w) => w.[Friend]shapes.metas[Shape(w, .Circle)].type = (ColliderType)99);
		Reject("shape pool index", scope (w) => w.[Friend]shapes.metas[Shape(w, .Circle)].poolIndex = -1);
		Reject("shape list cycle", scope (w) =>
			{
				int s = Shape(w, .Circle);
				w.[Friend]shapes.metas[s].nextShapeIndex = s;
			});
		Reject("shape orphan", scope (w) => w.[Friend]shapes.firstShapeIndices[w.[Friend]shapes.metas[Shape(w, .Capsule)].bodyIndex] = -1);
		Reject("chain range", scope (w) => w.[Friend]shapes.chains[w.[Friend]shapes.metas[Shape(w, .Chain)].poolIndex].count = int32.MaxValue);
		Reject("chain free range", scope (w) => w.[Friend]shapes.freeChainStarts[0] = -1);
		Reject("body free list", scope (w) => w.[Friend]storage.freeSlots.Add(999));
		Reject("body free duplicate", scope (w) => w.[Friend]storage.freeSlots.Add(w.[Friend]storage.freeSlots[0]));
		Reject("body motion", scope (w) => w.[Friend]storage.motions[0] = (BodyMotion)9);
		Reject("pair slot", scope (w) =>
			{
				PairState pair = .();
				pair.slotA = 999;
				w.[Friend]pairStates.Add(pair);
			});
		Reject("token past counter", scope (w) => w.[Friend]storage.tokens[0] = 0xEFFFFFFF);
	}

	// A refused load keeps events, handles and the future of the simulation.
	private static void Atomic()
	{
		PhysicsWorld world = scope .(0);
		PhysicsWorld twin = scope .(0);
		Build(world);
		List<uint8> start = scope .();
		List<uint8> input = scope .();
		Save(world, start);
		Check(twin.RestoreState(start), "twin loads");
		world.RestoreState(start);
		Span<uint8> saved = start;
		if (!PhysicsWorld.[Friend]ReadStateSections(saved.Slice(HeaderSize), let rigidLength, ?, ?, ?))
		{
			Check(false, "locate the rigid payload in the provider envelope");
			return;
		}

		for (int tick < 60)
		{
			input.Clear();
			input.AddRange(start);
			// The last rigid token parses, then fails the cross-reference check.
			Put(input, HeaderSize + rigidLength - 4, 0xEFFFFFFF);
			Seal(input);
			Check(!world.RestoreState(input), "late failure refused");
			world.Step();
			twin.Step();
			Check(world.ComputeStateHash() == twin.ComputeStateHash(), "matches the untouched twin");
		}

		// Handles made after a save do not resolve after rolling back to it.
		Save(world, start);
		Rigidbody late = world.AddBody(.(0.0f, 8.0f));
		ShapeId lateShape = late.AddCircleShape(0.2f);
		Check(world.RestoreState(start) && !world.[Friend]storage.IsValid(late.id) && !world.[Friend]shapes.IsShapeValid(lateShape), "stale handles stay stale");
	}

	private static void RingAndDiff()
	{
		PhysicsWorld world = scope .(0);
		Build(world);
		SnapshotRing ring = scope .(8);
		List<List<uint8>> saved = scope .();
		defer { ClearAndDeleteItems!(saved); }
		List<BodyId> spawned = scope .();
		List<uint8> copy = scope .();

		for (int tick < 200)
		{
			int action = Index(6);
			if (action == 0)
			{
				Rigidbody body = world.AddBody(.(Index(10) - 5, 3.0f));
				body.AddCircleShape(0.2f);
				spawned.Add(body.id);
			}
			else if (action == 1 && spawned.Count > 0)
				world.DestroyBody(spawned.PopBack());

			ring.Save(world);
			List<uint8> full = new .();
			Save(world, full);
			saved.Add(full);
			world.Step();

			int age = Index(ring.Count);
			uint64 heldTick = ring.NewestTick - (uint64)age;
			List<uint8> expected = saved[saved.Count - 1 - age];
			bool held = ring.CopyState(heldTick, copy) && copy.Count == expected.Count - HeaderSize;
			// All but the trailing token counter and flag, which are process wide.
			Check(held && Internal.MemCmp(copy.Ptr, expected.Ptr + HeaderSize, copy.Count - 5) == 0, "ring copy matches the saved state");

			if (action == 2)
			{
				Check(ring.Restore(world, heldTick), "ring restore");
				// The held tick is saved again next round, so drop it here too.
				for (int i <= age)
				{
					delete saved.PopBack();
				}
			}
		}

		List<uint8> a = saved[saved.Count - 2];
		List<uint8> b = saved.Back;
		String field = scope .();
		int index;
		Check(PhysicsWorld.DiffState(a, b, field, out index) != .Invalid, "diff of two good states");
		List<uint8> input = scope .();
		for (int round < 300)
		{
			input.Clear();
			input.AddRange(b);
			input[HeaderSize + Index(input.Count - HeaderSize)] = (uint8)Index(256);
			if (round % 2 == 0)
				input.Resize(HeaderSize + Index(input.Count - HeaderSize));
			Seal(input);
			StateDiffKind kind = PhysicsWorld.DiffState(a, input, field, out index);
			Check(round % 2 != 0 || kind == .Invalid, "diff refuses a truncated state");
		}
	}
}
