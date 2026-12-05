using System;
using System.Threading;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;
using Stampede2D.Joints;

namespace Example;

#if BF_PLATFORM_LINUX
// Counts every heap allocation of the process by overriding glibc's entry points
// and forwarding to them. Works for any thread, including pool workers.
static class HeapCounter
{
	// Atomics throughout: an optimizer assumes malloc touches no globals and would
	// otherwise move or drop plain accesses around an allocation.
	private static int32 counting;
	private static int32 allocations;

	public static void Start()
	{
		Interlocked.Exchange(ref allocations, 0);
		Interlocked.Exchange(ref counting, 1);
	}

	public static void Stop() => Interlocked.Exchange(ref counting, 0);

	public static int32 Allocations => Interlocked.CompareExchange(ref allocations, 0, 0);

	[CLink]
	private static extern void* __libc_malloc(uint size);
	[CLink]
	private static extern void* __libc_calloc(uint count, uint size);
	[CLink]
	private static extern void* __libc_realloc(void* memory, uint size);

	private static void Count()
	{
		if (Interlocked.CompareExchange(ref counting, 0, 0) != 0)
			Interlocked.Increment(ref allocations);
	}

	[Export, CLink]
	public static void* malloc(uint size)
	{
		Count();
		return __libc_malloc(size);
	}

	[Export, CLink]
	public static void* calloc(uint count, uint size)
	{
		Count();
		return __libc_calloc(count, size);
	}

	[Export, CLink]
	public static void* realloc(void* memory, uint size)
	{
		Count();
		return __libc_realloc(memory, size);
	}
}
#endif

// P16b: profiler, counters, memory stats, allocation audit and diagnostics.
public static class DiagnosticsTests
{
	private static int checks;
	private static int failures;
	private static uint64 clock;
	private static Object probe;
	private static PhysicsDiagnostic[PhysicsWorld.DiagnosticCapacity] reports;

	public static int Run()
	{
		checks = 0;
		failures = 0;

		Timings();
		CountersAndMemory();
		Allocations(0);
		Allocations(2);
		InvalidInput();
		InvalidJointNumbers();
		InvalidSetters();
		Overflows();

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

	private static uint64 CountingClock() => ++clock;

	// A walled pit of boxes and balls stirred by a motor, so contacts keep changing.
	private static BodyId BuildScene(PhysicsWorld world)
	{
		BodyId ground = world.CreateBody(.(0, 0), 1.0f, true);
		world.AddBoxShape(ground, 12, 1);
		world.AddBoxShape(ground, 1, 6, 0.5f, 0.4f, .(-6, 3));
		world.AddBoxShape(ground, 1, 6, 0.5f, 0.4f, .(6, 3));
		BodyId first = .Invalid;
		for (int i = 0; i < 24; i++)
		{
			BodyId body = world.CreateBody(.(-4.0f + (i % 8) * 1.1f, 1.2f + (i / 8) * 1.1f));
			if ((i & 1) == 0)
				world.AddBoxShape(body, 0.8f, 0.8f);
			else
				world.AddCircleShape(body, 0.4f);
			world.SetAllowSleep(body, false);
			if (i == 0)
				first = body;
		}
		BodyId paddle = world.CreateBody(.(0, 2.5f), 20.0f);
		world.AddBoxShape(paddle, 4, 0.3f);
		world.AddRevoluteJoint(paddle, .(0, 2.5f));
		world.AddSimpleMotor(paddle, 2.0f, 500.0f);
		return first;
	}

	private static void Overflows()
	{
		PhysicsWorld world = new .(0);
		defer delete world;
		BodyId spinner = world.CreateBody(.(0, 0));
		world.AddCircleShape(spinner, 0.1f);
		world.ApplyTorque(spinner, 3e38f);
		world.ApplyTorque(spinner, 3e38f);
		for (int i = 0; i < 3; i++)
			world.Step();
		float rotation = 0;
		Check(world.TryGetRotation(spinner, out rotation) && Math.Abs(rotation) <= float.MaxValue, "rotation stays finite");
		Check(world.IsBodyOutOfWorld(spinner), "an overflowing spin stops the body");

		int before = world.DiagnosticCount;
		for (int i = 0; i < 300; i++)
			world.QueueCommand(.Fracture(spinner, .(-1, 0), .(1, 0), 10, 1, 100, (uint32)i + 1));
		Check(world.DiagnosticCount - before == 300 - world.GetPendingCommandCount() && world.DiagnosticCount > before, "dropped fractures are reported");
	}

	private static void Timings()
	{
		PhysicsWorld timed = new .(0);
		defer delete timed;
		PhysicsWorld plain = new .(0);
		defer delete plain;
		BuildScene(timed);
		BuildScene(plain);
		clock = 0;
		timed.profilerClock = => CountingClock;

		bool monotonic = true;
		for (int i = 0; i < 60; i++)
		{
			uint64 before = clock;
			timed.Step();
			plain.Step();
			StepTimings timings = timed.LastStepTimings;
			// The first reading starts the step, the rest each close one stage.
			monotonic &= timings.Total == clock - before - 1;
			for (int stage = 0; stage < StepTimings.StageCount; stage++)
				monotonic &= timings.stages[stage] >= 1;
		}
		Check(monotonic, "every stage is timed and they add up to the step");
		Check(plain.LastStepTimings.Total == 0, "no clock, no timings");
		Check(timed.ComputeStateHash() == plain.ComputeStateHash(), "timings are not hashed");

		SolverSettings settings = .();
		settings.subSteps = 4;
		timed.SetSolverSettings(settings);
		timed.Step();
		Check(timed.LastStepTimings[.VelocitySolve] >= 4 && timed.LastStepTimings[.Broadphase] == 1, "substep stages accumulate");

		clock = 1000000;
		timed.Step();
		clock = 0;
		timed.Step();
		Check(timed.LastStepTimings.Total < 1000, "a restarted clock cannot underflow");
	}

	private static void CountersAndMemory()
	{
		PhysicsWorld world = new .(0);
		defer delete world;
		BodyId first = BuildScene(world);
		for (int i = 0; i < 30; i++)
			world.Step();

		PhysicsCounters counters = world.GetCounters();
		Check(counters.bodies == 26 && counters.awakeBodies == 25, "body counts");
		Check(counters.joints == 2 && counters.joints == world.GetJointCount(), "joint count");
		Check(counters.pairs >= counters.manifolds && counters.manifolds > 0, "pairs and manifolds");
		Check(counters.colors == world.GetConstraintColorCount() && counters.colors > 0, "color count");
		Check(counters.queries == 0, "no queries yet");

		RayHit[8] hits = default;
		RayHit hit = .();
		world.Raycast(.(-10, 1), .(1, 0), 20, ref hit);
		world.OverlapPoint(.(0, 0), hits);
		counters = world.GetCounters();
		Check(counters.queries == 2, "queries counted");
		Check(counters.treeNodes >= 2 * 25 - 1, "tree nodes after a query");
		world.Step();
		Check(world.GetCounters().queries == 0, "query count restarts each step");

		PhysicsMemoryStats stats = world.GetMemoryStats();
		Check(stats.bodySlots == world.GetBodySlotCount() && stats.bodyCapacity >= stats.bodySlots, "body slots");
		Check(stats.bodyBytes >= stats.bodyCapacity * (strideof(Vector2D) * 4), "body bytes cover the arrays");
		Check(stats.shapeBytes > 0 && stats.jointBytes > 0 && stats.broadphaseBytes > 0 && stats.contactBytes > 0 && stats.solverBytes > 0, "every subsystem reports");
		Check(stats.TotalBytes == stats.bodyBytes + stats.shapeBytes + stats.jointBytes + stats.broadphaseBytes + stats.contactBytes + stats.solverBytes + stats.otherBytes, "total");

		uint64 hash = world.ComputeStateHash();
		world.Reserve(1000, 1000, 100, 4000);
		PhysicsMemoryStats reserved = world.GetMemoryStats();
		Check(reserved.bodyCapacity >= 1000 && reserved.bodyBytes > stats.bodyBytes, "reserve grows the body arrays");
		Check(reserved.shapeBytes > stats.shapeBytes && reserved.jointBytes > stats.jointBytes && reserved.contactBytes > stats.contactBytes, "reserve grows the others");
		Check(world.ComputeStateHash() == hash && world.TryGetPosition(first, ?), "reserve leaves state alone");
		for (int i = 0; i < 500; i++)
			world.CreateBody(.(100 + i, 0), 1.0f, true);
		Check(world.GetMemoryStats().bodyBytes == reserved.bodyBytes, "no body growth inside the reservation");
	}

	private static void Queries(PhysicsWorld world, BodyId body)
	{
		RayHit[16] hits = default;
		DebugLine2D[256] lines = default;
		Contact2D[64] contacts = default;
		uint32[32] peers = default;
		RayHit hit = .();
		world.Raycast(.(-10, 1), .(1, 0), 20, ref hit);
		world.RaycastAll(.(-10, 1), .(1, 0), 20, hits);
		world.OverlapPoint(.(0, 1), hits);
		world.OverlapAABB(.(.(-6, 0), .(6, 4)), hits);
		world.QueryShape(.Circle(1.0f), .(0, 6), 0, .(0, -1), 10, hits);
		Vector2D closest;
		ShapeId shapeA = world.GetColliderShape(body, 0);
		world.ClosestPoint(shapeA, .(0, 8), out closest);
		ShapeDistance distance;
		world.Distance(shapeA, shapeA, out distance);
		world.Contacts(contacts);
		world.ProbeBodyContacts(world.GetBodyToken(body), peers);
		world.DebugLines((.)0x1FF, lines);
		world.GetCounters();
		world.GetMemoryStats();
		world.ComputeStateHash();
		// An invalid call must not allocate either.
		world.OverlapPoint(.(float.NaN, 0), hits);
	}

	private static void Allocations(int32 workers)
	{
#if BF_PLATFORM_LINUX
		HeapCounter.Start();
		// Stored in a field so the optimizer cannot elide the new/delete pair.
		probe = new Object();
		HeapCounter.Stop();
		DeleteAndNullify!(probe);
		Check(HeapCounter.Allocations > 0, "the counter sees allocations");

		PhysicsWorld world = new .(workers);
		defer delete world;
		BodyId body = BuildScene(world);
		world.profilerClock = => CountingClock;
		// Warm-up: buffers reach their high-water marks.
		for (int i = 0; i < 2000; i++)
		{
			world.Step();
			Queries(world, body);
		}

		int stepAllocations = 0;
		int contacts = 0;
		HeapCounter.Start();
		for (int i = 0; i < 1000; i++)
		{
			world.Step();
			stepAllocations = HeapCounter.Allocations;
			contacts += world.GetCounters().manifolds;
			Queries(world, body);
		}
		HeapCounter.Stop();
		Check(contacts > 1000, "the audited scene stays busy");
		Check(HeapCounter.Allocations == 0, scope $"zero allocations over 1000 ticks, {workers} workers (got {HeapCounter.Allocations}, {stepAllocations} by the last step)");
#else
		Console.WriteLine("allocation audit skipped: the heap counter is Linux only");
#endif
	}

	// The call just made reported code (and body, when given) and left the state alone.
	private static void Expect(PhysicsWorld world, DiagnosticCode code, uint64 hash, StringView what, BodyId body = .Invalid)
	{
		int count = world.Diagnostics(reports);
		Check(count == 1 && reports[0].code == code && !reports[0].message.IsEmpty, scope $"{what}: code {code}");
		if (body.IsValid)
			Check(reports[0].body == body, scope $"{what}: body");
		Check(world.ComputeStateHash() == hash, scope $"{what}: state untouched");
		world.ClearDiagnostics();
	}

	private static void InvalidInput()
	{
		PhysicsWorld world = new .(0);
		defer delete world;
		BodyId body = BuildScene(world);
		BodyId stale = world.CreateBody(.(0, 20));
		ShapeId staleShape = world.AddCircleShape(stale, 0.5f);
		JointId staleJoint = world.AddDistanceJoint(stale, .(0, 22));
		world.DestroyBody(stale);
		for (int i = 0; i < 10; i++)
			world.Step();
		Check(world.DiagnosticCount == 0, "valid use reports nothing");

		ShapeId shape = world.GetColliderShape(body, 0);
		uint64 hash = world.ComputeStateHash();
		float nan = float.NaN;
		float inf = float.PositiveInfinity;
		RayHit[4] hits = default;
		RayHit hit = .();

		Check(!world.CreateBody(.(nan, 0)).IsValid, "NaN body refused");
		Expect(world, .NonFiniteValue, hash, "create at NaN");
		Check(!world.AddBody(.(0, 0), -1.0f).id.IsValid, "negative mass refused");
		Expect(world, .NegativeValue, hash, "create with negative mass");

		world.SetVelocity(stale, .(1, 0));
		Expect(world, .InvalidBody, hash, "stale body command", stale);
		world.SetPosition(body, .(inf, 0));
		Expect(world, .NonFiniteValue, hash, "infinite position", body);
		world.ApplyForce(body, .(0, nan));
		Expect(world, .NonFiniteValue, hash, "NaN force", body);
		world.SetMass(body, -2.0f);
		Expect(world, .NegativeValue, hash, "negative mass", body);
		world.QueueCommand(PhysicsCommand.SetVelocity(body, .(nan, 0), world.TickCount, 1));
		world.QueueCommand(PhysicsCommand.SetVelocity(stale, .(1, 0), world.TickCount, 2));
		Check(world.DiagnosticCount == 0, "queued commands are checked when applied");
		world.Step();
		Check(world.Diagnostics(reports) == 2 && reports[0].code == .NonFiniteValue && reports[1].code == .InvalidBody, "networked commands, in apply order");
		world.ClearDiagnostics();
		hash = world.ComputeStateHash();

		Check(!world.AddCircleShape(stale, 0.5f).IsValid, "shape on stale body");
		Expect(world, .InvalidBody, hash, "collider on stale body", stale);
		Check(!world.AddCircleShape(body, 0.0f).IsValid, "zero radius");
		Expect(world, .InvalidDimension, hash, "zero radius", body);
		world.SetBoxShape(body, -1, 1);
		Expect(world, .InvalidDimension, hash, "negative box keeps the old collider", body);
		world.AddCapsuleShape(body, 1.0f, nan);
		Expect(world, .InvalidDimension, hash, "NaN capsule", body);
		world.AddCircleShape(body, 0.5f, 0.5f, 0.4f, .(nan, 0));
		Expect(world, .NonFiniteValue, hash, "NaN offset", body);
		world.AddBoxShape(body, 1, 1, 0.5f, 0.4f, .Zero, .Default, -1.0f);
		Expect(world, .NegativeValue, hash, "negative density", body);
		world.AddPolygonShape(body, Vector2D[2](.(0, 0), .(1, 0)));
		Expect(world, .InvalidGeometry, hash, "two-vertex polygon", body);
		world.AddChainShape(body, Vector2D[2](.(0, 0), .(nan, 0)));
		Expect(world, .NonFiniteValue, hash, "NaN chain vertex", body);

		Check(!world.RemoveShape(staleShape), "stale shape");
		Expect(world, .InvalidShape, hash, "remove stale collider");
		Check(!world.SetShapeFriction(staleShape, 0.5f), "stale shape setting");
		Expect(world, .InvalidShape, hash, "setting on stale collider");
		Check(!world.SetShapeFriction(shape, -1.0f), "bad friction");
		Expect(world, .InvalidSettings, hash, "negative friction");
		Check(!world.SetBodyRestitution(stale, 0.5f), "stale body setting");
		Expect(world, .InvalidBody, hash, "setting on stale body", stale);

		// A failed Add*Joint still uses up a slot and token (the same on every peer), so
		// only the simulated state is compared and the hash is taken again.
		int jointCount = world.GetJointCount();
		uint64 bodyHash = world.ComputeBodyStateHash();
		uint64 shapeHash = world.ComputeShapeStateHash();
		Check(!world.IsJointValid(world.AddDistanceJoint(stale, .(0, 0))), "joint on stale body");
		Check(world.GetJointCount() == jointCount && world.ComputeBodyStateHash() == bodyHash && world.ComputeShapeStateHash() == shapeHash, "joint on stale body: nothing created");
		hash = world.ComputeStateHash();
		Expect(world, .InvalidJointDefinition, hash, "joint on stale body");
		world.CreateRopeJoint(body, body, .Zero, .Zero, 1.0f);
		Expect(world, .InvalidJointDefinition, hash, "provider joint to itself");
		world.DestroyJoint(staleJoint);
		Expect(world, .InvalidJoint, hash, "stale joint command");

		world.Step(0.0f);
		Expect(world, .InvalidTimeStep, hash, "zero step");
		world.Step(nan);
		Expect(world, .InvalidTimeStep, hash, "NaN step");
		world.fixedDeltaTime = -1.0f;
		Expect(world, .InvalidTimeStep, hash, "negative fixed step");
		world.gravity = .(0, nan);
		Expect(world, .NonFiniteValue, hash, "NaN gravity");
		world.SetWorldBounds(-1, 5);
		Expect(world, .InvalidSettings, hash, "negative bounds");
		SolverSettings settings = .();
		settings.subSteps = 0;
		world.SetSolverSettings(settings);
		Expect(world, .InvalidSettings, hash, "zero substeps");
		world.Reserve(-1, 0, 0, 0);
		Expect(world, .NegativeValue, hash, "negative reserve");

		Check(world.Raycast(.(nan, 0), .(1, 0), 1, ref hit) == -1, "NaN ray");
		Expect(world, .InvalidQuery, hash, "NaN ray");
		Check(world.RaycastAll(.Zero, .Zero, 1, hits) == -1, "zero direction");
		Expect(world, .InvalidQuery, hash, "zero direction");
		Check(world.OverlapPoint(.(inf, 0), hits) == -1, "infinite point");
		Expect(world, .InvalidQuery, hash, "infinite point");
		Check(world.QueryShape(.Circle(-1.0f), .Zero, 0, .(1, 0), 1, hits) == -1, "bad query shape");
		Expect(world, .InvalidQuery, hash, "bad query shape");
		Vector2D closest;
		Check(!world.ClosestPoint(staleShape, .Zero, out closest), "closest on stale shape");
		Expect(world, .InvalidShape, hash, "closest on stale collider");

		for (int i = 0; i < PhysicsWorld.DiagnosticCapacity + 5; i++)
			world.Step((i < 5) ? 0.0f : -1.0f);
		world.Reserve(-1, 0, 0, 0);
		Check(world.DiagnosticCount == PhysicsWorld.DiagnosticCapacity + 6, "every report is counted");
		int retained = world.Diagnostics(reports);
		Check(retained == PhysicsWorld.DiagnosticCapacity && reports[0].code == .InvalidTimeStep && reports[retained - 1].code == .NegativeValue, "the ring keeps the newest, oldest first");
		PhysicsDiagnostic[1] one = default;
		Check(world.Diagnostics(one) == retained && one[0].code == .InvalidTimeStep, "truncated read");
	}

	// A rejected create may use up a slot and token, so only the report and count are checked.
	private static void ExpectRefused(PhysicsWorld world, JointId id, StringView what)
	{
		int count = world.Diagnostics(reports);
		Check(!world.IsJointValid(id) && count == 1 && reports[0].code == .InvalidJointDefinition, scope $"{what}: refused");
		world.ClearDiagnostics();
	}

	private static void InvalidJointNumbers()
	{
		PhysicsWorld world = new .(0);
		defer delete world;
		BodyId a = world.CreateBody(.(0, 0));
		BodyId b = world.CreateBody(.(2, 0));
		world.AddCircleShape(a, 0.5f);
		world.AddCircleShape(b, 0.5f);
		float nan = float.NaN;
		float inf = float.PositiveInfinity;

		DistanceJointDef distance = DistanceJointDef.Hard(a, b, .Zero, .Zero);
		distance.localAnchorA = .(nan, 0);
		ExpectRefused(world, world.AddDistanceJoint(distance), "NaN distance anchor");
		RevoluteJointDef hinge = .Default();
		hinge.bodyA = a;
		hinge.bodyB = b;
		hinge.enableMotor = true;
		hinge.motorSpeed = inf;
		ExpectRefused(world, world.AddRevoluteJoint(hinge), "infinite motor speed");
		hinge.motorSpeed = 1.0f;
		hinge.dampingRatio = -1.0f;
		ExpectRefused(world, world.AddRevoluteJoint(hinge), "negative damping ratio");
		hinge.dampingRatio = 0.0f;
		hinge.upperAngle = nan;
		ExpectRefused(world, world.AddRevoluteJoint(hinge), "NaN limit");
		ExpectRefused(world, world.AddSimpleMotor(a, b, nan, 1.0f), "NaN simple motor");
		Check(world.GetJointCount() == 0, "nothing created");

		// Infinite caps and bounds mean "no limit".
		hinge.upperAngle = inf;
		hinge.maxMotorTorque = inf;
		JointId revolute = world.AddRevoluteJoint(hinge);
		JointId rope = world.AddDistanceJoint(a, b, .Zero, .Zero);
		JointId wheel = world.AddWheelJoint(a, b, .Zero, .(0, 1));
		JointId weld = world.AddWeldJoint(a, b, .(1, 0));
		JointId motor = world.AddMotorJoint(a, b, .(2, 0), 0.0f);
		Check(world.IsJointValid(revolute) && world.IsJointValid(wheel) && world.IsJointValid(weld) && world.IsJointValid(motor)
			&& world.DiagnosticCount == 0, "valid joints");
		for (int i = 0; i < 5; i++)
			world.Step();
		world.SleepBody(a);
		world.ClearDiagnostics();

		void Rejected(delegate void() send, DiagnosticCode code, StringView what)
		{
			bool sleeping = world.IsBodySleeping(a);
			uint64 hash = world.ComputeStateHash();
			send(); // local commands apply at once
			Check(world.IsBodySleeping(a) == sleeping, scope $"{what}: sleep state kept");
			Expect(world, code, hash, what);
		}

		Check(world.IsBodySleeping(a), "pair is asleep");
		Rejected(scope () => world.SetJointMotor(rope, true, 1.0f, 1.0f), .InvalidJointSettings, "motor on a rope");
		Rejected(scope () => world.SetJointLimits(weld, true, 0.0f, 1.0f), .InvalidJointSettings, "limits on a weld");
		Rejected(scope () => world.SetJointTarget(revolute, .Zero), .InvalidJointSettings, "target on a hinge");
		Rejected(scope () => world.SetJointMotor(revolute, true, inf, 1.0f), .NonFiniteValue, "infinite speed");
		Rejected(scope () => world.SetJointSuspension(wheel, inf, 0.5f), .NonFiniteValue, "infinite frequency");
		Rejected(scope () => world.SetJointSuspension(wheel, 2.0f, -0.5f), .NegativeValue, "negative damping");
		Rejected(scope () => world.SetJointWeldSoftness(weld, 1.0f, inf), .NonFiniteValue, "infinite weld damping");
		Rejected(scope () => world.SetMotorJointTarget(motor, .(inf, 0), 0.0f), .NonFiniteValue, "infinite motor offset");
		Rejected(scope () => world.SetJointBreakThresholds(weld, nan, 1.0f), .NonFiniteValue, "NaN threshold");
		Rejected(scope () => world.SetMotion(a, (BodyMotion)7), .InvalidSettings, "unknown motion");

		world.SetJointMotor(revolute, true, 1.0f, inf);
		world.SetJointLimits(revolute, true, -inf, inf);
		world.SetJointBreakThresholds(weld, inf, inf);
		world.Step();
		Check(world.DiagnosticCount == 0 && !world.IsBodySleeping(a), "infinite caps accepted and wake");
	}

	private static void InvalidSetters()
	{
		PhysicsWorld world = new .(0);
		defer delete world;
		BodyId body = world.CreateBody(.(0, 0));
		ShapeId shape = world.AddCircleShape(body, 0.5f);
		BodyId stale = world.CreateBody(.(5, 0));
		ShapeId staleShape = world.AddCircleShape(stale, 0.5f);
		world.DestroyBody(stale);
		world.Step();
		uint64 hash = world.ComputeStateHash();

		Check(!world.SetContinuous(stale, true), "stale continuous");
		Expect(world, .InvalidBody, hash, "continuous", stale);
		Check(!world.SetSnapToPlatform(stale, true), "stale snap");
		Expect(world, .InvalidBody, hash, "snap", stale);
		Check(!world.SetBodyEffectorMask(stale, 1), "stale mask");
		Expect(world, .InvalidBody, hash, "effector mask", stale);
		Check(!world.WakeBody(stale), "stale wake");
		Expect(world, .InvalidBody, hash, "wake", stale);
		Check(!world.SleepBody(stale), "stale sleep");
		Expect(world, .InvalidBody, hash, "sleep", stale);
		Check(!world.SetShapeContactEvents(staleShape, true), "stale contact events");
		Expect(world, .InvalidShape, hash, "contact events");
		Check(!world.SetShapeContactEvents(shape, true, -1.0f), "negative threshold");
		Expect(world, .InvalidSettings, hash, "contact threshold");
		Check(!world.SetShapeOneWay(shape, .(float.NaN, 0)), "NaN one-way");
		Expect(world, .InvalidSettings, hash, "one-way");
		Check(!world.SetShapeSurfaceVelocity(shape, float.PositiveInfinity), "infinite surface speed");
		Expect(world, .InvalidSettings, hash, "surface velocity");
		Check(!world.SetShapeEffector(staleShape, .()), "stale effector");
		Expect(world, .InvalidShape, hash, "effector");
		Check(world.GetBodyAABBBySlot(-1).max == .Zero && world.GetBodyAABBBySlot(1000).max == .Zero, "slot out of range");
	}
}
