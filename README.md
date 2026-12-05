# Stampede2D

A deterministic, multi-threaded **2D physics engine for [Beef](https://www.beeflang.org/)**.

Stampede2D combines struct-of-arrays body storage, a dynamic AABB tree broadphase, a
warm-started sequential-impulse solver and a job-system-driven step pipeline. The core library
has no rendering or platform dependencies, so the same world can drive a game client, a headless
server, a lockstep netcode session or a test harness. The included `Example` project uses
[raylib-beef](https://github.com/Starpelly/raylib-beef) for the interactive demo.

> **Status: pre-1.0** (`Stampede2D.Version.Text` is `0.10.0`). Local release checks and
> native target certification have separate evidence. The target matrix is pending. See
> [API stability](docs/api-stability.md), [determinism](docs/determinism.md) and the
> [Tallow provider mapping](docs/tallow-provider.md).

---

## Highlights

- **Deterministic by design** — identical state hashes across worker counts for the same build,
  world settings and ordered inputs. A single-thread inline mode (`workerCount: 0`) is available
  for parity checks and debugging. See the [platform matrix](docs/determinism.md#platform-matrix)
  for cross-platform evidence.
- **Parallel `Step()`** — body integration, AABB refresh, narrowphase, per-colour solver passes
  and rest-timer updates can use the built-in worker pool or a host scheduler. The AABB-tree
  broadphase, warm start, CCD and island sleep decisions run serially.
- **Reusable solver buffers** — the warmed live-contact fixture steps without heap calls or
  buffer growth. Scenes that exceed their warmed capacities can allocate.
- **Shapes** — circle, box (OBB), capsule, convex polygon, segment and chain, plus **compound
  bodies** made from any mix of them.
- **Contact pipeline** — manifold caching, warm starting, NGS position
  correction, sensor shapes, contact events and collision layers/groups.
- **Mass properties** — explicit body mass or per-collider density (area × density), compound
  center of mass with parallel-axis inertia, and per-body gravity multipliers.
- **Queries and CCD** — raycasts, shape casts, overlap, closest-point and distance queries over a
  dynamic AABB tree. Continuous collision detection (CCD) sweeps relative translation and
  rotation, accounts for prescribed targets, and can resolve multiple impacts in one tick.
- **Sleeping** — union-find sleep islands with wake-on-touch, so settled piles stay asleep and a
  single moving body does not keep waking its neighbours.
- **16 joint types** — distance/rope/spring, revolute, prismatic, wheel, weld, friction, motor,
  mouse, pulley, gear, groove, ratchet, damped rotary spring, rotary limit, simple motor and generic
  joints; joints can be breakable and report reaction forces/torques.
- **Rope builder** — `Rope.Build(...)` assembles a colliding, self-avoiding rope from capsule links
  pinned end-to-end.
- **Rollback support** — snapshots preserve simulation state and warm-start impulses. `SaveState`
  writes to caller-owned byte spans. Checkpoints also carry pending commands and host payloads.
  `ComputeStateHash()` produces a compact desync check.
- **Deterministic command queue** — `PhysicsCommand` mutations carry `(targetTick, sequenceId)` so
  networked peers apply the same input in the same tick order.
- **Optional CPU extensions** — soft bodies and planar cloth, particle fluids, and queued cuts
  of sharp convex rigid geometry. A rigid-only world reserves no extension buffers.

## Requirements

- A recent [Beef](https://www.beeflang.org/) toolchain (`BeefIDE` / `BeefBuild`).
- For the interactive `Example` only: [raylib-beef](https://github.com/Starpelly/raylib-beef) and its
  prebuilt raylib libraries. The `Stampede2D` library itself has **no external dependencies**.

## Getting started

### 1. Clone the repositories

`BeefSpace.toml` expects raylib-beef as a sibling of the `BeefProjects` directory. The simplest
layout is:

```sh
mkdir -p ~/BeefProjects
git clone https://github.com/LazyAlgorithm/Stampede2D.git ~/BeefProjects/Stampede2D
git clone https://github.com/Starpelly/raylib-beef.git ~/raylib-beef
```

If you keep `Stampede2D` somewhere else, edit the `raylib-beef` path in `BeefSpace.toml`:

```toml
[Projects]
"Stampede2D" = {Path = "."}
raylib-beef = {Path = "../../raylib-beef/raylib-beef"}
Example = {Path = "Example"}
```

### 2. Build

Open `BeefSpace.toml` in the Beef IDE and build the `Example` project, or use `BeefBuild`:

```sh
cd ~/BeefProjects/Stampede2D
BeefBuild -config=Release
```

The library alone can be built with:

```sh
BeefBuild -config=Release -project=Stampede2D
```

### 3. Run the demo

```sh
BeefBuild -config=Release -run
```

Or launch the compiled binary directly (path depends on platform and config):

```sh
./build/Release_Linux64/Example/Example
# Windows: build\Release_Windows64\Example\Example.exe
```

### 4. Run the tests

The example executable contains 71 headless test suites:

```sh
BeefBuild -config=Release -run -args --test-all
# or
./build/Release_Linux64/Example/Example --test-all
```

Individual suites can be selected with, for example, `--test-rope`, `--test-determinism`,
`--test-mt-parity`, `--test-portability`, `--test-joint-stress`, `--test-density`, `--test-world-settings`,
`--test-geometry-fuzz`, `--test-snapshot-fuzz`, `--test-config-fingerprint`, `--test-checkpoint`, `--test-showcase`, `--test-tallow-contract`, `--test-readme-snippets` or `--test-sleep-pile`. Run the binary with no arguments
to start the interactive demo.

### Demo controls

Use `Tab` or `Page Down` for the next scene, `Page Up` for the previous scene, and
`Backspace` to reset. Open any scene directly with `--scene N` using the index below.
`F1` through `F12` jump to the first 12 scenes.

| Index | Scene | Keys |
| --- | --- | --- |
| 0 (`F1`) | Sandbox | See the table below |
| 1 (`F2`) | Kinematic platforms | `Space` pause, `S` snap to platform, `A`/`D` or arrows run |
| 2 (`F3`) | One-way platform and conveyor | `Space` relaunch, `O` toggle one-way, `C` reverse |
| 3 (`F4`) | Character controller | `A`/`D` or arrows run, `Space` jump |
| 4 (`F5`) | Buoyancy pool and wind | `Space` drop again, `W` toggle wind |
| 5 (`F6`) | Ray and shape casts | Mouse aims, `Space` cycles the cast type |
| 6 (`F7`) | 100 000-tile level | `A`/`D`/`W`/`S` pan, `Space` drops a ball at the mouse |
| 7 (`F8`) | CCD bullet | `Space` fire, `C` toggle CCD and fire |
| 8 (`F9`) | Material combine | `Space` reset, `M` change material values |
| 9 (`F10`) | Rollback | `Space` kick, hold `R` to rewind, release to replay |
| 10 (`F11`) | Debug-line overlay | `1`-`8` toggle `DebugLines` modes |
| 11 (`F12`) | Soft-body drop | `Space` drops the deformable triangle again |
| 12 | Tearable cloth | `Space` pulls the right panel and opens the seam |
| 13 | Particle fluid dam | `Space` opens the dam gate |
| 14 | Rigid polygon fracture | Mouse places the cut, `Space` slices the panel |
| 15 | Cloth drape | `Space` releases both pins, `A`/`D` or arrows move the roller, left drag grabs the cloth, `M` toggles the mesh |

Sandbox controls:

| Input | Action |
| --- | --- |
| `1` / `2` / `3` / `4` | Spawn a circle / box / capsule / polygon at the mouse |
| Right click | Spawn a random body |
| Left drag a body | Grab it with a mouse joint |
| Left click empty space | Radial impulse blast |
| `B` / `C` / `H` | Toggle AABBs / contact points / HUD |
| `J` | Toggle joint debug rendering |
| `T` | Toggle between single-thread mode (the default) and automatic workers |
| `X` | Clear spawned bodies |

## Using it in your own project

Add the repository to your `BeefSpace.toml`:

```toml
[Projects]
"Stampede2D" = {Path = "../Stampede2D"}
```

Then depend on it from your project's `BeefProj.toml`:

```toml
[Dependencies]
corlib = "*"
"Stampede2D" = "*"
```

```beef
using Stampede2D;
using Stampede2D.Bodies;
```

### Single-file distribution

Beef consumes libraries as source, not as binary reference assemblies. If you want one file to drop
into another project, use the generated amalgamation:

```sh
python3 tools/amalgamate.py
```

Copy `Stampede2D.single.bf` into your project's `src/` folder. It contains the whole library with
the `using` directives hoisted to the top, so the same `using Stampede2D;` imports work. The file is
generated from `src/`; run `python3 tools/amalgamate.py --check` after changing the library to
verify it is current. Do not use the single file and the `BeefSpace.toml` project reference at the
same time — the library would be compiled twice.

On Linux hosts that provide the shared C++ runtime, set `CLibType = "Dynamic"` under
`[Configs.Release.Linux64]` in your `BeefProj.toml`, as the Example project does.

### Binary libraries

Beef does not link against prebuilt Beef libraries the way .NET links against DLLs: library
projects are compiled together with their consumers, and there is no header or reference-assembly
artefact for a prebuilt Beef binary. The public API is also Beef-native (`Span<T>`, `List<T>`,
generics), so a C host would additionally need an opaque-handle C ABI wrapper. A shared library is
possible in principle with a `BeefLib_Dynamic` target and `[Export]` functions, but it is not
packaged here; use the source reference or the single file above.

## Quick start: a headless world

```beef
using System;
using Stampede2D;
using Stampede2D.Bodies;

class Program
{
	public static int Main(String[] args)
	{
		PhysicsWorld world = scope .();

		// The world defaults to a solid 16 x 12 m boundary. Disable it or call
		// SetWorldBounds(width, height) if your play area is larger.
		world.useWorldBounds = false;

		// Static ground box, centered on the origin: 20 m wide, 1 m tall.
		Rigidbody ground = world.AddBody(.Zero, isStatic: true);
		ground.AddBoxShape(20.0f, 1.0f);

		// Dynamic ball that falls onto it.
		Rigidbody ball = world.AddBody(.(0.0f, 10.0f), 1.0f);
		ball.SetCircleShape(0.5f, restitution: 0.6f, friction: 0.4f);

		for (int i = 0; i < 300; i++)
			world.Step(1.0f / 60.0f);

		Console.WriteLine(scope $"ball: {ball.position.x}, {ball.position.y}");
		return 0;
	}
}
```

`Step(dt)` advances the world exactly once with the delta you pass, which is what a lockstep or
rollback client should use. For interactive apps, `world.Simulate()` starts a fixed loop on a
background thread using `world.fixedDeltaTime` (60 Hz by default); call `world.Stop()` before
disposing the world. `Simulate()` is meant for the demo; embedded hosts call `Step()` themselves.

### Hosting and threads

- **Thread budget:** `workerCount` (constructor or `SetWorkerCount`) is the number of threads the
  world may use besides the one calling `Step()`.
- **Host scheduler:** `SetJobExecutor(executor)` runs the parallel stages on your own
  `IJobExecutor` (see its contract in `src/Threading/JobSystem.bf`); `null` returns to inline mode.
  Create the world with `workerCount: 0` first so no pool is spawned.
- **No threads (e.g. Web):** build with `BeefBuild -define=STAMPEDE_NO_THREADS`. Every world runs
  inline and `Simulate()` does not exist. `tools/golden_matrix.sh linux-nothreads` checks it.
- **Thread safety:** the thread that owns a world (normally the main thread) makes all calls on
  it, including queries and state calls. `Step()` may run on another thread or in a host job if
  nothing else touches the world until it returns. If that job belongs to the installed executor,
  the executor must support nested dispatch.

Use `--test-mt-parity` and `--test-hosting` to check worker and host-executor parity for a build.

Positions and rotations are interpolated between the last two physics ticks for smooth rendering:

```beef
float alpha = world.Alpha; // 0..1 between ticks; meaningful while Simulate() is running

Vector2D position;
float rotation;
if (ball.TryGetRenderTransform(alpha, out position, out rotation))
{
	// Draw the body at `position` with `rotation` radians.
}
```

Beef requires `out` variables to be declared before the call, as shown above.

`GetInterpolatedPose(id, alpha, out pose)` is the same query as a `BodyTransform`. A body that
was spawned or teleported (`SetPose`, `SetPosition`, `SetRotation`) shows its current pose at every
alpha until the step after. This data is never part of the state hash.

If you drive `Step` yourself, `FixedStepAccumulator` turns frame times into a step count and alpha:

```beef
FixedStepAccumulator clock = .();
int32 steps = clock.Advance(frameSeconds);
for (int i < steps)
	world.Step(clock.stepTime);
BodyTransform pose;
ball.GetInterpolatedPose(clock.Alpha, out pose);
```

Positions are the body origin; linear velocity is that of the center of mass. Dynamic bodies rotate
about the center of mass (static and kinematic ones about the origin), so an offset collider's body
origin orbits as it spins. Mass, density and center-of-mass edits keep the pose and both stored
velocities. Inertia is reported and overridden about the body origin.

`ApplyForceAtPoint` (lasts one step) and `ApplyImpulseAtPoint` take a world point; the lever arm is
measured from the center of mass. `SetKinematicTarget(position, rotation, ticks)` spreads a kinematic
move evenly over several steps, for targets that arrive less often than the world steps.

## Shapes and colliders

A body owns any number of colliders. Each keeps a stable per-body index (0 = the first ever
added), its own material, filter, sensor flag and density.

```beef
Rigidbody body = world.AddBody(.(0.0f, 3.0f), 2.0f);
body.AddCircleShape(0.3f, offset: .(-0.5f, 0.0f));
body.AddBoxShape(1.0f, 0.2f);

// Placed with a centre and local angle: circle, box, capsule (along local +X) or polygon.
ColliderSettings settings = .();
settings.friction = 0.8f;
ShapeId arm = world.AddCollider(body.id, ColliderDesc.Capsule(0.4f, 0.1f), .(0.0f, 0.5f), settings,
	localAngle: Math.PI_f * 0.5f);
ShapeId first = world.GetColliderShape(body.id, 0);

// Convex hull of up to 64 points, optionally with rounded corners.
Vector2D[4] points = .(.(-0.5f, 0.0f), .(0.5f, 0.0f), .(0.3f, 0.6f), .(-0.3f, 0.6f));
PolygonShape hull;
if (PolygonShape.FromPoints(points, out hull, radius: 0.05f))
	body.AddPolygonShape(hull);

// Terrain: a chain of segments, one- or two-sided.
Rigidbody terrain = world.AddBody(.Zero, isStatic: true);
Vector2D[3] ridge = .(.(-10.0f, 0.0f), .(0.0f, 1.0f), .(10.0f, 0.0f));
terrain.AddChainShape(ridge, isTwoSided: true);

// Live material and filter edits, per collider or (SetBody*) for every collider.
world.SetShapeFriction(arm, 0.2f);
world.SetBodyRestitution(body.id, 0.5f);
world.SetShapeFrictionCombine(arm, .Maximum); // Maximum > Multiply > Minimum > Average
world.SetBodyCollisionFilter(body.id, .(0x0004, 0xFFFFFFFF));
world.RemoveShape(first);
```

Rejected geometry leaves the world unchanged. Polygons must be finite, strictly convex with a single
winding, and small enough that their float area products do not overflow; edges shorter than 1 mm and
near-zero turns (cross product up to 1e-6) are refused. `ConvexDecomposition.Decompose` also refuses
outlines whose edges cross or touch, and leaves the piece list unchanged on failure.

## Bodies: motion, sleep, CCD and handles

Calls made between steps apply immediately.

```beef
world.SetMotion(body.id, .Kinematic);   // .Static, .Kinematic or .Dynamic; clears velocity and forces
world.SetKinematicTarget(body.id, .(2.0f, 1.0f), 0.0f);
world.SetMotion(body.id, .Dynamic);

world.SetMassProperties(body.id, 3.0f, .(0.0f, -0.1f), 0.5f); // mass, centre of mass, inertia
world.SetLinearDamping(body.id, 0.1f);
world.SetAngularDamping(body.id, 0.0f);  // the default is 0.5
world.SetSpeedLimits(body.id, 50.0f, 20.0f);
world.SetFreezeRotation(body.id, true);
world.SetContinuous(body.id, true);      // enable CCD eligibility for dynamic pairs

world.SetAllowSleep(body.id, false);
world.SetAllowSleep(body.id, true);
world.SleepBody(body.id);
world.WakeBody(body.id);

// Tokens are nonzero uint32 identities that are never reused.
uint32 token = world.GetBodyToken(body.id);
BodyId found;
world.TryGetBodyId(token, out found);
BodyStatus2D status;
world.TryGetBodyStatus(found, out status);
world.TryDestroyBody(found);             // false for a stale handle
```

The default world is a solid 16 x 12 m box; set `useWorldBounds = false` or call
`SetWorldBounds` for larger levels. CCD sweeps fast relative translation and rotation.
Against static or kinematic geometry, free dynamics qualify automatically. Pairs of
dynamics require a continuous flag on either body. With
`world.fixedOnlyAutomaticCcd = true`, static partners qualify automatically and other
pairs require exactly one flagged dynamic body. `SaveState` preserves this option.

`SetKinematicTarget` and `SetStepTarget` prescribe the body-origin pose, even across solid
obstacles. Eligible free dynamics respond to the surface velocity of moving obstacles,
and eligible prescribed sweeps report confirmed sensor transits. CCD uses the origin chord
and signed angular travel for targets, as does render interpolation. Free dynamics
use a center-of-mass chord. `SetPose` starts a new interval at the destination of a
teleport and moves any standing target to that destination.

The final tick of a target reaches the requested pose exactly under normal in-world
integration. The integration derives linear and angular velocity from the target
delta and time remaining, with linear velocity measured at the origin for kinematics
and at the center of mass for dynamic step motion. The final pose assignment retains
the resulting solver velocities for contacts. A target stays active until replaced or
cleared by a motion-kind change.

CCD resolves impacts in time order, then sweeps the remaining motion using the new
velocities. Equal times are ordered by collider pair and convex part. Impact
impulses use the contact material, including friction, restitution and conveyor
speed. Prescribed bodies keep their trajectories. Confirmed sensor crossings along
the realized path generate at most one enter and leave per collider pair per tick.
Translational sensor sweeps use a shallow overlap threshold so a grazing crossing
can report a transit. Overlaps below the sweep's numerical tolerance can be missed.
`GetCcdDiagnostics` reports the last completed tick's applied impacts, unresolved safe
stops, budget exhaustion and first applied impact fraction (1 when no impulse was
applied). The default budget is `PhysicsWorld.MaxCcdImpactsPerTick` (eight). An
unresolved cast keeps its safe prefix. If another hit would exceed the budget, affected
free paths hold at their last checked poses and retain their solved velocities.

A jointed, non-bullet dynamic body that already touches static geometry, and cannot reach
the target's mid-plane this tick, is left to the discrete solver instead of being stopped.
This keeps resting ragdolls together. A limb that creeps deeper over several ticks could
pass very thin geometry; mark such a body with `SetContinuous` (a bullet) to keep the CCD stop.

## Queries

Queries read the state between steps, from the thread that owns the world. List queries write
the first `hits.Length` results, return the total, and return -1 for invalid input.

```beef
RayHit[16] hits = default;
Span<RayHit> span = .(&hits[0], hits.Count);

RayHit closest = .();
if (world.Raycast(.(0.0f, 5.0f), .(0.0f, -1.0f), 20.0f, ref closest) == 1)
	Console.WriteLine(scope $"hit body {closest.bodyToken} at {closest.distance} m");

int along = world.RaycastAll(.(-10.0f, 1.0f), .(1.0f, 0.0f), 20.0f, span, mask: 0x0001);
int cast = world.QueryShape(ColliderDesc.Circle(0.5f), .(0.0f, 5.0f), 0.0f, .(0.0f, -1.0f), 10.0f, span);
int under = world.OverlapPoint(.(0.0f, 0.5f), span, sensors: true);
int inside = world.OverlapAABB(.(.(-1.0f, -1.0f), .(1.0f, 1.0f)), span);

Vector2D nearest;
world.ClosestPoint(shapeA, .(3.0f, 3.0f), out nearest);
ShapeDistance gap;
world.Distance(shapeA, shapeB, out gap); // negative distance = penetration depth
```

## Contact data and pair events

Pairs with a kinematic body and no dynamic one (kinematic vs static or kinematic) are skipped by
default. Set `world.reportFixedPairs = true` to get their contacts, sensor events and pair events,
for example a kinematic character entering a static trigger. It is a world setting, not saved state.

```beef
world.SetShapeContactEvents(shape, true, forceThreshold: 10.0f);
world.Step(1.0f / 60.0f);

Contact2D[64] contacts = default;
int contactCount = world.Contacts(.(&contacts[0], contacts.Count)); // points with impulses
ContactForceEvent[16] forces = default;
int forceCount = world.ContactForceEvents(.(&forces[0], forces.Count));
PairEvent[64] pairs = default;
int pairCount = world.PairEvents(.(&pairs[0], pairs.Count));       // started / stopped touching

uint32 token = world.GetBodyToken(bodyA);
bool touching = world.PairTouching(token, world.GetBodyToken(bodyB), sensor: false);

// Between steps, without integrating: refresh query data, re-detect contacts, list peers.
world.PrepareQueries();
world.RefreshContacts();
uint32[8] peers = default;
int peerCount = world.ProbeBodyContacts(token, .(&peers[0], peers.Count));
```

`PairEvents` report started and stopped transitions. `Step` replaces the event buffer, and
`RefreshContacts` can append transitions at the current poses without integrating or solving.
Refresh returns false before the first step or while a new body is waiting for its first step.
`ProbeBodyContacts` includes sleeping bodies in its current-pose results.

## Mass, density and gravity

A body's mass can be authored explicitly or derived from its colliders.

```beef
// Explicit mass: shared across the body's shapes by area * density.
Rigidbody crate = world.AddBody(.(0.0f, 4.0f), mass: 8.0f);
crate.AddBoxShape(1.0f, 1.0f);                  // density defaults to 1.0

// Density-derived mass: total mass = sum(shape area * density).
Rigidbody ball = world.AddBody(.(2.0f, 4.0f), computeMassFromDensity: true);
ShapeId shell = ball.AddCircleShape(0.5f, density: 2.5f);
Console.WriteLine(ball.mass);                   // pi * 0.5^2 * 2.5

world.SetShapeDensity(shell, 4.0f);              // applies now; wakes the body if the value changes
ball.mass = 3.0f;                                // explicit; leaves density mode
ball.SetMassFromDensity();                       // re-derive from the shapes
```

Density weights the compound distribution even in explicit mode: each shape receives
`mass * area * density / sum(area * density)`, so a dense small piece pulls the center of mass
toward itself instead of being averaged by area alone. Density zero makes a shape massless; segment
and chain shapes have zero area, so give those bodies an explicit mass. `Rigidbody.usesDensityMass`
reports the current mode.

Gravity is per world, and every body has a multiplier on it:

```beef
world.gravity = .(0.0f, -9.81f);    // any direction; this is the default
body.gravityMultiplier = 0.25f;     // alias of gravityScale; 0 = weightless, negative flips
```

The fixed timestep is per world as well:

```beef
world.fixedDeltaTime = 1.0f / 120.0f;  // or: world.tickRate = 120.0f
world.Step();                           // uses the world timestep
world.Step(1.0f / 60.0f);               // explicit delta still works
```

## Joints

All joints are created through `PhysicsWorld` (or the matching `Rigidbody` convenience method) and
return a `JointId` handle.

```beef
using Stampede2D.Joints;

Rigidbody anchor = world.AddBody(.(0.0f, 6.0f), isStatic: true);
anchor.AddBoxShape(0.4f, 0.4f);

Rigidbody plank = world.AddBody(.(2.0f, 6.0f), 1.0f);
plank.AddBoxShape(1.0f, 0.2f, restitution: 0.1f, friction: 0.6f);

// Hinge at the plank's left edge.
JointId hinge = world.AddRevoluteJoint(anchor.id, plank.id, .(1.5f, 6.0f));

// Optional motor and angular limits (radians).
world.SetJointMotor(hinge, true, speed: 2.0f, maxMagnitude: 40.0f);
world.SetJointLimits(hinge, true, lower: -1.0f, upper: 1.0f);

// A soft spring between two bodies, anchored at world points.
world.AddSpringJoint(anchor.id, plank.id, .(0.0f, 6.0f), .(2.0f, 6.0f),
	restLength: 1.5f, frequency: 4.0f, dampingRatio: 0.7f);

// Breakable weld: it snaps once the reaction force or torque exceeds a threshold.
JointId weld = world.AddWeldJoint(anchor.id, plank.id, .(1.5f, 6.0f));
world.SetJointBreakThresholds(weld, force: 500.0f, torque: 200.0f);

float force;
float torque;
if (world.TryGetJointReaction(weld, out force, out torque))
{
	// Inspect the current constraint load.
}

JointBreakEvent breakEvent;
for (int i = 0; i < world.GetJointBreakEventCount(); i++)
{
	if (world.TryGetJointBreakEvent(i, out breakEvent))
	{
		// React to the joint that just broke this tick.
	}
}
```

Available creation APIs include `AddDistanceJoint`, `AddSpringJoint`, `AddRevoluteJoint`,
`AddPrismaticJoint`, `AddWheelJoint`, `AddWeldJoint`, `AddFrictionJoint`, `AddMotorJoint`,
`AddMouseJoint`, `AddPulleyJoint`, `AddGearJoint`, `AddGrooveJoint`, `AddRatchetJoint`,
`AddDampedRotarySpring`, `AddRotaryLimit`, `AddSimpleMotor` and `AddGenericJoint`. The `*JointDef`
structs expose every parameter (anchors, limits, motors, springs, breakability, `collideConnected`)
for callers that need full control or deterministic joint creation.

For provider-style use there is also a narrower surface: `CreateFixedJoint` (two local anchor
poses), `CreateHingeJoint`, `CreateSliderJoint` (anchor and axis per body), `CreateRopeJoint` and
`CreateSpringJoint` (stiffness N/m, damping N s/m). These need two distinct bodies, at least one
dynamic (the joint is retired if that stops being true). `ConfigureJoint(joint, JointControls)`
validates and then replaces a hinge or slider's limits and force-based motor, and
`JointStatus(joint, out bits)` returns 1 (live), 0 (absent) or -1 (reserved, not yet applied).

Live joints can be edited with `SetJointAnchors`, `SetJointAxis` (slider) and `SetJointFrames`
(fixed). Edits, `SetPose` teleports and disabling a joint drop its cached impulses, so it restarts
cold. `SetPose(body, position, rotation, carryConnected: true)` moves the jointed dynamic bodies with
it. `JointReaction` reads the last solve's force and torque, and `JointBreakEvents(span)` returns the
last step's breaks with joint and body tokens (set thresholds with `SetJointBreakThresholds`).

## Ropes

`Rope.Build` creates a chain of capsule links pinned together with revolute joints. The first link is
pinned to a fixed world point, and all links share a negative collision group, so they collide with
the world but not with each other.

```beef
using System.Collections;
using Stampede2D.Ropes;

List<Rigidbody> links = scope .();
List<JointId> pins = scope .();

Rope.Build(world, .(-3.0f, 9.0f), .(3.0f, 9.0f), linkCount: 16,
	radius: 0.08f, links: links, joints: pins);
```

## Sensors, events and collision filtering

Mark any shape as a sensor to detect overlap without deflecting anything:

```beef
using Stampede2D.Colliders;
using Stampede2D.Collision;

Rigidbody trigger = world.AddBody(.(0.0f, 5.0f), isStatic: true);
ShapeId triggerShape = trigger.AddBoxShape(4.0f, 2.0f);
world.SetShapeSensor(triggerShape, true);

// After a Step():
SensorEvent sensorEvent;
for (int i = 0; i < world.GetSensorEventCount(); i++)
{
	if (world.TryGetSensorEvent(i, out sensorEvent))
		HandleOverlap(sensorEvent.sensorBody, sensorEvent.otherBody);
}

ContactEvent contactEvent;
for (int i = 0; i < world.GetContactEventCount(); i++)
{
	if (world.TryGetContactEvent(i, out contactEvent))
		HandleContact(contactEvent);
}
```

Event buffers are reused and valid only until the next `Step()`; copy anything you keep.

Collision filtering is Box2D-style: a pair collides when each side's category bit appears in the
other side's mask, and a non-zero group index overrides the mask test.

```beef
CollisionFilter playerLayer = CollisionFilter.Default;
playerLayer.categoryBits = 0x0001;
playerLayer.maskBits = 0x0002;

CollisionFilter ghostLayer = CollisionFilter.Default;
ghostLayer.categoryBits = 0x0002;
ghostLayer.maskBits = 0x0001;

ShapeId ghostShape = ghost.AddCircleShape(0.5f, filter: ghostLayer);
```

Filters are passed to the `Add*Shape` methods; the single-shape `Set*Shape` helpers use the default
filter.

### One-way platforms, conveyors and the contact filter

```beef
world.SetShapeOneWay(platformShape, .(0.0f, 1.0f)); // solid from above, open from below
world.SetShapeSurfaceVelocity(beltShape, 2.0f);     // top face carries toward +x

ContactFilterFunc filter = new (modification) => { /* enabled, friction, restitution, tangentSpeed */ };
world.SetContactFilter(filter);                     // the caller owns and deletes it
```

The filter is determinism-sensitive: it must be pure, using only its argument and data that every
peer and replay holds identically for that tick. It is not snapshotted. Sleeping pairs are not
examined, so wake bodies when the data it reads changes.

### Force fields and buoyancy regions

`SetShapeEffector` turns a sensor circle, box, capsule or polygon into a region: wind (`Effector2D.Wind`), point attraction or repulsion with falloff (`Radial`), replacement gravity (`Gravity`) or water with buoyancy, drag, flow and an optional surface level (`Fluid`, density in kg/m²). `SetBodyEffectorMask` picks which effector `layers` act on a body.

```beef
ShapeId water = pool.AddBoxShape(20.0f, 10.0f);
world.SetShapeSensor(water, true);
world.SetShapeEffector(water, .Fluid(2.0f, 4.0f, 1.0f));
```

Regions affect awake dynamic bodies only, fluid surfaces assume gravity along y, and overlapping colliders of one body each get their own buoyancy.
For simulated fluid particles, use [CPU particle fluids](#cpu-particle-fluids).

### Snap to platform

By default a body on a kinematic platform keeps its inertia when the platform starts or stops. Set
`body.snapToPlatform = true` (or `world.SetSnapToPlatform(id, true)`) to make it rest on the platform
as if it were still ground; stacked bodies need the option on each. `CharacterController2D.snapToPlatform`
is on by default; off, the ground slides out from under the character.

### Character controller

`CharacterController2D` is a kinematic move-and-slide capsule built on the public queries: slope limit, steps, ground snap, one-way platforms, riding kinematic platforms and pushing dynamic bodies. It is a plain struct holding all its state, so copy it next to the world snapshot for rollback.

```beef
CharacterController2D character = .();
character.position = .(0.0f, 1.0f);
// Each tick, after world.Step:
velocity.y = (character.grounded && velocity.y <= 0.0f) ? 0.0f : velocity.y;
velocity.y -= 9.81f * dt;
character.Move(world, velocity, dt);
```

Limits: +y is up; `stepHeight` must stay below `radius`; a capsule wedged between two steep faces is not reported grounded; one-sided segments and chains still push out a capsule that touches them from behind.

### Solver tunables

```beef
SolverSettings s = SolverSettings.HighQuality;
s.internalEdgeRemoval = true; // Optional for adjacent static box or polygon tiles.
s.speculativeDistance = 0.02f;
world.SetSolverSettings(s);
```

The default rigid solver uses one substep with eight velocity iterations and three
position iterations. `SolverSettings.HighQuality` starts from those defaults and
uses four substeps for lower stack compression and smaller joint and motor errors.
Both profiles settled the 20-crate column at 60 Hz. The simulation still detects
discrete contacts once per tick, so additional substeps mainly increase solver work.

Apply the preset during world setup, or copy `world.solverSettings` and change
`subSteps` to preserve custom tuning such as `internalEdgeRemoval` and
`speculativeDistance`. `SetSolverSettings` returns false for out-of-range values
and leaves the current settings in place. Set the same values on every peer and
replay. `SaveState` carries the settings. Snapshots and state hashes omit them.

## CPU soft bodies

Reserve one optional soft-body system per world with `EnableSoftBodies(SoftBodySettings)`.
Its particles, constraints and collision boundaries share limits across disconnected meshes.
Create vertices with `CreateSoftParticle`, then add stretch, signed-area or bend rows with
`AddSoftConstraint`. A particle with zero inverse mass is pinned. Use `SetSoftAnchor`
with a rigid body token and a point in body-origin coordinates to move a pin with that
body. Detaching or destroying the rigid body leaves the pin at its last sampled position.
Particle removal also removes incident rows. Shape removal releases its registered boundary
slot. `DisableSoftBodies` releases the reservation and invalidates its handles.

Call `RegisterSoftBoundary` with the tokens of boxes, circles, capsules or zero-radius convex
polygons to enable disk contacts. Use ordinary `Step()` or pass `fixedDeltaTime` to
`Step(float)`. The rigid step runs first and particle substeps must be at most 1/60 s.
Dynamic particles are active every tick. `AddSoftForce` accumulates force for the next
successful particle substep. Boundary impulses can wake a dynamic rigid body. Anchors
prescribe pin movement without transferring reaction impulses. Boundary sweeps sample rigid
geometry at its final pose. The particle stage supports disk-to-rigid collisions.

`TryGetSoftBodyStatus` reports activity, contact counts, truncation and the latest particle
stage result. On a numerical failure the rigid tick and successful particle substeps are
retained. `TryGetSoftContact` copies the latest completed tick's contact impulses in
particle-token then shape-token order. Rejected steps and between-tick edits preserve
those records until the next valid tick. `DebugLines(.SoftBodies, output)` draws disks
and constraint edges on request, with up to 1,024 soft-body lines.

World snapshots, byte state, snapshot rings and checkpoints carry the authored soft state,
pending forces and registered rigid tokens. A successful restore creates a new runtime pool.
Resolve saved particle tokens with `TryResolveSoftParticle` to obtain current handles.
Contacts and step status are regenerated by stepping. Checkpoints also keep pending rigid
commands. Reapply between-tick soft edits when replaying inputs from a history.

Run the headless triangle and ground example with
`./build/Release_Linux64/Example/Example --sample-soft-body`. Its source is
[Example/src/SoftBodySample.bf](Example/src/SoftBodySample.bf).

## CPU particle fluids

Enable one equal-mass fluid pool per world with `EnableFluids(FluidSettings)` from
`Stampede2D.Fluids`. The settings reserve particles, pairs, rigid boundary shapes and contact events.
Use `CreateFluidParticle`, `SetFluidParticle` and `RemoveFluidParticle` between ticks.
Register collider tokens with `RegisterFluidBoundary`. Boxes, circles, capsules and convex polygons
with zero skin radius support static, kinematic and dynamic contacts. A body may contribute several
supported shapes. Sensors and shapes excluded by the fluid collision filter are ignored.

Use `Step()` with the world's fixed timestep and substeps no greater than 1/60 s. The rigid solver
runs first. The particle stage follows each registered shape's translation across the tick using its
final orientation. Particle impulses change dynamic body velocity and spin for subsequent rigid
integration. Fluid contact has zero restitution and Coulomb friction bounded by the fluid and
shape friction settings. An eligible registered body receives particle reactions in place of legacy
`Effector2D.Fluid` buoyancy while the particle pool is populated. Other effectors remain available.
Use explicit tank geometry or the optional particle-center bounds in `FluidParameters`.

`TryGetFluidStatus` reports the result and committed substeps. A failed substep discards its particle
and rigid impulse changes. Earlier successful substeps and the rigid tick are retained.
`TryGetFluidContact` returns the last tick's contacts ordered by particle token and then collider
token. Each record sums the impulse on the particle across committed substeps, and status counts
records omitted when the buffer fills. Debug lines draw up to 1,024 particle outline segments.

Segments, chains, rounded polygons, angular boundary sweeps and fluid contact with soft-body or
cloth particles are unsupported. Fluids and deformables can share a world and react independently
to registered rigid boundaries. The fluid solver models approximate incompressibility in 2D.
Large pressure gradients, large coordinates and deeply overlapping geometry can require smaller
timesteps or adjusted starting geometry. Multiple fluid phases and a free-surface buoyancy model
are outside this solver's scope.

Snapshots, byte state and checkpoints retain the pool reservation, particle state and boundary
tokens. Restore creates a new runtime owner. Use `TryResolveFluidParticle` with a saved token to
obtain a current handle. Contact events and status are generated by the next step. Record immediate
fluid edits in host input history for replay. Run the headless fluid and debug-line sample with
`./build/Release_Linux64/Example/Example --fluid-sample`.


## Planar cloth

`BuildCloth` creates shared particle vertices, edge stretch rows, signed-area rows, and
opposite-vertex bend rows from CCW triangle indices. Thin strips use the same builder.
Pass `ClothMaterial.Default` for the default compliances. A zero inverse mass fixes a
vertex and `SetSoftAnchor` can attach that pin to a rigid body.

For tearing, reserve `seamCapacity` and author coincident copies on two boundary edges.
Each vertex copy owns its own particle state and pin. Two zero thresholds keep the
seam welded. Configure a relative opening strain or a reaction force in newtons to
tear. After two qualifying ticks, up to four pending seams open per tick in ascending
edge ID order. `ClothTearCount` and `TryGetClothTear` expose the completed records.
Tracked seam endpoints stay in the pool until `DisableSoftBodies`. Clearing soft
constraints retains the seam weld rows. A tear removes welds while preserving
particle IDs and masses.

Cloth solves in XY with in-plane bend resistance. Register rigid shape tokens with
`RegisterSoftBoundary` for disk contacts. Static and kinematic shapes affect the
cloth, and dynamic shapes receive the opposite impulse at the contact point. The
solver samples final rigid poses and point velocities. Sensors and filtered pairs
are excluded. Detach a body pin with `SetSoftAnchor(handle, 0)` and set a positive
inverse mass with `SetSoftParticle` to release the vertex.

Reserve `SoftBodySettings.clothContactCapacity` to enable discrete vertex-disk
self-contact within each authored mesh. Stretch and bend neighbors and vertices
joined by intact seam welds are excluded. Tears change the exclusions on the tick
they commit. The combined rigid and self-contact record capacities may total 1024.
`TryGetClothSelfContact` reads peak overlap geometry in particle-token order, and
`DebugLineMode.SoftBodies` draws the normals. `SoftBodyStatus.clothContactsSaturated`
reports a full record buffer. `clothCandidateLimitReached` reports a truncated
candidate sweep, which can leave overlaps unresolved in dense configurations.
Contacts are discrete samples of the vertex disks. Edges and triangle interiors
can cross between samples.

Snapshots, byte state, checkpoints and replay captures carry cloth membership, seam state and
published self-contacts. See the [format versions and compatibility policy](docs/api-stability.md#snapshot-format-policy).

`CapabilityReport.Current.extensions` includes `.Cloth` and `.ClothSelfCollision`.
From the Release Example executable, run `--sample-cloth` for a headless fold with
XY coordinates and a contact record, or `--test-cloth` for the regression fixtures.

## Rigid fracture

Queue a cut on a dynamic polygon body. These endpoints define a vertical cut through the
interior of the rectangle in body-local coordinates. The magnitude and threshold are supplied
by the host in matching units.

```beef
Rigidbody panel = world.AddBody(.(2, 3), mass: 8.0f);
Vector2D[4] corners = .(.(-2, -1), .(2, -1), .(2, 1), .(-2, 1));
panel.AddPolygonShape(corners);
if (world.TryQueueFracture(panel, .(0.5f, -2), .(0.5f, 2), 5.0f, 3.0f))
{
	world.Step(1.0f / 60.0f);
	FractureEvent[4] cuts = default;
	int committed = world.GetFractureEvents(cuts);
}
```

Queue admission and cut commitment are separate. A successful commit retires the parent and
publishes two fragment identities and their pre-solve motion. Attached joints break and can be read
with `GetFractureJointBreaks`. The cut uses a directed infinite line. At least one collider must
cross it, and both sides must retain a valid mass and inertia. A dynamic compound can contain up
to 16 sharp convex polygon colliders. Sensors, registered particle boundaries, rounded colliders,
prescribed poses and mass overrides are outside the fracture scope. The host chooses when and
where to cut. Joint and contact solving after the cut can change the fragments' motion.

Up to 256 cuts can be pending. Up to four commit per tick, and excess cuts keep their order for
the next boundary. Use `PhysicsCommand.Fracture` with explicit ordering keys for replay input.
Checkpoints preserve pending commands. Fracture event records are tick-local and clear on restore.
Run `--test-fracture-dynamics` for the compound, conservation, rejection and rollback examples.

## Debug lines

`DebugLines(mode, span)` writes world-space `DebugLine2D { a, b }` segments for your own renderer and
returns the total, which may exceed `span.Length`. It allocates nothing once warmed up.

```beef
DebugLine2D[] lines = scope .[4096];
int total = world.DebugLines(.Shapes | .Joints | .Contacts, lines);
for (int i < Math.Min(total, lines.Count))
	DrawLine(lines[i].a, lines[i].b);
```

Mode bits: `Shapes` (1), `Axes` (2), `Joints` (8), `Solver` (16, crosses at solver points), `Contacts` (32,
normals), `AABBs` (64), `Tree` (128), `Islands` (256, awake islands only). Contact bits show the last
`Step()`, so they are stale between `RestoreSnapshot` and the next step.

## Profiler, memory and diagnostics

Give the world a non-decreasing clock to time the 11 `Step()` stages; the unit is yours. Timings,
counters and diagnostics are never hashed or snapshotted.

```beef
world.profilerClock = => NowMicros; // function uint64()
world.Step();
uint64 solve = world.LastStepTimings[.VelocitySolve]; // also .Total
PhysicsCounters counters = world.GetCounters(); // bodies, awakeBodies, pairs, manifolds, colors, joints, treeNodes, queries
PhysicsMemoryStats memory = world.GetMemoryStats(); // bytes per subsystem and TotalBytes
world.Reserve(bodies, colliders, joints, pairs); // grow up front
```

`queries` counts since the last `Step`. Memory stats are list capacities (dictionaries by entry count),
without object headers, joint graph dictionaries or effector tables.

Invalid input is refused and recorded as `PhysicsDiagnostic { code, message, body }`. `DiagnosticCount`
is the total since `ClearDiagnostics()`; `Diagnostics(span)` copies the newest 64, oldest first.
Commands (including queued network commands) are checked when applied.

| Code | Reported when |
|------|---------------|
| `InvalidBody`, `InvalidShape`, `InvalidJoint` | a stale or foreign handle |
| `InvalidJointDefinition` | a joint could not be created (the failed `Add*Joint` still uses up a slot) |
| `InvalidJointSettings` | a joint setter, edit or configuration was refused, including a setter the joint type does not have (nothing changes or wakes) |
| `NonFiniteValue` | NaN in a command; infinity in motion, mass, position, gravity or joint speed, spring and pose values (infinite caps and limits mean "none") |
| `NegativeValue` | negative mass, density, reserve count or `SetJointSuspension` damping ratio |
| `InvalidDimension`, `InvalidGeometry` | a collider size or vertex list that cannot be used |
| `InvalidTimeStep` | `Step(dt)`, `fixedDeltaTime` or `tickRate` not positive and finite |
| `InvalidSettings` | solver, material, collider-option or world-bounds settings out of range, or an unknown `BodyMotion` |
| `InvalidQuery` | a query with unusable arguments (it returns -1 or false) |

Joint definitions with NaN anywhere, infinity outside caps and limits, or a negative damping ratio
create nothing (`InvalidJointDefinition`). Negative caps still clamp to 0 and negative break thresholds
are accepted as before. Not reported: `SetKinematicTarget`/`SetStepTarget` on the wrong motion type.

## Capabilities

Ask the library what this build supports instead of assuming; see
[API stability](docs/api-stability.md) for the stable surface and release policy.

```beef
CapabilityReport report = .Current;
bool chains = report.Supports(ColliderType.Chain);        // true
bool chainCasts = report.CanCast(ColliderType.Chain);     // false
bool fluids = report.extensions.HasFlag(.Fluids);         // world-owned CPU particle fluids
bool certified = !report.limits.HasFlag(.PlatformCertificationPending);
```

## Determinism, snapshots and rollback

Physics is stepped with the delta you provide, so a tick is a pure function of the current state and
the commands applied at that tick. Trigonometry is implemented in pure Beef (Cody-Waite range
reduction and float polynomials) instead of calling the host `libm`, so results do not depend on
glibc/ucrt/libSystem. The multi-threaded pipeline merges every parallel stage back in a fixed order,
and constrains contacts and joints with a deterministic greedy colouring pass.

### Cross-platform bit-exactness

The local gate compares Linux x86-64 Debug and Release builds with inline execution, one and
four built-in workers, and `STAMPEDE_NO_THREADS`. The native target matrix remains pending for
this source. Historical records in `Example/golden/matrix/` identify the source and execution method,
including Wine, emulator and Node runs. Before mixing targets in lockstep or rollback, collect
qualifying evidence for the same source on each host. See the
[platform matrix](docs/determinism.md#platform-matrix) for targets and commands.

Not supported: building with `FloatingPointMode = "Fast"` or `AllowFMA` (the compiler may then
reorder or fuse float operations differently per target), and body angles beyond about 3e9
radians (the float to int conversion in the trigonometry then differs by CPU).

```beef
// workerCount: -1 or omitted = automatic (logical CPUs - 1).
// workerCount:  0            = deterministic single-thread inline mode.
PhysicsWorld world = scope .(workerCount: 0);

world.SaveSnapshot();
for (int i = 0; i < 120; i++)
	world.Step(1.0f / 60.0f);
uint64 hash = world.ComputeStateHash();

// Rewind to the saved tick (used by rollback netcode).
world.RestoreSnapshot();
```

For host-owned buffers (and for loading into another world or process) use the byte-span state:

```beef
uint8[] state = scope uint8[world.StateSize]; // exact size right now
int written = world.SaveState(state);       // -1 if the span is too small
world.RestoreState(.(state, 0, written));   // exact bytes only; false leaves the world unchanged
```

The current byte state uses version 6 with rigid snapshot format 26. Checkpoints use version 7.
Readers require matching format versions. See the [snapshot format policy](docs/api-stability.md#snapshot-format-policy).
Byte state also carries gravity, fixed timestep, world bounds and solver settings. The contact filter
delegate and queued, not yet applied commands are not included. Tokens are never reused, so objects
spawned after a restore get new ones (ids repeat). `RestoreState` refuses input over
`maxStateBytes` (64 MiB), counts the bytes cannot hold, and broken indices or lists, leaving the
world unchanged. Rigid float values are not range checked and the checksum is not authentication: this is
defensive parsing, not an audited protocol, so do not load state from untrusted peers.

For rollback keep a `SnapshotRing` and record input in a `CommandLog`:

```beef
ring.Save(world);                       // every tick, before Step()
log.Queue(world, command);              // instead of world.QueueCommand
// late input for tick N:
if (ring.Restore(world, n))
{
	log.Replay(world, n);               // then Step() back up to the present
}
log.DiscardBefore(ring.OldestTick);
```

The ring holds the newest state in full and, for older ticks, only what changed, so sleeping bodies
cost no memory (`Save` itself still visits the whole world). `Replay` re-applies commands only; bodies
or shapes created or destroyed directly must be redone by the host. To chase a desync, compare
`ComputeSubsystemHashes()` (bodies, shapes, joints, pairs, queue, soft bodies, fluids) between peers, then pass two
`SaveState` outputs to `PhysicsWorld.DiffState` for the first differing field or soft-state byte.

To store or resume a replay, a checkpoint adds what `SaveState` leaves out: pending commands, the
configuration fingerprint, a host sequence number and your own data.

```beef
CharacterCheckpoint hero = scope .(1, &character); // or any ICheckpointPayload
ICheckpointPayload[1] hooks = .(hero);
List<uint8> checkpoint = scope .();
world.SaveCheckpoint(checkpoint, inputSequence, hooks); // between steps
CheckpointResult result = world.RestoreCheckpoint(checkpoint, hooks);
```

Restore changes nothing unless it returns `.Ok`. It needs the same contact filter id,
`reportFixedPairs`, `hostBehaviorId`, library version and one hook per stored payload. It replaces
the pending queue, so do not also `CommandLog.Replay` the same commands. Limits: 16384 commands and
64 payloads of 1 MiB each. Like `RestoreState`, it is not for untrusted input.

Every mutation that needs to be replayed should go through the command queue with an explicit
target tick and sequence id:

```beef
world.QueueCommand(PhysicsCommand.SetVelocity(ball.id, .(5.0f, 0.0f),
	targetTick: world.TickCount + 1, sequenceId: 42));
```

Commands are applied at the start of the step whose tick number matches `targetTick`, sorted by
`(targetTick, sequenceId)`, which keeps independent peers in lockstep.

The test suite verifies parity by running the same 512-body scene with different worker counts and
comparing hashes, and exercises snapshot/restore in the joint stress suite.

### Debug replay captures

Call `SaveReplayCapture(bytes, dt, seed, hooks)` between steps to capture the inputs for the
next step. The versioned envelope records the engine version, tick, configuration fingerprint,
timestep, seed, and host dependencies. Queued commands and versioned host payloads travel in
the checkpoint. Put mutable RNG state in a payload when it affects the replay.

Install the same host options, filter and payload hooks before calling
`RestoreReplayCapture(bytes, out info, hooks)`. On `.Ok`, run `Step(info.deltaTime)`. The Example
command can reproduce captures that use the default host configuration and have no filter or hooks.

```bash
./build/Release_Linux64/Example/Example --write-debug-capture /tmp/stampede-capture.bin
./build/Release_Linux64/Example/Example --replay-capture /tmp/stampede-capture.bin
```

Enable step diagnostics with `ConfigureStepDebug(witnessCapacity)`, using a capacity from 1 to
`PhysicsWorld.MaxCcdWitnesses`. `GetStepDebug(span, out stats)` returns the retained count and
copies as many witnesses as fit. The buffer retains the earliest selected solid path cutoffs in
resolution order, including the cutoff that triggers the impact cap. A confirmed cast can still
end in a safe stop. Each witness distinguishes a confirmed cast, applied impact and impact-cap
cutoff. Geometry is sampled on the sweep path at the cutoff. The CCD totals cover both solid
and sensor casts, and include distance evaluations and TOI loop exhaustion.

Solver statistics cover the final discrete substep before CCD. They include contact points,
joint rows, blocks, colors, the largest projected contact normal velocity error in m/s, and the
largest contact penetration above linear slop in meters. Set capacity to 0 to release the buffer
and disable collection. Diagnostics have no effect on snapshots, configuration fingerprints or
state hashes.

## Performance notes

Run `Example --bench` from the Release build for scene timings, sampled tail latency, heap calls
and worker comparisons. `Example --test-baseline` measures the fixed live-contact workload and
checks solver quality and warmed allocations. The [benchmark archive](docs/benchmarks.md) records
its source and host. Compare timings only for matching scenes, worker counts and solver settings.

## How it works

The step pipeline is laid out for cache locality and deterministic parallelism:

1. Velocity integration over struct-of-arrays body slots.
2. Parallel AABB refresh, then a serial AABB-tree broadphase.
3. Narrowphase over disjoint candidate-pair slices, merged back in pair order.
4. Serial wake propagation, contact/sensor event collection and greedy constraint-graph colouring.
5. Colour-major constraints: serial warm start, parallel per-colour velocity iterations, parallel
   position integration and parallel NGS position correction.
6. Serial CCD on the resulting motion paths, then any enabled soft-body and fluid solvers.
7. Publish contacts and caches, update rest timers in parallel, resolve island sleep serially and
   publish render state.

Supporting pieces:

- `BodyStorage` / `ShapeStorage` / `JointStorage` — generation-checked handles (`BodyId`,
  `ShapeId`, `JointId`) over flat arrays.
- `ImpulseSolver` — warm-started sequential impulses with friction and rolling resistance.
- `ConstraintGraph` — deterministic greedy colouring across contacts *and* joints.
- `JobSystem` — persistent worker pool with chunked range claiming and an inline fallback.
- `PhysicsSnapshot` / `StateHasher` — flat serialization and FNV-based state hashes.
- `PhysicsSettings` — constants for default gravity, timestep, iteration counts, slop and sleep
  tolerances. Each world can override gravity, timestep and supported solver settings at runtime.

## Project layout

```
src/                 Core library (no external dependencies)
  Bodies/            SoA body storage, Rigidbody handle, command queue
  Colliders/         Shapes, AABB, collision filters
  Collision/         Broadphase, narrowphase, manifolds, solver, events, colouring
  DataTypes/         Vector2D, Rotation2D
  Globals/           PhysicsMath (deterministic trig), PhysicsSettings
  Joints/            Joint definitions, storage, solver and all joint types
  Characters/        Kinematic character controller
  Debug/             Debug lines, counters, memory stats, diagnostics
  Deformables/       Soft particles, constraints, cloth, seams and rigid coupling
  Effectors/         Wind, radial, gravity and fluid regions
  Fluids/            Particle fluid solver, neighbors and rigid boundaries
  Fracture/          Ordered cuts, fragments and joint-break records
  Interpolation/     Fixed-step accumulator
  Queries/           Ray, shape and contact queries, CCD, pair events
  Ropes/             Rope builder
  Serialization/     Snapshots, byte state, checkpoints and config fingerprints
  Threading/         JobSystem
Example/src/         raylib demo, visualizers and headless test suites
docs/                Determinism, API stability and Tallow provider mapping
tools/amalgamate.py  Generates the single-file distribution
Stampede2D.single.bf Whole library as one drop-in file (generated)
```

## Status and limitations

- 2D only, and pre-1.0: the API may change.
- CCD starts from the tick's motion chords after the discrete solve. Joint rows,
  position corrections and the built-in bounds planes still run on their regular
  discrete schedule. A large impact on a jointed body can leave constraint error
  for the next tick. Finite angle precision, initial overlap and angular encounters
  rejected by one-sided or contact-filter rules limit sweep coverage.
- At default solver settings, an anchored two-weld span holds the tested 100:1 load
  within 3 mm and 3 mrad. Longer spans and floating assemblies still iterate
  between weld blocks.
- The core library ships no renderer; the `Example` shows one way to draw bodies with raylib, and
  `world.GetBodySlotCount()` / `world.GetBodyIdAtSlot(slot)` let any renderer iterate live bodies.

## License

MIT — see [LICENSE](LICENSE).
