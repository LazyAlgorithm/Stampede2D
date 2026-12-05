# API stability

`Stampede2D.Version` (`Major`, `Minor`, `Patch`, `Text`) is currently **0.10.0**. Before 1.0 a
minor release may break source compatibility, behaviour or saved state; a patch release should not.

0.10.0, compared with 0.9.0: dynamic bodies turn about their centre of mass (velocity is that of
the centre of mass), rigid welds correct their whole error, `fixedOnlyAutomaticCcd` was added and
simulation results differ. The byte-state format adds world-owned soft-body and fluid sections.
The soft-body section includes cloth seam reservations, welds, pending tears, mesh membership
and self-contact records. The current format versions are listed below.
Checkpoint 7 applies the registered-boundary exclusion and defers fracture commands
that exceed the per-step commit cap. Checkpoint 6 is rejected before restore.
States and checkpoints from the preceding layouts require their matching build.

## Inventory

Beef has no "internal across files" level that fits the engine, so many types are `public` without
being API. `--test-capabilities` fails when a public type in `src/` is missing from these lists.

### Stable

Intended to keep source compatibility from 1.0:

- World and handles: `PhysicsWorld`, `Rigidbody`, `BodyId`, `ShapeId`, `JointId`.
- Math: `Vector2D`, `Rotation2D`, `AABB`, `Scalar`.
- Bodies and commands: `BodyMotion`, `BodyStatus2D`, `BodyTransform`, `MassMode`, `PhysicsCommand`,
  `PhysicsCommandType`, `WorldBoundsMode`.
- Shapes: `ColliderType`, `ColliderDesc`, `ColliderSettings`, `CollisionFilter`, `CombineRule`,
  `CircleShape`, `BoxShape`, `CapsuleShape`, `PolygonShape`, `SegmentShape`, `ChainShape`,
  `ConvexDecomposition`.
- Joints: `JointType`, `JointFlags`, `JointDofMode`, `GenericAxis`, `JointControls`,
  `JointConfigError`, `JointBreakEvent`, `AuxJoint`, `AuxJointDef`, and for each kind its data and
  definition: `DistanceJoint`, `DistanceJointDef`, `RevoluteJoint`, `RevoluteJointDef`,
  `PrismaticJoint`, `PrismaticJointDef`, `WheelJoint`, `WheelJointDef`, `WeldJoint`, `WeldJointDef`,
  `FrictionJoint`, `FrictionJointDef`, `MouseJoint`, `MouseJointDef`, `PulleyJoint`,
  `PulleyJointDef`, `GearJoint`, `GearJointDef`, `MotorJoint`, `MotorJointDef`, `GrooveJoint`,
  `GrooveJointDef`, `RatchetJoint`, `RatchetJointDef`, `GenericJoint`, `GenericJointDef`,
  `DampedRotarySpringDef`, `RotaryLimitDef`, `SimpleMotorDef`.
- Queries, contacts and events: `RayHit`, `ShapeDistance`, `Contact2D`, `ContactEvent`,
  `ContactForceEvent`, `SensorEvent`, `PairEvent`, `ContactModification`.
- Replay: `ProviderCapabilities`, `CommandLog`, `SnapshotRing`, `ICheckpointPayload`,
  `CharacterCheckpoint`, `CheckpointInfo`, `CheckpointResult`, `ReplayCaptureInfo`, `StateDiffKind`, `SubsystemHashes`.
- Helpers: `SolverSettings`, `Effector2D`, `EffectorType`, `EffectorFalloff`,
  `CharacterController2D`, `FixedStepAccumulator`, `Rope`, `IJobExecutor`, `RangeBodyFunc`.
- Debugging and reports: `DebugLine2D`, `DebugLineMode`, `PhysicsDiagnostic`, `DiagnosticCode`,
  `PhysicsCounters`, `PhysicsMemoryStats`, `StepTimings`, `StepStage`, `StepDebugStats`, `CcdWitness`, `Version`,
  `CapabilityReport`, `CcdFeatures`, `QueryFeatures`, `ReplayFeatures`, `ThreadingFeatures`,
  `ExtensionFeatures`, `CapabilityLimits`.

Public members of these types are covered, as are the token rules (nonzero, never reused) and the
bit values of the flag enums. Not covered: members that expose an implementation type (for example
`TryGetJointMeta`, `TryGetBodyExtras`), `ReserveJointSlot`, `ValidateConstraintColoring`,
`ComputeBroadphasePairs`, the constraint, manifold-cache and buffer-capacity counters, and raw
struct fields holding accumulated solver impulses.

Removed before 1.0 (breaking): the sweep-and-prune broadphase, so `BroadphaseKind`,
`BroadphaseSAP` and `PhysicsWorld.broadphaseKind` are gone. The AABB tree, already the default,
emits the same pairs. `CommandQueue.ExtractDue` lost its `includeFractures` argument.

### Implementation-public

Free to change in any release: `BodyStorage`, `BodyExtras`, `BodyFlags`, `ShapeStorage`,
`ShapeMeta`, `JointStorage`, `JointMeta`, `JointSolver`, `JointRowInfo`, `ConstraintBlock`,
`ConstraintBlockKind`, `ConstraintRow`, `ConstraintItem`, `ConstraintItemKind`, `ConstraintGraph`,
`ImpulseSolver`, `ContactConstraint`, `ContactManifold`, `ContactPoint`, `WarmStartImpulse`,
`GearTerms`, `CollisionDetector`, `CombineRules`, `BroadphaseTree`, `AABBTree`,
`PairState`, `PhysicsEventBuffer`, `JointEventBuffer`, `CommandQueue`, `JobSystem`,
`PhysicsSnapshot`, `StateHasher`, `TokenSource`, `PhysicsMath`, `PhysicsSettings`.

The world-owned CPU soft-body API uses `SoftBodySettings`, `SoftBodyStatus`, `ParticleHandle`,
`ParticleDef`, `ParticleState`, `ParticleStorageStats`, `ParticleResult`, `SoftConstraintKind`,
`SoftConstraintRow` and `SoftBoundaryContact`. The planar cloth API adds `ClothTriangle`, `ClothMaterial`,
`ClothSeamDef`, `ClothTear` and `ClothSelfContact`. These are provisional before 1.0.
`ParticleStorage`, `SoftConstraints` and `SoftRigidCoupling` are implementation-public
standalone stages. Their caller owns their lifetimes and persistent state. A standalone
coupling's `Step()` requires a world with the world-owned system disabled.

`FluidStorage` is an implementation-public standalone stage with caller-owned lifetime.
Its provisional types are `FluidParameters`, `FluidNeighborResult`, `FluidNeighborPair`,
`FluidNeighborStats`, `FluidStepResult` and `FluidStepStats`. Pair ordinals refer to the
current token-ordered particles and expire after a successful pool mutation.
`Step` advances one fixed substep of up to 1/60 s and publishes the final neighbors.
A failed substep preserves the particle state and last published pairs.
The provisional world-owned API adds `FluidSettings`, `FluidStatus`, `FluidContact` and
the `PhysicsWorld` fluid lifecycle, particle, boundary and contact methods documented in the README.

`FractureGeometry` is an implementation-public helper for splitting a sharp convex polygon
along a directed line in local coordinates. A successful split returns two validated
`PolygonShape` values in negative, then positive, side order.

The provisional rigid fracture API uses `PhysicsWorld.TryQueueFracture` or
`PhysicsCommand.Fracture` with the ordered command queue. The host supplies the measured
damage or impulse magnitude, its threshold in the same units, and two body-local points
defining a directed infinite cut. A magnitude at or above the threshold requests a split
at the next applicable step boundary. Apply any physical impulse separately. Submit related
mutations through the same ordered queue for lockstep sequencing.

A dynamic body with up to 16 sharp convex polygon colliders can split into two bodies.
Each crossing collider is clipped, and a collider wholly on one side follows that fragment.
At least one collider must cross the line. Both sides must have positive density-weighted
mass and usable rotational inertia. The source can use explicit mass or mass from density.
Prescribed poses, mass overrides and additional point mass are outside the supported scope.
Collider material, filter and density follow each piece. The source identities retire.
Children inherit the source pose and rigid velocity field and start awake. Attached rigid
joints, including dependent gears, break. Sensor colliders and colliders registered as
deformable or fluid boundaries are ineligible for fracture.

Each command can limit peak body and shape slots, including source slots during creation.
The shape limit applies to both collider metadata and polygon storage. Invalid cuts and
exhausted slot budgets leave topology and identities intact. The queue holds up to 256
fracture commands, and one step commits up to four cuts with two children each. Remaining
cuts retain their command order and are revalidated at the next step boundary.
Use the boolean handle API for local queue admission feedback. With `QueueCommand`, hosts
supply unique ordering keys and keep submissions within the pending cap.

`FractureEvent` records the pose, local cut, magnitude, threshold and pre-solve source and child motion in
`FractureFragment` values. `FractureJointBreak` records carry retired joint and endpoint
identities. Use `GetFractureEvents` and `GetFractureJointBreaks` to copy the retained prefix
and get the full count. A successful step replaces these records, and restore clears them.
The event step number matches the completed `TickCount`. Hosts can use the pre-solve pose
and local cut for debug drawing. Ordinary contact constraints govern the fragments after
the commit, including at their shared seam.

Also not promised across versions: simulation results. State hashes are comparable only between
builds of the same version.

## Compatibility and deprecation

- Before 1.0 (now): a minor release may break source, behaviour or saved state, and must say so
  here. A patch release should break none of them.
- From 1.0: source breaks in stable API need a major release. Simulation results may change in a
  minor release, never in a patch release.
- A stable member is deprecated before removal: marked `[Obsolete]` with its replacement, kept
  working for at least one minor release, then removed (from 1.0, only in a major release).
- Adding an enum value or a struct field is not a break. Handle unknown values and build
  definitions from their factory or default, not positionally.

```beef
// docs/api-stability.md: how a deprecated member is declared.
[Obsolete("Use NewName; removed no earlier than the next minor release", false)]
public static int OldName() => NewName();
public static int NewName() => 1;
```

## Capability report

`CapabilityReport.Current` states what this build does: shapes, castable shapes, joints, CCD,
query, replay and threading features, hard limits, format versions and known limitations. A bit
means the feature exists and its tests pass, not that it is exact or certified on every target.
`extensions` includes `.SoftBodies` for the world-owned CPU simulation, lifecycle and persistence,
`.Cloth` for planar cloth with tearing, `.ClothSelfCollision` for opt-in vertex-disk contact, and
`.Fluids` for world-owned CPU particle fluids and convex rigid coupling, and `.Fracture` for
queued sharp-polygon cuts. `.PlatformCertificationPending` remains set for this build.

```beef
CapabilityReport report = .Current;
bool chains = report.Supports(ColliderType.Chain);        // true
bool chainCasts = report.CanCast(ColliderType.Chain);     // false
bool fluids = report.extensions.HasFlag(.Fluids);         // world-owned CPU particle fluids
bool certified = !report.limits.HasFlag(.PlatformCertificationPending);
```

`world.Capabilities` (`ProviderCapabilities`) is the separate, narrower rollback contract.

## Snapshot format policy

- `SaveState` bytes start with `PhysicsWorld.StateMagic` and `StateVersion` (6), followed by the rigid
  snapshot (`PhysicsSnapshot.FormatVersion` 26), soft-body and fluid sections, section lengths and settings.
- Only the exact versions load. `RestoreState` returns false and leaves the world unchanged
  otherwise. There is no migration.
- `FormatVersion` is bumped once per change that alters the snapshot layout, `StateVersion` when
  the header or trailer changes.
- State is for rollback, join-in-progress and desync diagnosis between identical builds. It is
  **not a save-game format**: store your own level and gameplay data for that.
- All peers in a session must run the same library version.
- Replay checkpoints carry `CheckpointVersion` (7); bump it when the layout or any `PhysicsCommand`
  or `CharacterController2D` field changes. `ConfigFingerprintVersion` (5) is bumped when the
  fingerprint's inputs or encoding change. Only matching versions are accepted.
- Debug replay captures carry `ReplayCaptureVersion` (1) and the exact library version.
  Bump the capture version when its header or metadata layout changes. The enclosed checkpoint
  retains its own version and validation checks.
- A release that changes any of these versions lists the change at the top of this file.

## Release criteria

Every release:

1. Release build; `--test-all`, `--test-tallow-contract`, `--test-mt-parity`, `--test-baseline`
   and `--golden-hash --check` pass; `python3 tools/amalgamate.py --check` is clean.
2. A `STAMPEDE_NO_THREADS` build gives the same golden hashes.
3. Golden hash changes are intentional and explained; format versions and `Version` are updated.
4. The platforms it claims have current qualifying records (`tools/platform_evidence.py --report`),
   or the release notes name the unverified ones.

1.0 additionally needs all requested CPU extensions to pass their gates, complete platform
certification and a final release gate. The version stays at 0.10.0 while platform certification
is pending.
