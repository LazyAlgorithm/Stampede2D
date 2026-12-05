# Tallow `PhysicsWorld2D` on Stampede2D

How a provider adapter would implement each member of Tallow's
`Engine/src/Physics/PhysicsWorld2D.bf` (audited 2026-12-02). The adapter is not part of this
repository. `Example --test-tallow-contract` replays Tallow's provider tests through a test-only
facade built on this mapping (`Example/src/TallowConformanceTests.bf`); it is not Tallow itself.

`world` is a Stampede2D `PhysicsWorld`. Unless noted, Stampede2D takes `BodyId` / `ShapeId` /
`JointId` while Tallow passes `uint32` tokens: use `GetBodyToken` / `GetJointToken`, and keep a
token-to-handle map in the adapter (`TryGetBodyId` / `TryGetJointId` are linear scans).
"Collider N" means `world.GetColliderShape(body, N)`.

## Adapter setup and rules for every call

- `world.useWorldBounds = false` (the default world is a solid 16 x 12 m box).
- `world.fixedOnlyAutomaticCcd = true`: Tallow's CCD rules (flag-off sweeps against static only,
  no bullet-vs-bullet).
- `world.reportFixedPairs = true`: Tallow reports contacts and sensors between static and
  kinematic bodies. It is not saved state, so set it on every replaying world.
- Raise `SolverSettings.restitutionThreshold` to 1.0: at the default 0.25, a resting body with
  restitution 0.5 or more keeps micro-bouncing and never sleeps.
- Create bodies with `computeMassFromDensity: true` and set collider density to `mass / area`,
  so each collider owns its mass as Tallow expects.
- Always pass friction, restitution and damping. Stampede2D defaults differ; in particular
  angular damping defaults to 0.5, so set it to Tallow's value (default 0).
- Most Stampede2D setters return nothing and ignore stale handles: validate first
  (`IsBodyValid`, finite and range checks) to produce Tallow's `false` / `0` / `-1`.
- Many setters wake the body even for an unchanged value: compare first where Tallow requires
  "equal values preserve sleep".

## World and stepping

| Tallow | Stampede2D | Semantics and differences |
|---|---|---|
| `BackendProvider` | adapter | No engine counterpart. |
| `SetGravity` | `world.gravity = g` | Default `(0, -9.81)` in both. |
| `Step(dt)` | `world.Step(dt)` | Returns nothing; reject non-finite or non-positive `dt` in the adapter. Use `workerCount` / `SetJobExecutor` for threading. |
| `PrepareQueries` | `PrepareQueries()` | Queries also refresh lazily. |
| `RefreshContacts` | `RefreshContacts()` | False before the first step or while a new body awaits one. Pairs with no awake body are not reported. |

## Bodies and colliders

| Tallow | Stampede2D | Semantics and differences |
|---|---|---|
| `CreateBody`, `CreateConfiguredBody` | `CreateBody`, `SetMotion`, `AddCollider(body, ColliderDesc, centre, ColliderSettings, localAngle)`, then the setters below | **Capsule:** Stampede2D's lies along local +X, Tallow's along +Y: add π/2. `ColliderDesc` takes full width/height for boxes. |
| edge chain shape | `AddChainShape(..., isTwoSided: true)` | No centre/angle arguments: transform the points first. Zero area: give a dynamic body its mass with `SetAdditionalMass`. |
| `CreateConfiguredPolygonBody` | `AddCollider` with `ColliderDesc.Polygon`, or `PolygonShape.FromPoints` + `AddPolygonShape` | `ColliderDesc` truncates beyond 64 points and expects a convex outline; use `FromPoints` for Tallow's convex-hull rule. |
| `CreateEmptyBody` | `CreateEmptyBody` | Explicit mass; added colliders start at index 0, Tallow expects 1. **Adapter offsets indices.** |
| `AddCollider`, `AddPolygonCollider` | `AddCollider` | Returns a `ShapeId`; the per-body index is stable and never reused. |
| `ColliderCount` | `GetShapeCount` | |
| `SetColliderMass` | `SetShapeDensity(shape, mass / area)` | Density, not mass; the adapter keeps each area. |
| `SetColliderFriction` / `Restitution` | `SetShapeFriction` / `SetShapeRestitution` | |
| `SetColliderFrictionCombine` / `RestitutionCombine` | `SetShapeFrictionCombine` / `SetShapeRestitutionCombine` | Same enum order and priority; default `Average`. |
| `SetColliderFilter` | `SetShapeCollisionFilter(shape, .(membership, mask))` | Zero membership *and* mask means "default filter" in Stampede2D: **adapter must substitute** (for example a negative group) to mean "nothing". |
| `SetColliderSensor` | `SetShapeSensor` | |
| `SetCollisionFilter`, `SetSensor`, `SetFriction`, `SetRestitution`, `Set*Combine` (body level) | the `SetShape*` call on collider 0 | `SetBody*` variants change **every** collider, so do not use them here. |
| `SetMass` | `SetShapeDensity` on collider 0 | `world.SetMass` sets the total and leaves density mode. |
| `SetGravityScale` | `SetGravityScale` | |
| `SetLinearDamping` / `SetAngularDamping` | same names | |
| `SetContinuous` | `SetContinuous` | Call `WakeBody` after a changed flag to match the facade's wake behavior. With `fixedOnlyAutomaticCcd`, fast free dynamics qualify against static colliders automatically. The flag adds kinematic and unflagged dynamic partners. CCD includes relative translation and rotation, including eligible prescribed motion. |
| `SetFreezeRotation` | `SetFreezeRotation` | **Difference:** stored spin is not cleared and `SetAngularVelocity` still stores a value; the adapter zeroes both. |
| `SetAllowSleep` | `SetAllowSleep` | |
| `SetMotion` | `SetMotion(body, motion)` | Same clearing rules. Joints are kept, even with no dynamic end. |
| `BodyStatus` | `TryGetBodyStatus` | Same bits 1-16; -1 when false. Mask off bit 32 (`OutOfWorld`), and the CCD bit 2 on static bodies. |
| `DestroyBody` | `TryDestroyBody` | Also destroys its joints. |
| `GetPose` | `TryGetPosition`, `TryGetRotation` | |
| `SetPose` | `SetPose` | Teleport; wakes what slept against the old pose. |

## Motion and forces

| Tallow | Stampede2D | Semantics and differences |
|---|---|---|
| `GetVelocity` / `SetVelocity` | `TryGetVelocity`, `TryGetAngularVelocity` / `SetVelocity`, `SetAngularVelocity` | |
| `Push` | `ApplyForce`, `ApplyImpulse`, `ApplyTorque`, `ApplyAngularImpulse` | Ignored for non-dynamic bodies; the adapter returns false. Forces last one step. |
| `PushAtPoint` | `ApplyForceAtPoint`, `ApplyImpulseAtPoint` | Lever arm and rotation pivot are the center of mass, as in Tallow. |
| `SleepOperation` | `BodySleepOperation` | 0 sleep, 1 wake, 2 query. A refused sleep still returns true: answer 0 with `IsBodySleeping`. |
| `WakeBody` | `WakeBody` | |
| `SetKinematicTarget` | `SetKinematicTarget(body, position, angle)`; `SetStepTarget` for dynamic step motion | The target prescribes the body-origin endpoint. Eligible free dynamics respond to the moving surface and eligible sensors receive swept transits. |

## Queries and contacts

Queries use `mask` against collider category bits and `exclude` as a body token, like Tallow.
`RayHit` carries `bodyToken`, `colliderIndex`, `distance`, `point`, `normal`.

| Tallow | Stampede2D | Semantics and differences |
|---|---|---|
| `Raycast` | `Raycast` | Returns 1/0/-1 with a `RayHit`; Tallow wants the token (0 = none). |
| `RaycastHit` | `Raycast` | |
| `RaycastAll` | `RaycastAll` | Sorted by distance, token, collider; total count; -1 invalid. Any nonzero direction is normalised; reject non-unit directions in the adapter if required. |
| `QueryShape` | `QueryShape(ColliderDesc, centre, angle, direction, distance, hits, ...)` | Same capsule rotation as above. No edge-chain query shape. |
| `Contacts` | `Contacts(span, includeSensors: true)` | `normalImpulse` is Tallow's `impulse`. Lower token is `bodyA`; normal points from B to A (check the sign in P18). |
| `PairEvents` | `PairEvents` | `isSensor`, `started`, `removed`. |
| `PairTouching` | `PairTouching` | |
| `ProbeBodyContacts` | `ProbeBodyContacts(token, span)` | Ascending tokens, deduplicated; -1 for a stale token. Detects at current poses rather than reading the last detection. |
| `DebugLines` | `DebugLines((DebugLineMode)mode, span)` | `DebugLine2D` is two `Vector2D`, layout-compatible. Tallow's colliders 1, axes 2, joints 8, contacts 16 are `Shapes`, `Axes`, `Joints`, `Solver`. |

## Joints

| Tallow | Stampede2D | Semantics and differences |
|---|---|---|
| `CreateJoint` Hinge / Rope / Spring | `CreateHingeJoint` / `CreateRopeJoint` / `CreateSpringJoint` | Two distinct bodies, at least one dynamic; `.Invalid` otherwise. Spring: N/m and N s/m. |
| `CreateJoint` Fixed / Slider | `CreateFixedJoint` with zero angles / `CreateSliderJoint` | |
| `CreateFixedJoint` | `CreateFixedJoint(a, b, BodyTransform, BodyTransform, collide)` | Does not teleport. |
| `CreateSliderJoint` | `CreateSliderJoint` | |
| `ConfigureJoint` | `ConfigureJoint(joint, JointControls)` | `JointConfigError` maps to the first four `PhysicsJointError2D` values. |
| `JointStatus` | `JointStatus(joint, out bits)` | 1 live, 0 absent, -1 reserved. |
| `DestroyJoint` | `TryDestroyJoint` | |

## Fixed-joint accuracy

Rigid welds (`CreateFixedJoint`) correct pose error without slop. The fixed-joint
contract and the anchored two-weld span with a 100:1 downstream load meet the
0.003 m and 0.003 rad targets at 60 Hz with 8 velocity iterations, 3 position
iterations and one substep. Two rigid welds with an immovable or kinematic
anchor and two fully mobile links can share a solver block. Each joint keeps
its own reaction and break thresholds. Longer spans and floating assemblies
still iterate between weld blocks. Other rigid joints retain their existing
linear and angular slop.

## Tallow data types

`PhysicsPose2D` maps to position + angle (`BodyTransform`); `PhysicsMotion` to `BodyMotion` (map by
name, not by value); `PhysicsVelocity2D` to the two velocity calls. Angles are counter-clockwise
radians, units metres, kilograms and seconds.

## Beyond the provider contract

For rollback and lockstep, which Tallow refuses for 2D bodies today: `SaveState`, `RestoreState`,
`Capabilities`, `ComputeStateHash`, `SnapshotRing`, `CommandLog`. See
[determinism.md](determinism.md).
