# API stability

`Stampede2D.Version` (`Major`, `Minor`, `Patch`, `Text`) is currently **0.10.0**. Before 1.0 a
minor release may break source compatibility, behaviour or saved state; a patch release should not.

0.10.0, compared with 0.9.0: dynamic bodies turn about their centre of mass (velocity is that of
the centre of mass), rigid welds correct their whole error, `fixedOnlyAutomaticCcd` was added and
`StateVersion` is 2. Simulation results differ.

## Intended to stay stable

- `PhysicsWorld`'s documented methods (the ones in the README) and the `Rigidbody` handle.
- The handle types `BodyId`, `ShapeId`, `JointId`, and the token rules: nonzero, never reused.
- The value types that cross the API: `Vector2D`, shape and joint definitions, query hits,
  contact, event, diagnostic and debug-line structs.
- Bit values of `BodyStatus2D`, `DebugLineMode` and `CombineRule`.

## Not stable

Public only because Beef needs it, and free to change in any release: storage and solver types
(`BodyStorage`, `ShapeStorage`, `JointStorage`, `ImpulseSolver`, `JointSolver`,
`ConstraintGraph`, `CollisionDetector`, the broadphase types), `PhysicsSnapshot` internals,
`PhysicsSettings` constants, and counters such as `GetReusableBufferCapacity()`.

Also not promised across versions: simulation results. State hashes are comparable only between
builds of the same version.

## Snapshot format policy

- `SaveState` bytes start with `PhysicsWorld.StateMagic` and `StateVersion` (2, header and
  settings trailer), followed by a snapshot carrying `PhysicsSnapshot.FormatVersion` (26).
- Only the exact versions load. `RestoreState` returns false and leaves the world unchanged
  otherwise. There is no migration.
- `FormatVersion` is bumped once per change that alters the snapshot layout, `StateVersion` when
  the header or trailer changes.
- State is for rollback, join-in-progress and desync diagnosis between identical builds. It is
  **not a save-game format**: store your own level and gameplay data for that.
- All peers in a session must run the same library version.
