# Determinism

Same state plus same calls in the same order gives the same bytes and the same
`ComputeStateHash()`, for any worker count or job executor.

## Rules for the host

- Step with a fixed delta. `Simulate()` is for demos, not for lockstep.
- Every peer and replay creates, destroys and edits objects in the same order, between the same
  steps. Over a network, use `QueueCommand` / `CommandLog` with `(targetTick, sequenceId)`.
- World configuration (gravity, `fixedDeltaTime`, world bounds, `solverSettings`) is not hashed.
  `RestoreState` applies the saved rigid settings. `RestoreSnapshot` retains the current rigid settings.
  Peers must set the same values.
- Compare `ComputeConfigFingerprint()` between peers, and with the value stored next to a replay.
  It covers the configuration above, `fixedOnlyAutomaticCcd`, `reportFixedPairs`, soft-body and fluid enablement,
  reservations and coupling settings, the library and
  format versions, the id given to `SetContactFilter` and `hostBehaviorId`. `reportFixedPairs`,
  the filter and both ids are host-owned: no save carries them. It cannot see a filter's logic, a
  changed source tree under the same version, compiler float flags or the timestep passed to
  `Step(float)`; put what matters into `hostBehaviorId`.
- The contact filter must be pure and is not part of the state. Wake bodies when its data changes.
- `SaveCheckpoint` carries queued rigid commands. Soft topology and fluid mutations are immediate
  between ticks. Repeat them in the same order during replay. Pending soft forces travel with particle
  state. Soft and fluid handles are runtime-local. Resolve persistent pool-local tokens after restore.
- Byte state v6 adds a fluid section and section length. Checkpoint v6 embeds that envelope and stores
  pending fracture commands and their slot limits. Fracture debug events are transient. Save a
  replay capture before the cut to reproduce them.
  Config fingerprint v5 includes the fluid settings and reservation. Restore requires matching
  byte-state and checkpoint format versions. The rigid snapshot payload retains its own format version.
  Fluid neighbor scratch, last-tick status and contacts are rebuilt on the next tick.
- A `CharacterController2D` is a plain struct: save and restore it next to the world, or give
  `SaveCheckpoint` a `CharacterCheckpoint` hook.
- Do not build with `FloatingPointMode = "Fast"` or `AllowFMA`.
- Keep body angles below about 3e9 radians.
- Do not load state from untrusted peers: the checksum catches corruption, not crafted data.

## How the library keeps it

- IEEE-754 `float`; trigonometry is pure Beef (`PhysicsMath`), not the platform `libm`.
- Parallel stages write disjoint data and merge in a fixed order; constraints are solved in
  deterministic greedy colour batches.
- Pairs, events and joint breaks are sorted by stable keys, never by hash table order.
- Debug lines, profiler timings, counters and diagnostics never touch the state.

## Platform matrix

`python3 tools/platform_evidence.py [target...]` (or `tools/golden_matrix.sh`) builds a headless
Release runner per target. It checks the golden scene, the jointed scene, `SaveState` bytes, the
checkpoint replay digest, and the portability, hosting, worker parity, CCD, solver and checkpoint
suites. The no-thread build exercises the inline worker path.

| Target argument | Required execution |
|-----------------|--------------------|
| `linux-x64`, `linux-nothreads` | Native Linux x86-64 hardware |
| `linux-arm64` | Native Linux ARM64 hardware |
| `windows-x64` | Native Windows x86-64 hardware |
| `macos-x64`, `macos-arm64` | Native hardware of each architecture |
| `android-arm64` | An ARM64 Android device connected through adb |
| `web-browser`, `web-browser-threads` | Chromium running wasm, with cross-origin isolation and shared memory for threads |
| `android-x64`, `web-node` | Informational emulator and Node runs |

iOS and Windows ARM64 have no declared support. Wine, emulation, translation, containers and
compile-only runs are recorded separately. Linux x86-64 container output can serve as a comparison
reference, while the native Linux gate still requires a native record.

The 0.10.0 release gate exercises the local Linux x86-64 profiles. Tasks 20 and 21 and native target
certification remain pending. Treat the stored target records as historical evidence for the source
recorded in each file.

```sh
python3 tools/platform_evidence.py linux-x64 linux-nothreads --records evidence/records --logs evidence/logs --matrix evidence/platforms.json
python3 tools/platform_evidence.py --report --records evidence/records --matrix evidence/platforms.json
```

Run the first command with each remaining target argument on its host, using the setup in the script
header. Collect the per-target `.json`, `.txt` and logs into the shared evidence directory before
running `--report`. By default, per-target records go in `Example/golden/matrix/`. Each record holds
the commit, staged source hash, compiler, project flags, host, execution method, commands and exits.
Changes to the staged source or project configuration make existing records stale. `--report`
exits 2 while any required target lacks qualifying evidence. `--require-all` applies that same gate
after a build and run. Use `--compile-only` with explicit targets and a separate `--records` directory
to collect build evidence. A threaded web build uses `Enable Threads`, a `PTHREAD_POOL_SIZE` covering
the workers under test, and COOP `same-origin` and COEP `require-corp` headers. The browser records
whether the running wasm heap uses shared memory and checks that it matches the target.

## Golden hashes

`Example/golden/linux-x64.txt` holds `ComputeStateHash()` every 100 ticks of the 512-body stress
scene (`DeterminismTests`, 1800 ticks) and mixed-extension digests at ticks 0, 60, 120 and 180.
The mixed trace checks ordered topology events and checkpoint continuation. The headless target
matrix also checks a jointed scene (600 ticks) and a hash of its `SaveState` bytes.

Check with `Example --golden-hash --check` (from the repository root). A change that alters these
values is a simulation change: it must be intentional, explained in its commit, and followed by
regenerating the golden files and rerunning the matrix.

0.10.0 changed them on purpose: bodies with an offset centre of mass turn about it (the compound
bodies of the 512-body scene), and in the jointed scene rigid welds no longer keep slop and the
motor joint measures its levers from the centres of mass.
