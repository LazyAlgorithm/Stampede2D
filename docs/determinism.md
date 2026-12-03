# Determinism

Same state plus same calls in the same order gives the same bytes and the same
`ComputeStateHash()`, for any worker count or job executor.

## Rules for the host

- Step with a fixed delta. `Simulate()` is for demos, not for lockstep.
- Every peer and replay creates, destroys and edits objects in the same order, between the same
  steps. Over a network, use `QueueCommand` / `CommandLog` with `(targetTick, sequenceId)`.
- World configuration (gravity, `fixedDeltaTime`, world bounds, `solverSettings`) is not hashed.
  `SaveState` carries it; `SaveSnapshot` does not. Peers must set the same values.
- The contact filter must be pure and is not part of the state. Wake bodies when its data changes.
- Queued, not yet applied commands are not part of the state.
- A `CharacterController2D` is a plain struct: save and restore it next to the world.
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

Measured 2026-12-03 (0.10.0) with `tools/golden_matrix.sh` (Release). Outputs: `Example/golden/matrix/`.

| Target | Run on | Result |
|--------|--------|--------|
| Linux x86-64 (reference) | native, Release and Debug | match |
| Linux x86-64, `STAMPEDE_NO_THREADS` | native | match |
| Windows x86-64 | Wine, not real Windows | match |
| Android x86_64 | emulator | match |
| Android arm64-v8a | the emulator's ARM translation, not ARM hardware | match |
| Web (wasm32) | Node, single-threaded, `STAMPEDE_NO_THREADS` | match |
| macOS x86-64 (matched 0.9.0, not rerun), macOS arm64, iOS, Windows arm64, Linux arm64, real Android arm64, Web with threads | | **not run** |

Run the script on an unverified target before mixing it with others.

## Golden hashes

`Example/golden/linux-x64.txt` holds `ComputeStateHash()` every 100 ticks of the 512-body stress
scene (`DeterminismTests`, 1800 ticks):

| Tick | Hash | Tick | Hash |
|-----:|------|-----:|------|
| 100 | `0x9E5A42DF98FA1BD0` | 1000 | `0x84706C7215F6A2CE` |
| 200 | `0xDC8ED8734C2F1119` | 1100 | `0xE789B918ED282D05` |
| 300 | `0x52C7F14EFCC99B82` | 1200 | `0xF22ACD01A715F6B9` |
| 400 | `0x3D39A771FD9663E8` | 1300 | `0x2C27898962044668` |
| 500 | `0x7B6CADC687518CD2` | 1400 | `0x04D987C615A4AF0C` |
| 600 | `0xF1F582CB5276D7E7` | 1500 | `0x0E9BA3A261659E00` |
| 700 | `0xEB1E5DDAF8656A6F` | 1600 | `0x4F1888F578CB5C27` |
| 800 | `0x98768EEF5A6D93BA` | 1700 | `0xE38FEF8775FAC89B` |
| 900 | `0x6357FBAE3DE856DB` | 1800 | `0xB0885B51872CDB42` |

The matrix adds a jointed scene (600 ticks) and a hash of its `SaveState` bytes:

```text
joints 100 0x2741806E2B6A87C1
joints 200 0x2AEE6AC3F741BE13
joints 300 0x1CF6E6B0A9DDDC37
joints 400 0x51EC337C87ECE790
joints 500 0x9A2453951F06AAC2
joints 600 0x7BBB68976F79785D
state bytes 314360 0xAC20411E63354F2E
```

Check with `Example --golden-hash --check` (from the repository root). A change that alters these
values is a simulation change: it must be intentional, explained in its commit, and followed by
regenerating the golden files and rerunning the matrix.

0.10.0 changed them on purpose: bodies with an offset centre of mass turn about it (the compound
bodies of the 512-body scene), and in the jointed scene rigid welds no longer keep slop and the
motor joint measures its levers from the centres of mass.
