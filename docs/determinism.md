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

Measured 2026-12-02 with `tools/golden_matrix.sh` (Release). Outputs: `Example/golden/matrix/`.

| Target | Run on | Result |
|--------|--------|--------|
| Linux x86-64 (reference) | native, Release and Debug | match |
| Linux x86-64, `STAMPEDE_NO_THREADS` | native | match |
| Windows x86-64 | Wine, not real Windows | match |
| macOS x86-64 | Intel macOS virtual machine | match |
| Android x86_64 | emulator | match |
| Android arm64-v8a | the emulator's ARM translation, not ARM hardware | match |
| Web (wasm32) | Node, single-threaded, `STAMPEDE_NO_THREADS` | match |
| macOS arm64, iOS, Windows arm64, Linux arm64, real Android arm64, Web with threads | | **not run** |

Run the script on an unverified target before mixing it with others.

## Golden hashes

`Example/golden/linux-x64.txt` holds `ComputeStateHash()` every 100 ticks of the 512-body stress
scene (`DeterminismTests`, 1800 ticks):

| Tick | Hash | Tick | Hash |
|-----:|------|-----:|------|
| 100 | `0xF270F9A64A4DEEED` | 1000 | `0x9A480D421A45EC0E` |
| 200 | `0x3771D815F779D913` | 1100 | `0x0F88553A8C5D49B9` |
| 300 | `0x7B25482FEDDB8D7B` | 1200 | `0xE654419A3017770D` |
| 400 | `0xC6C766A8127973D1` | 1300 | `0x0B2359C6DD277F7C` |
| 500 | `0x5EE6B372C16FF187` | 1400 | `0xCEDDEADDE3F06370` |
| 600 | `0x55C0D9FD21321B13` | 1500 | `0xA2B0E61DA7E0B174` |
| 700 | `0xFF5C9FBE2066D77F` | 1600 | `0xE20AC4317785011F` |
| 800 | `0x63950E678F0222F6` | 1700 | `0x7465C90891C037E3` |
| 900 | `0x461D41DD7EBB6E02` | 1800 | `0x85184C682806F8E2` |

The matrix adds a jointed scene (600 ticks) and a hash of its `SaveState` bytes:

```text
joints 100 0xDB657FA51286DAD3
joints 200 0xF49771AE2397553F
joints 300 0x19B2B7247D52C507
joints 400 0x2B47F8FCE29B0D6B
joints 500 0x5E9F422EEB7A3F1E
joints 600 0x4E24E34EE5DB7722
state bytes 304093 0xFD6CBA9365496790
```

Check with `Example --golden-hash --check` (from the repository root). A change that alters these
values is a simulation change: it must be intentional, explained in its commit, and followed by
regenerating the golden files and rerunning the matrix.
