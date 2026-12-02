# Benchmarks

Written by `Example --bench` (Release); do not edit by hand.

- CPU: AMD Ryzen 9 7900X 12-Core Processor (24 logical)
- Memory: 64911368 kB
- Kernel: 7.3.4-202.nobara.fc44.x86_64
- Stampede2D 0.9.0

Mean ms per frame over 240 frames after 60 warm-up frames, dt 1/60, sleeping off. w = pool workers besides the caller.
MiB is `GetMemoryStats()`. Rapier2D is the serial, enhanced-determinism build from Tallow (`tools/bench_rapier.sh`), "-" when not measured.
Each engine uses its default solver: Stampede2D 8 velocity + 3 position iterations, Rapier2D 4 sub-stepped iterations with SIMD.
check = lowest dynamic body (or character) y at the end, to show the scene did not fall apart; for queries, the hits in the last frame
(all hits against first hit only, so the work differs slightly). rollback times one save + restore of the ragdoll scene.

| scene | w0 | w1 | w4 | w8 | Rapier2D | w0 / Rapier | MiB | check | Rapier check |
|---|---|---|---|---|---|---|---|---|---|
| pyramid-1000 | 1.997 | 2.149 | 1.992 | 1.937 | 0.383 | 5.21 | 2.88 | 0.46 | 0.50 |
| circles-5000 | 8.666 | 8.618 | 7.591 | 7.547 | 1.954 | 4.43 | 17.86 | 0.22 | 0.24 |
| ragdolls-128 | 2.311 | 2.463 | 2.473 | 2.764 | 0.806 | 2.87 | 3.89 | 0.05 | 0.07 |
| tiles-100k | 4.840 | 3.616 | 2.805 | 3.500 | 0.159 | 30.44 | 60.36 | 0.39 | 0.40 |
| queries | 0.933 | 0.933 | 0.934 | 0.956 | 0.558 | 1.67 | 1.08 | 1088.00 | 1088.00 |
| characters-100 | 0.196 | 0.225 | 0.239 | 0.247 | 0.286 | 0.68 | 0.14 | 0.81 | 0.81 |
| rollback | 1.476 | 1.486 | 1.531 | 1.530 | 2.991 | 0.49 | 4.89 | 0.05 | - |
