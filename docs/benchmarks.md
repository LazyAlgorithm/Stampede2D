# Benchmarks

Written by `tools/bench.py` (Release); do not edit by hand.

- CPU: AMD Ryzen 9 7900X 12-Core Processor, 24 logical, no affinity pinning, governor performance
- Kernel: 7.3.4-202.nobara.fc44.x86_64
- Source: HEAD `e2d635d1f1c1b14d7fbb9d2bfc025a5576512616` plus working tree; src sha256 `3f72e9c34b61a9559e335cf2ff9814c742c1d709243239c932392a270143eed7`
- Harness sha256: `13c1032619ff1693f7754bea6d367c4563e5c5f64101ac0c1c5abe8485b98c7b`
- Beef: BeefBuild 0.43.6, Release; Example binary sha256 `5e50483c6a3dd058321e24f4420f23cf98e37d9ad7295f2cce6af3696a0f9d3f`
- Rapier side: g++ (GCC) 16.2.1 20261029 (Red Hat 16.2.1-3), -O3; Tallow `cf4e8e28461d8da4a4d377518026647709f630a8`
- Rapier pin: commit `475caa3ff4646fd9a796b67d14116256f4962bc7`; 2D Cargo.lock sha256 `0118d84dd1a02652540f384a543915ef81a93ddc43f73c40929241645e8a276a`; patches sha256 `d868a8b8ff27904a19357a7b12950c5918a0d9e03b13351c91d3f5335ba5a1ef`
- Rapier archive sha256 `db3ef26c68c2e486fa5e9bb81d6c175c557ed0322d6f8faf85410947f1f80b10`
- Load average before run: 1.06
- stampede 0.10.0 warmup=60 frames=240 samples=5 units=us
- rapier 0.36.1+c.0 lanes=4 parallel=0 determinism=1 warmup=60 frames=240 samples=5 units=us
- profile default-solver dt=0.0166666675 solver=4 pgs=1 stabilization=1 slop=0.005000 prediction=0.020000 ccd=1 min_ccd_dt=0.000166666679
- profile one-substep dt=0.0166666675 solver=1 pgs=8 stabilization=3 slop=0.005000 prediction=0.020000 ccd=1 min_ccd_dt=0.000166666679

60 warm-up frames, 240 timed frames, 5 repeats; one further run counts heap calls and is not timed. dt 1/60, sleeping off.
median/p95/p99/max pool all 1200 frames, in ms. repeats is the range of per-repeat medians. build is median construction ms.
allocs is malloc+calloc+realloc calls during construction / during the 240 stepped frames; step time excludes construction.
w = Stampede pool workers besides the caller. Stampede runs its default 8 velocity + 3 position iterations, scalar.
Rapier is serial, 4 SIMD lanes, enhanced determinism. default-solver is its own 4 solver iterations; one-substep copies
Stampede's iteration counts (1 / 8 PGS / 3 stabilization). Neither is equivalent solver work: the algorithms differ.
A time ratio is throughput on the same scene, not proof of equal accuracy. rollback is one snapshot save + restore.
check: lowest dynamic body or character y (m); queries: hits per 1200-query batch; ccd-wall: contact position error (m).
gap: largest ragdoll joint anchor separation at the last frame (m).

| scene | engine, config | median | p95 | p99 | max | repeats | build | allocs | check | gap |
|---|---|---|---|---|---|---|---|---|---|---|
| pyramid-1000 | stampede w0 | 1.687 | 1.733 | 1.779 | 2.276 | 1.682–1.695 | 0.17 | 546 / 0 | 0.465 | 0.000 |
| pyramid-1000 | stampede w1 | 1.808 | 1.897 | 1.950 | 2.266 | 1.772–1.819 | 0.27 | 590 / 0 | 0.465 | 0.000 |
| pyramid-1000 | stampede w4 | 1.697 | 1.980 | 2.043 | 2.542 | 1.501–1.790 | 0.33 | 664 / 1 | 0.465 | 0.000 |
| pyramid-1000 | stampede w8 | 1.669 | 1.860 | 2.005 | 2.391 | 1.577–1.754 | 0.42 | 765 / 2 | 0.465 | 0.000 |
| pyramid-1000 | rapier default-solver | 0.386 | 0.393 | 0.397 | 0.406 | 0.383–0.390 | 0.35 | 7068 / 240 | 0.497 | 0.000 |
| pyramid-1000 | rapier one-substep | 0.328 | 0.338 | 0.343 | 0.367 | 0.328–0.329 | 0.34 | 7068 / 248 | 0.497 | 0.000 |
| circles-5000 | stampede w0 | 7.356 | 7.549 | 7.620 | 8.271 | 7.332–7.374 | 0.91 | 661 / 15 | 0.223 | 0.000 |
| circles-5000 | stampede w1 | 7.192 | 7.328 | 7.397 | 8.032 | 7.174–7.207 | 1.10 | 705 / 34 | 0.223 | 0.000 |
| circles-5000 | stampede w4 | 6.056 | 6.345 | 6.770 | 7.936 | 6.009–6.131 | 1.15 | 779 / 81 | 0.223 | 0.000 |
| circles-5000 | stampede w8 | 6.447 | 7.115 | 7.425 | 9.569 | 6.202–6.733 | 1.33 | 880 / 96 | 0.223 | 0.000 |
| circles-5000 | rapier default-solver | 1.757 | 2.711 | 2.904 | 3.641 | 1.755–1.759 | 1.85 | 35087 / 1693 | 0.244 | 0.000 |
| circles-5000 | rapier one-substep | 1.866 | 2.488 | 2.608 | 3.162 | 1.852–1.877 | 1.85 | 35087 / 2550 | 0.244 | 0.000 |
| ragdolls-128 | stampede w0 | 2.105 | 3.817 | 5.355 | 6.205 | 2.098–2.111 | 0.37 | 620 / 38 | 0.063 | 0.047 |
| ragdolls-128 | stampede w1 | 2.202 | 3.993 | 5.575 | 6.965 | 2.182–2.227 | 0.44 | 664 / 82 | 0.063 | 0.047 |
| ragdolls-128 | stampede w4 | 2.330 | 4.232 | 5.833 | 6.732 | 2.059–2.523 | 0.52 | 738 / 117 | 0.063 | 0.047 |
| ragdolls-128 | stampede w8 | 2.455 | 4.244 | 5.846 | 6.686 | 2.033–2.586 | 0.62 | 839 / 177 | 0.063 | 0.047 |
| ragdolls-128 | rapier default-solver | 0.774 | 1.108 | 1.152 | 1.190 | 0.771–0.779 | 1.35 | 26408 / 7979 | 0.068 | 0.057 |
| ragdolls-128 | rapier one-substep | 0.665 | 1.022 | 1.046 | 1.058 | 0.663–0.669 | 1.34 | 26408 / 7933 | 0.068 | 0.046 |
| tiles-100k | stampede w0 | 0.753 | 0.768 | 0.796 | 0.830 | 0.752–0.755 | 17.03 | 300 / 0 | 0.395 | 0.000 |
| tiles-100k | stampede w1 | 0.805 | 0.945 | 1.013 | 1.487 | 0.770–0.921 | 17.39 | 344 / 0 | 0.395 | 0.000 |
| tiles-100k | stampede w4 | 0.912 | 0.940 | 0.991 | 1.097 | 0.829–0.923 | 18.06 | 418 / 0 | 0.395 | 0.000 |
| tiles-100k | stampede w8 | 0.921 | 0.974 | 1.106 | 1.553 | 0.887–0.930 | 18.19 | 519 / 0 | 0.395 | 0.000 |
| tiles-100k | rapier default-solver | 0.158 | 0.162 | 0.164 | 0.187 | 0.157–0.158 | 17.82 | 203577 / 240 | 0.400 | 0.000 |
| tiles-100k | rapier one-substep | 0.131 | 0.136 | 0.137 | 0.150 | 0.130–0.132 | 17.74 | 203577 / 240 | 0.400 | 0.000 |
| queries | stampede w0 | 0.197 | 0.201 | 0.204 | 0.242 | 0.196–0.198 | 0.23 | 590 / 0 | 900.000 | 0.000 |
| queries | stampede w1 | 0.197 | 0.201 | 0.235 | 0.278 | 0.196–0.198 | 0.31 | 634 / 0 | 900.000 | 0.000 |
| queries | stampede w4 | 0.198 | 0.247 | 0.249 | 0.287 | 0.196–0.244 | 0.37 | 708 / 0 | 900.000 | 0.000 |
| queries | stampede w8 | 0.198 | 0.211 | 0.214 | 0.250 | 0.197–0.209 | 0.45 | 809 / 0 | 900.000 | 0.000 |
| queries | rapier default-solver | 0.262 | 0.272 | 0.281 | 0.303 | 0.257–0.269 | 0.33 | 4043 / 720000 | 900.000 | 0.000 |
| characters-100 | stampede w0 | 0.151 | 0.156 | 0.158 | 0.165 | 0.151–0.151 | 0.03 | 468 / 0 | 0.810 | 0.000 |
| characters-100 | stampede w1 | 0.151 | 0.155 | 0.157 | 0.290 | 0.150–0.151 | 0.05 | 512 / 0 | 0.810 | 0.000 |
| characters-100 | stampede w4 | 0.151 | 0.156 | 0.160 | 0.170 | 0.150–0.151 | 0.10 | 586 / 0 | 0.810 | 0.000 |
| characters-100 | stampede w8 | 0.151 | 0.156 | 0.158 | 0.165 | 0.151–0.153 | 0.18 | 687 / 0 | 0.810 | 0.000 |
| rollback | stampede w0 | 1.500 | 1.527 | 1.533 | 1.620 | 1.498–1.503 | 0.38 | 620 / 0 | 0.063 | 0.000 |
| rollback | stampede w1 | 1.528 | 1.557 | 1.570 | 1.909 | 1.522–1.534 | 0.43 | 664 / 0 | 0.063 | 0.000 |
| rollback | stampede w4 | 1.560 | 1.663 | 1.682 | 1.710 | 1.545–1.632 | 0.47 | 738 / 0 | 0.063 | 0.000 |
| rollback | stampede w8 | 1.606 | 1.724 | 1.734 | 2.668 | 1.565–1.708 | 0.54 | 839 / 0 | 0.063 | 0.000 |
| ccd-wall | stampede w0 | 0.004 | 0.005 | 0.005 | 0.009 | 0.004–0.004 | 0.01 | 280 / 0 | 0.010 | 0.000 |
| ccd-wall | stampede w1 | 0.004 | 0.005 | 0.005 | 0.010 | 0.004–0.004 | 0.03 | 324 / 0 | 0.010 | 0.000 |
| ccd-wall | stampede w4 | 0.004 | 0.005 | 0.005 | 0.011 | 0.004–0.004 | 0.07 | 398 / 0 | 0.010 | 0.000 |
| ccd-wall | stampede w8 | 0.004 | 0.005 | 0.006 | 0.010 | 0.004–0.005 | 0.14 | 499 / 0 | 0.010 | 0.000 |
| ccd-wall | rapier default-solver | 0.003 | 0.003 | 0.003 | 0.006 | 0.003–0.003 | 0.00 | 84 / 1200 | 0.005 | 0.000 |
| ccd-wall | rapier one-substep | 0.003 | 0.003 | 0.004 | 0.007 | 0.003–0.003 | 0.00 | 84 / 1200 | 0.005 | 0.000 |

| scene | comparability | w0 / Rapier default | w0 / Rapier one-substep | Stampede MiB before / after steps |
|---|---|---|---|---|
| pyramid-1000 | active pile; same scene, different solver | 4.37 | 5.14 | 3.04 / 3.04 |
| circles-5000 | active pile; same scene, different solver | 4.19 | 3.94 | 11.73 / 18.71 |
| ragdolls-128 | joints; different solver and CCD, compare anchor gaps | 2.72 | 3.17 | 2.47 / 3.94 |
| tiles-100k | static tiles; Rapier uses parentless colliders | 4.76 | 5.73 | 68.46 / 68.46 |
| queries | matched queries and outputs | 0.75 | - | 1.23 / 1.23 |
| characters-100 | Stampede only | - | - | 0.15 / 0.15 |
| rollback | Stampede only | - | - | 3.47 / 4.94 |
| ccd-wall | same shots and 15 mm bound; different CCD method | 1.30 | 1.34 | 0.01 / 0.01 |

Stampede w0 mean stage ms per stepped frame (separate profiled run; stages under 2% of the step omitted):

- pyramid-1000 (total 1.681): VelocitySolve 0.504, Broadphase 0.280, PositionSolve 0.256, Narrowphase 0.224, ConstraintBuild 0.115, Finalize 0.108, Merge 0.082, Continuous 0.074
- circles-5000 (total 7.223): Broadphase 2.170, VelocitySolve 1.753, Narrowphase 0.687, ConstraintBuild 0.614, PositionSolve 0.607, Finalize 0.494, Merge 0.454, Continuous 0.199, Coloring 0.172
- ragdolls-128 (total 2.375): Broadphase 0.709, Continuous 0.518, VelocitySolve 0.366, PositionSolve 0.243, Narrowphase 0.229, Finalize 0.098, Coloring 0.096, ConstraintBuild 0.053
- tiles-100k (total 0.748): VelocitySolve 0.157, Merge 0.129, Finalize 0.116, VelocityIntegration 0.088, Narrowphase 0.070, PositionSolve 0.056, Broadphase 0.047, Coloring 0.035, ConstraintBuild 0.032, Continuous 0.015
- characters-100 (total 0.000): VelocityIntegration 0.000, Broadphase 0.000, Narrowphase 0.000, Merge 0.000, Coloring 0.000, ConstraintBuild 0.000, VelocitySolve 0.000, PositionIntegration 0.000, PositionSolve 0.000, Continuous 0.000, Finalize 0.000
- ccd-wall (total 0.003): Continuous 0.003
