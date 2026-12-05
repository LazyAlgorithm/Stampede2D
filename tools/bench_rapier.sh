#!/bin/sh
# Writes build/bench_rapier.txt; tools/bench.py runs it. Needs Tallow's prebuilt
# Rapier2D archive (tools/build_rapier2d.py there). TALLOW overrides its path.
set -e
cd "$(dirname "$0")/.."
r2="${TALLOW:-$HOME/GitWorktrees/tallow-dev}/third_party/rapier2d/prebuilt/linux-x86_64"
mkdir -p build
g++ -O3 -DNDEBUG -DRAPIER_STATIC -DRAPIER_DIM2 -DRAPIER_F32 -I "$r2/include" tools/bench_rapier.cpp "$r2/librapier2d_ffi.a" -lpthread -ldl -lm -o build/bench_rapier
build/bench_rapier > build/bench_rapier.txt
cat build/bench_rapier.txt
