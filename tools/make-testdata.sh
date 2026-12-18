#!/bin/sh
# Builds the reference harness against meshoptimizer's own source and writes testdata/: the meshes and the
# results the C# port must reproduce. MESHOPTIMIZER is meshoptimizer's checkout (default: meshoptimizer/,
# inside this repo, git-ignored), at the version MeshOptimizerSharp ports (v1.3).
# -ffp-contract=off: no fused multiply-adds, which clang would otherwise use on arm64 and C# never does.
set -e
ROOT=$(cd "$(dirname "$0")/.." && pwd)
MESHOPTIMIZER=${MESHOPTIMIZER:-$ROOT/meshoptimizer}
mkdir -p "$ROOT/artifacts" "$ROOT/testdata"
c++ -std=c++11 -O2 -ffp-contract=off -I"$MESHOPTIMIZER/src" \
    "$ROOT/tools/reference/reference.cpp" "$MESHOPTIMIZER"/src/*.cpp -o "$ROOT/artifacts/reference"
echo "meshoptimizer $(git -C "$MESHOPTIMIZER" describe --tags 2>/dev/null || echo '(unknown version)')"
"$ROOT/artifacts/reference" "$ROOT/testdata"
