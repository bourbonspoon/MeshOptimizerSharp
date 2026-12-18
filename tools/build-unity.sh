#!/bin/sh
# Builds MeshOptimizerSharp.dll (Release) and copies it into the Unity package.
set -e
ROOT=$(cd "$(dirname "$0")/.." && pwd)
dotnet build "$ROOT/src/MeshOptimizerSharp/MeshOptimizerSharp.csproj" -c Release -o "$ROOT/artifacts/bin" >/dev/null
cp "$ROOT/artifacts/bin/MeshOptimizerSharp.dll" "$ROOT/unity/com.bourbonspoon.meshoptimizersharp/Runtime/Plugins/MeshOptimizerSharp.dll"
cp "$ROOT/CHANGELOG.md" "$ROOT/unity/com.bourbonspoon.meshoptimizersharp/CHANGELOG.md"
cp "$ROOT/LICENSE" "$ROOT/unity/com.bourbonspoon.meshoptimizersharp/LICENSE.md"
echo "copied $(ls -la "$ROOT/artifacts/bin/MeshOptimizerSharp.dll" | awk '{print $5}') bytes into the Unity package"
