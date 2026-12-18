# MeshOptimizerSharp

A pure C# port of the simplifier from Arseny Kapoulkine's [meshoptimizer](https://github.com/zeux/meshoptimizer):
mesh decimation for LODs. One dependency-free DLL (netstandard2.1) with no native code and no `unsafe`, so it runs
anywhere .NET does: Unity on every platform (WebGL and iOS included), .NET Core 3+, .NET 5+.

- Every simplifier in meshoptimizer 1.3: edge collapse with or without attributes, in-place with vertex updates,
  sloppy (vertex clustering), component pruning, point clouds
- Every option (`LockBorder`, `Sparse`, `ErrorAbsolute`, `Prune`, `Regularize`, `Permissive`, `PreserveFolds`, ...)
  and per-vertex flag (`Lock`, `Protect`, `Priority`)
- Bit-exact with meshoptimizer 1.3: the same indices, errors and updated vertices on 3,790 reference cases
  (see [Testing](#testing)), and it passes meshoptimizer's own simplifier tests
- About 1.6x native meshoptimizer's time on .NET 10 (640k triangles to 10%: 135 ms against 80 ms)

## Install

.NET: `dotnet add package BourbonSpoon.MeshOptimizerSharp` (the namespace and DLL are `MeshOptimizerSharp`). Or
download `MeshOptimizerSharp.dll` from [the releases](https://github.com/bourbonspoon/MeshOptimizerSharp/releases).
Unity: see [below](#unity).

## Use

Vertex data is a flat `float` span; strides are counted in floats (meshoptimizer's are in bytes). Indices are `uint`;
an `int[]` index buffer can be passed with `MemoryMarshal.Cast<int, uint>`.

```csharp
using MeshOptimizerSharp;

// positions: x, y, z per vertex (or any stride from 3 floats, with the position first)
var lod = new uint[indices.Length];
int count = Simplifier.Simplify(lod, indices, positions, vertexCount, 3,
                targetIndexCount: indices.Length / 4, targetError: 0.01f, SimplifyOptions.None, out float error);
Array.Resize(ref lod, count);

// keep UV and normal seams, and weigh attributes into the error
// vertices: x y z  nx ny nz  u v  -> attributes start 3 floats in, same stride
float[] weights = { 0.5f, 0.5f, 0.5f, 1f, 1f };
count = Simplifier.SimplifyWithAttributes(lod, indices, vertices, vertexCount, 8,
            vertices.AsSpan(3), 8, weights, vertexLock: default, indices.Length / 4, 0.01f);

// lock vertices (or Protect: may move only along seams/borders; Priority: collapse last)
var flags = new SimplifyVertexFlags[vertexCount];
flags[0] = SimplifyVertexFlags.Lock;

// in place, moving the kept vertices to where the error is lowest
count = Simplifier.SimplifyWithUpdate(indices, vertices, vertexCount, 8, vertices.AsSpan(3), 8,
            weights, flags, indices.Length / 4, 0.01f);

// fast and rough, ignoring topology: distant LODs
count = Simplifier.SimplifySloppy(lod, indices, positions, vertexCount, 3, default, indices.Length / 20, 0.05f);

// drop small disconnected pieces (error is relative to the mesh size, as everywhere)
count = Simplifier.SimplifyPrune(lod, indices, positions, vertexCount, 3, 0.02f);

// point clouds: indices of the points to keep, optionally weighing colors
var kept = new uint[10000];
count = Simplifier.SimplifyPoints(kept, positions, vertexCount, 3, colors, 3, colorWeight: 1f, 10000);

// errors are relative to the mesh extent; this turns them into world units
float scale = Simplifier.SimplifyScale(positions, vertexCount, 3);
```

The simplifiers keep the vertex buffer as it is and return a new index buffer that uses a subset of it. Compact it
(drop unused vertices) yourself if you need to.

Where meshoptimizer asserts on bad input (an index out of range, a stride too small, a destination too short, over
32 attributes), MeshOptimizerSharp throws an `ArgumentException`.

## Unity

Add the package from git (Window > Package Manager > + > Add package from git URL):

```
https://github.com/bourbonspoon/MeshOptimizerSharp.git?path=unity/com.bourbonspoon.meshoptimizersharp
```

Or copy `unity/com.bourbonspoon.meshoptimizersharp` into your project's `Packages` folder. Unity's own mesh data
casts straight through:

```csharp
var positions = MemoryMarshal.Cast<Vector3, float>(mesh.vertices.AsSpan());
var indices = MemoryMarshal.Cast<int, uint>(mesh.triangles.AsSpan());
```

## Building and testing

```
dotnet build -c Release src/MeshOptimizerSharp
dotnet test tests/MeshOptimizerSharp.Tests
tools/build-unity.sh          # Release DLL into the Unity package
```

### Testing

`tests/` holds meshoptimizer's simplifier tests (demo/tests.cpp) ported one for one, and a replay of
`testdata/`: five procedural meshes (a height field with a UV seam, a UV sphere, a lumpy rock with box-projected UVs
and normal seams, scattered boxes, and a mesh with degenerate, duplicate and non-manifold triangles) and, for each,
758 runs of meshoptimizer's simplifiers across options, targets, errors, attribute weights and vertex locks. Every run
must give exactly meshoptimizer's index count, error (to the bit) and output (by hash).

`tools/make-testdata.sh` regenerates `testdata/` from meshoptimizer's own source, built with `-ffp-contract=off`:
C# never fuses a multiply and an add, and clang does by default on arm64, which changes results in the last bit.
It expects meshoptimizer's checkout in `meshoptimizer/` here (git-ignored; `git clone --branch v1.3 https://github.com/zeux/meshoptimizer`) or in `MESHOPTIMIZER`.
`testdata/` isn't committed: run the script once before `dotnet test` (CI builds it the same way, and caches it).

## License

MIT, as meshoptimizer is. See [LICENSE](LICENSE).
