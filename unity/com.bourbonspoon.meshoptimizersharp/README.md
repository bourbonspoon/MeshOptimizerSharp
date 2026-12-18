# MeshOptimizerSharp

meshoptimizer's mesh simplifier in pure C#. See the [repository](https://github.com/bourbonspoon/MeshOptimizerSharp)
for the full README.

```csharp
using System.Runtime.InteropServices;
using MeshOptimizerSharp;

var positions = MemoryMarshal.Cast<Vector3, float>(mesh.vertices.AsSpan());
var indices = MemoryMarshal.Cast<int, uint>(mesh.triangles.AsSpan());
var lod = new uint[indices.Length];
int count = Simplifier.Simplify(lod, indices, positions, mesh.vertexCount, 3, indices.Length / 4, 0.01f);
```
