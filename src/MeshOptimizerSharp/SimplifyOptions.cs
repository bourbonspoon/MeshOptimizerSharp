using System;

namespace MeshOptimizerSharp
{
    /// <summary>Options for <see cref="Simplifier.Simplify(Span{uint}, ReadOnlySpan{uint}, ReadOnlySpan{float}, int, int, int, float, SimplifyOptions, out float)"/> and the other edge-collapse simplifiers (meshoptimizer's <c>meshopt_SimplifyX</c>).</summary>
    [Flags]
    public enum SimplifyOptions : uint
    {
        /// <summary>No options: a safe default.</summary>
        None = 0,

        /// <summary>Do not move vertices that are located on the topological border (vertices on triangle edges that don't have a paired triangle). Useful for simplifying portions of the larger mesh.</summary>
        LockBorder = 1 << 0,

        /// <summary>Improve simplification performance assuming input indices are a sparse subset of the mesh. Note that error becomes relative to subset extents.</summary>
        Sparse = 1 << 1,

        /// <summary>Treat error limit and resulting error as absolute instead of relative to mesh extents.</summary>
        ErrorAbsolute = 1 << 2,

        /// <summary>Remove disconnected parts of the mesh during simplification incrementally, regardless of the topological restrictions inside components.</summary>
        Prune = 1 << 3,

        /// <summary>Produce more regular triangle sizes and shapes during simplification, at some cost to geometric and attribute quality.</summary>
        Regularize = 1 << 4,

        /// <summary>Allow collapses across attribute discontinuities, except for vertices that are tagged with <see cref="SimplifyVertexFlags.Protect"/>.</summary>
        Permissive = 1 << 5,

        /// <summary>Produce more regular triangle sizes and shapes during simplification, at a small cost to geometric and attribute quality.</summary>
        RegularizeLight = 1 << 6,

        /// <summary>Experimental: try to preserve fold lines between opposite-facing triangles, at a small performance cost.</summary>
        PreserveFolds = 1 << 7,

        /// <summary>Experimental: clamp attribute error to match position error scale and avoid extreme error values in areas with high attribute variance.</summary>
        ErrorClamped = 1 << 8,
    }

    /// <summary>Per-vertex flags for the <c>vertexLock</c> arrays of the simplifiers (meshoptimizer's <c>meshopt_SimplifyVertex_X</c>).</summary>
    [Flags]
    public enum SimplifyVertexFlags : byte
    {
        /// <summary>No flags.</summary>
        None = 0,

        /// <summary>Do not move this vertex.</summary>
        Lock = 1 << 0,

        /// <summary>Protect attribute discontinuity at this vertex; must be used together with <see cref="SimplifyOptions.Permissive"/>.</summary>
        Protect = 1 << 1,

        /// <summary>Increase priority for this vertex, making it more likely that it's preserved during simplification.</summary>
        Priority = 1 << 2,
    }
}
