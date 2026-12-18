using System;
using System.Runtime.InteropServices;
using MeshOptimizerSharp.Internal;

namespace MeshOptimizerSharp
{
    /// <summary>
    /// Mesh and point cloud simplification: meshoptimizer's simplifier (<c>meshopt_simplify*</c>), ported to C#.
    /// Results are bit-identical to meshoptimizer 1.3's.
    /// </summary>
    /// <remarks>
    /// <para>Vertex data is passed as flat float spans with a stride counted in <b>floats</b> (meshoptimizer counts bytes):
    /// positions are the first three floats of each vertex, so tightly packed positions have a stride of 3.</para>
    /// <para>Indices are 32-bit triangle lists. Unity's <c>int[]</c> triangles can be passed without copying through
    /// <c>MemoryMarshal.Cast&lt;int, uint&gt;</c>.</para>
    /// <para>Where meshoptimizer asserts on bad input, these methods throw <see cref="ArgumentException"/> (or
    /// <see cref="ArgumentOutOfRangeException"/>) before doing any work.</para>
    /// </remarks>
    public static class Simplifier
    {
        /// <summary>The most attributes <see cref="SimplifyWithAttributes(Span{uint}, ReadOnlySpan{uint}, ReadOnlySpan{float}, int, int, ReadOnlySpan{float}, int, ReadOnlySpan{float}, ReadOnlySpan{SimplifyVertexFlags}, int, float, SimplifyOptions, out float)"/> takes.</summary>
        public const int MaxAttributes = SimplifierCore.MaxAttributes;

        /// <summary>
        /// Reduces the number of triangles in the mesh, attempting to preserve mesh appearance as much as possible.
        /// The algorithm tries to preserve mesh topology and can stop short of the target goal based on topology constraints or target error.
        /// </summary>
        /// <param name="destination">Receives the new index data; must hold <paramref name="indices"/>.Length elements (the worst case), not just the target. May be the same memory as <paramref name="indices"/>.</param>
        /// <param name="indices">Triangle list.</param>
        /// <param name="vertexPositions">Positions: three floats at the start of each vertex.</param>
        /// <param name="vertexCount">Number of vertices.</param>
        /// <param name="vertexPositionsStride">Floats from one vertex to the next (3 to 64).</param>
        /// <param name="targetIndexCount">The index count to aim for.</param>
        /// <param name="targetError">Error relative to the mesh extents that can be tolerated, e.g. 0.01 = 1% deformation (absolute with <see cref="SimplifyOptions.ErrorAbsolute"/>).</param>
        /// <param name="options">Options; <see cref="SimplifyOptions.None"/> is a safe default.</param>
        /// <param name="resultError">The resulting (relative or absolute) error.</param>
        /// <returns>The number of indices after simplification. They reference the original vertices.</returns>
        public static int Simplify(Span<uint> destination, ReadOnlySpan<uint> indices, ReadOnlySpan<float> vertexPositions, int vertexCount, int vertexPositionsStride, int targetIndexCount, float targetError, SimplifyOptions options, out float resultError)
        {
            CheckMesh(destination, indices, vertexPositions, vertexCount, vertexPositionsStride, targetIndexCount, targetError);

            indices.CopyTo(destination);
            return SimplifierCore.SimplifyEdge(destination, indices.Length, vertexPositions, vertexCount, vertexPositionsStride, default, 0, default, 0, default, targetIndexCount, targetError, (uint)options, out resultError, default, default);
        }

        /// <inheritdoc cref="Simplify(Span{uint}, ReadOnlySpan{uint}, ReadOnlySpan{float}, int, int, int, float, SimplifyOptions, out float)"/>
        public static int Simplify(Span<uint> destination, ReadOnlySpan<uint> indices, ReadOnlySpan<float> vertexPositions, int vertexCount, int vertexPositionsStride, int targetIndexCount, float targetError, SimplifyOptions options = SimplifyOptions.None) =>
            Simplify(destination, indices, vertexPositions, vertexCount, vertexPositionsStride, targetIndexCount, targetError, options, out _);

        /// <summary>
        /// Like <see cref="Simplify(Span{uint}, ReadOnlySpan{uint}, ReadOnlySpan{float}, int, int, int, float, SimplifyOptions, out float)"/>, but incorporates attribute values into the error metric used to prioritize simplification order.
        /// </summary>
        /// <param name="destination">Receives the new index data; must hold <paramref name="indices"/>.Length elements. May be the same memory as <paramref name="indices"/>.</param>
        /// <param name="indices">Triangle list.</param>
        /// <param name="vertexPositions">Positions: three floats at the start of each vertex.</param>
        /// <param name="vertexCount">Number of vertices.</param>
        /// <param name="vertexPositionsStride">Floats from one vertex to the next (3 to 64).</param>
        /// <param name="vertexAttributes">Attributes: <paramref name="attributeWeights"/>.Length floats at the start of each vertex.</param>
        /// <param name="vertexAttributesStride">Floats from one vertex's attributes to the next (at least the attribute count, at most 64).</param>
        /// <param name="attributeWeights">One weight per attribute (at most <see cref="MaxAttributes"/>, none negative): their priority relative to each other and to position. Zero leaves an attribute out.</param>
        /// <param name="vertexLock">Empty, or one <see cref="SimplifyVertexFlags"/> value per vertex.</param>
        /// <param name="targetIndexCount">The index count to aim for.</param>
        /// <param name="targetError">Error relative to the mesh extents that can be tolerated (absolute with <see cref="SimplifyOptions.ErrorAbsolute"/>).</param>
        /// <param name="options">Options; <see cref="SimplifyOptions.None"/> is a safe default.</param>
        /// <param name="resultError">The resulting (relative or absolute) error.</param>
        /// <returns>The number of indices after simplification. They reference the original vertices.</returns>
        public static int SimplifyWithAttributes(Span<uint> destination, ReadOnlySpan<uint> indices, ReadOnlySpan<float> vertexPositions, int vertexCount, int vertexPositionsStride, ReadOnlySpan<float> vertexAttributes, int vertexAttributesStride, ReadOnlySpan<float> attributeWeights, ReadOnlySpan<SimplifyVertexFlags> vertexLock, int targetIndexCount, float targetError, SimplifyOptions options, out float resultError)
        {
            CheckMesh(destination, indices, vertexPositions, vertexCount, vertexPositionsStride, targetIndexCount, targetError);
            CheckAttributes(vertexAttributes, vertexCount, vertexAttributesStride, attributeWeights);
            CheckLock(vertexLock, vertexCount);

            indices.CopyTo(destination);
            return SimplifierCore.SimplifyEdge(destination, indices.Length, vertexPositions, vertexCount, vertexPositionsStride, vertexAttributes, vertexAttributesStride, attributeWeights, attributeWeights.Length, MemoryMarshal.Cast<SimplifyVertexFlags, byte>(vertexLock), targetIndexCount, targetError, (uint)options, out resultError, default, default);
        }

        /// <inheritdoc cref="SimplifyWithAttributes(Span{uint}, ReadOnlySpan{uint}, ReadOnlySpan{float}, int, int, ReadOnlySpan{float}, int, ReadOnlySpan{float}, ReadOnlySpan{SimplifyVertexFlags}, int, float, SimplifyOptions, out float)"/>
        public static int SimplifyWithAttributes(Span<uint> destination, ReadOnlySpan<uint> indices, ReadOnlySpan<float> vertexPositions, int vertexCount, int vertexPositionsStride, ReadOnlySpan<float> vertexAttributes, int vertexAttributesStride, ReadOnlySpan<float> attributeWeights, ReadOnlySpan<SimplifyVertexFlags> vertexLock, int targetIndexCount, float targetError, SimplifyOptions options = SimplifyOptions.None) =>
            SimplifyWithAttributes(destination, indices, vertexPositions, vertexCount, vertexPositionsStride, vertexAttributes, vertexAttributesStride, attributeWeights, vertexLock, targetIndexCount, targetError, options, out _);

        /// <summary>
        /// Like <see cref="SimplifyWithAttributes(Span{uint}, ReadOnlySpan{uint}, ReadOnlySpan{float}, int, int, ReadOnlySpan{float}, int, ReadOnlySpan{float}, ReadOnlySpan{SimplifyVertexFlags}, int, float, SimplifyOptions, out float)"/>, but updates the indices in place and moves the remaining vertices' positions and attributes for the best appearance.
        /// Attributes with zero weight are left alone. Copy the vertex data first if the original is still needed.
        /// </summary>
        /// <param name="indices">Triangle list; rewritten in place.</param>
        /// <param name="vertexPositions">Positions: three floats at the start of each vertex; updated in place.</param>
        /// <param name="vertexCount">Number of vertices.</param>
        /// <param name="vertexPositionsStride">Floats from one vertex to the next (3 to 64).</param>
        /// <param name="vertexAttributes">Attributes; updated in place.</param>
        /// <param name="vertexAttributesStride">Floats from one vertex's attributes to the next (at least the attribute count, at most 64).</param>
        /// <param name="attributeWeights">One weight per attribute (at most <see cref="MaxAttributes"/>, none negative).</param>
        /// <param name="vertexLock">Empty, or one <see cref="SimplifyVertexFlags"/> value per vertex. Locked vertices aren't moved.</param>
        /// <param name="targetIndexCount">The index count to aim for.</param>
        /// <param name="targetError">Error relative to the mesh extents that can be tolerated (absolute with <see cref="SimplifyOptions.ErrorAbsolute"/>).</param>
        /// <param name="options">Options; <see cref="SimplifyOptions.None"/> is a safe default.</param>
        /// <param name="resultError">The resulting (relative or absolute) error.</param>
        /// <returns>The number of indices after simplification, at the start of <paramref name="indices"/>.</returns>
        public static int SimplifyWithUpdate(Span<uint> indices, Span<float> vertexPositions, int vertexCount, int vertexPositionsStride, Span<float> vertexAttributes, int vertexAttributesStride, ReadOnlySpan<float> attributeWeights, ReadOnlySpan<SimplifyVertexFlags> vertexLock, int targetIndexCount, float targetError, SimplifyOptions options, out float resultError)
        {
            CheckMesh(indices, indices, vertexPositions, vertexCount, vertexPositionsStride, targetIndexCount, targetError);
            CheckAttributes(vertexAttributes, vertexCount, vertexAttributesStride, attributeWeights);
            CheckLock(vertexLock, vertexCount);

            return SimplifierCore.SimplifyEdge(indices, indices.Length, vertexPositions, vertexCount, vertexPositionsStride, vertexAttributes, vertexAttributesStride, attributeWeights, attributeWeights.Length, MemoryMarshal.Cast<SimplifyVertexFlags, byte>(vertexLock), targetIndexCount, targetError, (uint)options | SimplifierCore.InternalSolve, out resultError, vertexPositions, vertexAttributes);
        }

        /// <inheritdoc cref="SimplifyWithUpdate(Span{uint}, Span{float}, int, int, Span{float}, int, ReadOnlySpan{float}, ReadOnlySpan{SimplifyVertexFlags}, int, float, SimplifyOptions, out float)"/>
        public static int SimplifyWithUpdate(Span<uint> indices, Span<float> vertexPositions, int vertexCount, int vertexPositionsStride, Span<float> vertexAttributes, int vertexAttributesStride, ReadOnlySpan<float> attributeWeights, ReadOnlySpan<SimplifyVertexFlags> vertexLock, int targetIndexCount, float targetError, SimplifyOptions options = SimplifyOptions.None) =>
            SimplifyWithUpdate(indices, vertexPositions, vertexCount, vertexPositionsStride, vertexAttributes, vertexAttributesStride, attributeWeights, vertexLock, targetIndexCount, targetError, options, out _);

        /// <summary>
        /// Reduces the number of triangles in the mesh, sacrificing mesh appearance for simplification performance.
        /// The algorithm doesn't preserve mesh topology but can stop short of the target goal based on target error.
        /// </summary>
        /// <param name="destination">Receives the new index data; must hold <paramref name="indices"/>.Length elements. May be the same memory as <paramref name="indices"/>.</param>
        /// <param name="indices">Triangle list.</param>
        /// <param name="vertexPositions">Positions: three floats at the start of each vertex.</param>
        /// <param name="vertexCount">Number of vertices.</param>
        /// <param name="vertexPositionsStride">Floats from one vertex to the next (3 to 64).</param>
        /// <param name="vertexLock">Empty, or a value per vertex; vertices that can't be moved should set <see cref="SimplifyVertexFlags.Lock"/> consistently for all indices with the same position.</param>
        /// <param name="targetIndexCount">The index count to aim for.</param>
        /// <param name="targetError">Error relative to the mesh extents that can be tolerated, from 0 to 1.</param>
        /// <param name="resultError">The resulting (relative) error.</param>
        /// <returns>The number of indices after simplification. They reference the original vertices.</returns>
        public static int SimplifySloppy(Span<uint> destination, ReadOnlySpan<uint> indices, ReadOnlySpan<float> vertexPositions, int vertexCount, int vertexPositionsStride, ReadOnlySpan<SimplifyVertexFlags> vertexLock, int targetIndexCount, float targetError, out float resultError)
        {
            CheckMesh(destination, indices, vertexPositions, vertexCount, vertexPositionsStride, targetIndexCount, targetError);
            CheckLock(vertexLock, vertexCount);

            return SimplifierCore.SimplifySloppy(destination, indices, indices.Length, vertexPositions, vertexCount, vertexPositionsStride, MemoryMarshal.Cast<SimplifyVertexFlags, byte>(vertexLock), targetIndexCount, targetError, out resultError);
        }

        /// <inheritdoc cref="SimplifySloppy(Span{uint}, ReadOnlySpan{uint}, ReadOnlySpan{float}, int, int, ReadOnlySpan{SimplifyVertexFlags}, int, float, out float)"/>
        public static int SimplifySloppy(Span<uint> destination, ReadOnlySpan<uint> indices, ReadOnlySpan<float> vertexPositions, int vertexCount, int vertexPositionsStride, ReadOnlySpan<SimplifyVertexFlags> vertexLock, int targetIndexCount, float targetError) =>
            SimplifySloppy(destination, indices, vertexPositions, vertexCount, vertexPositionsStride, vertexLock, targetIndexCount, targetError, out _);

        /// <summary>
        /// Reduces the number of triangles in the mesh by removing small isolated parts of the mesh.
        /// </summary>
        /// <param name="destination">Receives the new index data; must hold <paramref name="indices"/>.Length elements. May be the same memory as <paramref name="indices"/>.</param>
        /// <param name="indices">Triangle list.</param>
        /// <param name="vertexPositions">Positions: three floats at the start of each vertex.</param>
        /// <param name="vertexCount">Number of vertices.</param>
        /// <param name="vertexPositionsStride">Floats from one vertex to the next (3 to 64).</param>
        /// <param name="targetError">Error relative to the mesh extents that can be tolerated, from 0 to 1: parts smaller than this go.</param>
        /// <returns>The number of indices after simplification. They reference the original vertices.</returns>
        public static int SimplifyPrune(Span<uint> destination, ReadOnlySpan<uint> indices, ReadOnlySpan<float> vertexPositions, int vertexCount, int vertexPositionsStride, float targetError)
        {
            CheckMesh(destination, indices, vertexPositions, vertexCount, vertexPositionsStride, 0, targetError);

            indices.CopyTo(destination);
            return SimplifierCore.SimplifyPrune(destination, indices.Length, vertexPositions, vertexCount, vertexPositionsStride, targetError);
        }

        /// <summary>
        /// Reduces the number of points in the cloud to reach the given target.
        /// </summary>
        /// <param name="destination">Receives the indices of the points kept; must hold <paramref name="targetVertexCount"/> elements.</param>
        /// <param name="vertexPositions">Positions: three floats at the start of each vertex.</param>
        /// <param name="vertexCount">Number of points.</param>
        /// <param name="vertexPositionsStride">Floats from one vertex to the next (3 to 64).</param>
        /// <param name="vertexColors">Empty, or colors: three floats at the start of each vertex.</param>
        /// <param name="vertexColorsStride">Floats from one vertex's color to the next (3 to 64; ignored without colors).</param>
        /// <param name="colorWeight">Priority of color relative to position; 1 is a safe default.</param>
        /// <param name="targetVertexCount">The point count to aim for.</param>
        /// <returns>The number of points after simplification.</returns>
        public static int SimplifyPoints(Span<uint> destination, ReadOnlySpan<float> vertexPositions, int vertexCount, int vertexPositionsStride, ReadOnlySpan<float> vertexColors, int vertexColorsStride, float colorWeight, int targetVertexCount)
        {
            CheckPositions(vertexPositions, vertexCount, vertexPositionsStride);
            if (targetVertexCount < 0 || targetVertexCount > vertexCount)
                throw new ArgumentOutOfRangeException(nameof(targetVertexCount), "The target can't be more than the vertex count.");
            if (destination.Length < targetVertexCount)
                throw new ArgumentException("The destination must hold targetVertexCount indices.", nameof(destination));
            if (!vertexColors.IsEmpty)
            {
                if (vertexColorsStride < 3 || vertexColorsStride > 64)
                    throw new ArgumentOutOfRangeException(nameof(vertexColorsStride), "The color stride must be 3 to 64 floats.");
                if (vertexCount > 0 && vertexColors.Length < (long)(vertexCount - 1) * vertexColorsStride + 3)
                    throw new ArgumentException("There are fewer colors than vertices.", nameof(vertexColors));
            }

            return SimplifierCore.SimplifyPoints(destination, vertexPositions, vertexCount, vertexPositionsStride, vertexColors, vertexColorsStride, colorWeight, targetVertexCount);
        }

        /// <summary>
        /// The error scaling factor used by the simplifier to convert between absolute and relative extents.
        /// Divide an absolute error by it to pass it as a target error; multiply a relative result error by it to get the absolute error.
        /// </summary>
        /// <param name="vertexPositions">Positions: three floats at the start of each vertex.</param>
        /// <param name="vertexCount">Number of vertices.</param>
        /// <param name="vertexPositionsStride">Floats from one vertex to the next (3 to 64).</param>
        public static float SimplifyScale(ReadOnlySpan<float> vertexPositions, int vertexCount, int vertexPositionsStride)
        {
            CheckPositions(vertexPositions, vertexCount, vertexPositionsStride);

            return SimplifierCore.RescalePositions(null, vertexPositions, vertexCount, vertexPositionsStride);
        }

        // ---- Argument checks: meshoptimizer's asserts, and what memory safety needs besides ----

        static void CheckPositions(ReadOnlySpan<float> vertexPositions, int vertexCount, int vertexPositionsStride)
        {
            if (vertexCount < 0)
                throw new ArgumentOutOfRangeException(nameof(vertexCount));
            if (vertexPositionsStride < 3 || vertexPositionsStride > 64)
                throw new ArgumentOutOfRangeException(nameof(vertexPositionsStride), "The position stride must be 3 to 64 floats.");
            if (vertexCount > 0 && vertexPositions.Length < (long)(vertexCount - 1) * vertexPositionsStride + 3)
                throw new ArgumentException("There are fewer positions than vertices.", nameof(vertexPositions));
        }

        static void CheckMesh(Span<uint> destination, ReadOnlySpan<uint> indices, ReadOnlySpan<float> vertexPositions, int vertexCount, int vertexPositionsStride, int targetIndexCount, float targetError)
        {
            CheckPositions(vertexPositions, vertexCount, vertexPositionsStride);
            if (indices.Length % 3 != 0)
                throw new ArgumentException("The index count must be a multiple of 3.", nameof(indices));
            if (destination.Length < indices.Length)
                throw new ArgumentException("The destination must hold as many indices as the source.", nameof(destination));
            if (targetIndexCount < 0 || targetIndexCount > indices.Length)
                throw new ArgumentOutOfRangeException(nameof(targetIndexCount), "The target can't be more than the index count.");
            if (!(targetError >= 0))
                throw new ArgumentOutOfRangeException(nameof(targetError), "The target error can't be negative.");

            for (int i = 0; i < indices.Length; ++i)
                if (indices[i] >= (uint)vertexCount)
                    throw new ArgumentException($"Index {indices[i]} at {i} is out of range for {vertexCount} vertices.", nameof(indices));
        }

        static void CheckAttributes(ReadOnlySpan<float> vertexAttributes, int vertexCount, int vertexAttributesStride, ReadOnlySpan<float> attributeWeights)
        {
            int attributeCount = attributeWeights.Length;
            if (attributeCount > MaxAttributes)
                throw new ArgumentOutOfRangeException(nameof(attributeWeights), $"At most {MaxAttributes} attributes.");
            for (int i = 0; i < attributeCount; ++i)
                if (!(attributeWeights[i] >= 0))
                    throw new ArgumentOutOfRangeException(nameof(attributeWeights), "Attribute weights can't be negative.");
            if (attributeCount == 0)
                return;
            if (vertexAttributesStride < attributeCount || vertexAttributesStride > 64)
                throw new ArgumentOutOfRangeException(nameof(vertexAttributesStride), "The attribute stride must be at least the attribute count and at most 64 floats.");
            if (vertexCount > 0 && vertexAttributes.Length < (long)(vertexCount - 1) * vertexAttributesStride + attributeCount)
                throw new ArgumentException("There are fewer attributes than vertices.", nameof(vertexAttributes));
        }

        static void CheckLock(ReadOnlySpan<SimplifyVertexFlags> vertexLock, int vertexCount)
        {
            if (!vertexLock.IsEmpty && vertexLock.Length < vertexCount)
                throw new ArgumentException("The lock array must be empty or have a value for every vertex.", nameof(vertexLock));
        }
    }
}
