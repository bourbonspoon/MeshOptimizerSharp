using System;
using System.Runtime.InteropServices;
using Xunit;

namespace MeshOptimizerSharp.Tests
{
    /// <summary>The C# surface: where meshoptimizer asserts, these throw; empty input is fine; int indices cast through.</summary>
    public class ApiTests
    {
        static readonly float[] Quad = { 0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0 };
        static readonly uint[] QuadIndices = { 0, 1, 3, 0, 3, 2 };

        [Fact]
        public void EmptyMeshes()
        {
            Assert.Equal(0, Simplifier.Simplify(default, default, default, 0, 3, 0, 0.01f));
            Assert.Equal(0, Simplifier.SimplifyWithAttributes(default, default, default, 0, 3, default, 0, default, default, 0, 0.01f));
            Assert.Equal(0, Simplifier.SimplifySloppy(default, default, default, 0, 3, default, 0, 0.01f));
            Assert.Equal(0, Simplifier.SimplifyPrune(default, default, default, 0, 3, 0.01f));
            Assert.Equal(0, Simplifier.SimplifyPoints(default, default, 0, 3, default, 0, 1, 0));
            Assert.Equal(0f, Simplifier.SimplifyScale(default, 0, 3));
        }

        [Fact]
        public void BadArgumentsThrow()
        {
            var dest = new uint[6];

            Assert.Throws<ArgumentException>(() => Simplifier.Simplify(dest, QuadIndices.AsSpan(0, 4), Quad, 4, 3, 0, 0.01f)); // not triangles
            Assert.Throws<ArgumentException>(() => Simplifier.Simplify(new uint[3], QuadIndices, Quad, 4, 3, 0, 0.01f)); // destination too small
            Assert.Throws<ArgumentException>(() => Simplifier.Simplify(dest, new uint[] { 0, 1, 4 }, Quad, 4, 3, 0, 0.01f)); // index out of range
            Assert.Throws<ArgumentException>(() => Simplifier.Simplify(dest, QuadIndices, Quad, 5, 3, 0, 0.01f)); // too few positions
            Assert.Throws<ArgumentOutOfRangeException>(() => Simplifier.Simplify(dest, QuadIndices, Quad, 4, 2, 0, 0.01f)); // stride
            Assert.Throws<ArgumentOutOfRangeException>(() => Simplifier.Simplify(dest, QuadIndices, Quad, 4, 3, 7, 0.01f)); // target
            Assert.Throws<ArgumentOutOfRangeException>(() => Simplifier.Simplify(dest, QuadIndices, Quad, 4, 3, 0, -1f)); // error
            Assert.Throws<ArgumentOutOfRangeException>(() => Simplifier.Simplify(dest, QuadIndices, Quad, 4, 3, 0, float.NaN));

            Assert.Throws<ArgumentOutOfRangeException>(() => Simplifier.SimplifyWithAttributes(dest, QuadIndices, Quad, 4, 3, Quad, 3, new float[33], default, 0, 0.01f)); // too many attributes
            Assert.Throws<ArgumentOutOfRangeException>(() => Simplifier.SimplifyWithAttributes(dest, QuadIndices, Quad, 4, 3, Quad, 3, new[] { -1f }, default, 0, 0.01f)); // negative weight
            Assert.Throws<ArgumentException>(() => Simplifier.SimplifyWithAttributes(dest, QuadIndices, Quad, 4, 3, Quad.AsSpan(0, 6), 3, new[] { 1f }, default, 0, 0.01f)); // too few attributes
            Assert.Throws<ArgumentException>(() => Simplifier.SimplifyWithAttributes(dest, QuadIndices, Quad, 4, 3, default, 0, default, new SimplifyVertexFlags[2], 0, 0.01f)); // short lock

            Assert.Throws<ArgumentOutOfRangeException>(() => Simplifier.SimplifyPoints(dest, Quad, 4, 3, default, 0, 1, 5)); // target over the count
            Assert.Throws<ArgumentException>(() => Simplifier.SimplifyPoints(new uint[1], Quad, 4, 3, default, 0, 1, 2)); // destination too small
        }

        [Fact]
        public void IntIndicesCastThrough()
        {
            int[] triangles = { 0, 1, 3, 0, 3, 2 };
            var span = MemoryMarshal.Cast<int, uint>(triangles.AsSpan());

            Assert.Equal(6, Simplifier.Simplify(span, span, Quad, 4, 3, 3, 1e-3f));
        }

        [Fact]
        public void ScaleIsTheLargestExtent()
        {
            float[] stride5 = { 1, 2, 3, 99, 99, -4, 2, 3, 99, 99 };

            Assert.Equal(5f, Simplifier.SimplifyScale(stride5, 2, 5));
        }
    }
}
