using System;
using MeshOptimizerSharp.Internal;
using Xunit;

namespace MeshOptimizerSharp.Tests
{
    /// <summary>
    /// meshoptimizer's own simplifier tests (demo/tests.cpp, v1.3), one for one. Strides are in floats here.
    /// Where the C++ passes a NULL destination (it returns before writing), these pass a buffer, as the C# API requires.
    /// </summary>
    public class UpstreamTests
    {
        static void Same(uint[] expected, ReadOnlySpan<uint> actual)
        {
            Assert.Equal(expected, actual.Slice(0, expected.Length).ToArray());
        }

        [Fact]
        public void Simplify()
        {
            // 0
            // 1 2
            // 3 4 5
            uint[] ib = { 0, 2, 1, 1, 2, 3, 3, 2, 4, 2, 5, 4 };
            float[] vb = { 0, 4, 0, 0, 1, 0, 2, 2, 0, 0, 0, 0, 1, 0, 0, 4, 0, 0 };

            Assert.Equal(3, Simplifier.Simplify(ib, ib, vb, 6, 3, 3, 1e-2f, SimplifyOptions.None, out float error));
            Assert.True(error < 1e-4f);
            Same(new uint[] { 0, 5, 3 }, ib);
        }

        [Fact]
        public void SimplifyStuck()
        {
            // tetrahedron can't be simplified due to collapse error restrictions
            float[] vb1 = { 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1 };
            uint[] ib1 = { 0, 1, 2, 0, 2, 3, 0, 3, 1, 2, 1, 3 };

            Assert.Equal(12, Simplifier.Simplify(ib1, ib1, vb1, 4, 3, 6, 1e-3f));

            // 5-vertex strip can't be simplified due to topology restriction since middle triangle has flipped winding
            float[] vb2 = { 0, 0, 0, 1, 0, 0, 2, 0, 0, 0.5f, 1, 0, 1.5f, 1, 0 };
            uint[] ib2 = { 0, 1, 3, 3, 1, 4, 1, 2, 4 }; // ok
            uint[] ib3 = { 0, 1, 3, 1, 3, 4, 1, 2, 4 }; // flipped

            Assert.Equal(6, Simplifier.Simplify(ib2, ib2, vb2, 5, 3, 6, 1e-3f));
            Assert.Equal(9, Simplifier.Simplify(ib3, ib3, vb2, 5, 3, 6, 1e-3f));

            // 4-vertex quad with a locked corner can't be simplified due to border error-induced restriction
            float[] vb4 = { 0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0 };
            uint[] ib4 = { 0, 1, 3, 0, 3, 2 };

            Assert.Equal(6, Simplifier.Simplify(ib4, ib4, vb4, 4, 3, 3, 1e-3f));

            // 4-vertex quad with a locked corner can't be simplified due to border error-induced restriction
            float[] vb5 = { 0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0, 1, 1, 0 };
            uint[] ib5 = { 0, 1, 4, 0, 3, 2 };

            Assert.Equal(6, Simplifier.Simplify(ib5, ib5, vb5, 5, 3, 3, 1e-3f));
        }

        [Fact]
        public void SimplifySloppyStuck()
        {
            float[] vb = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };
            uint[] ib = { 0, 1, 2, 0, 1, 2 };
            var target = new uint[6];

            // simplifying down to 0 triangles results in 0 immediately
            Assert.Equal(0, Simplifier.SimplifySloppy(target, ib.AsSpan(0, 3), vb, 3, 3, default, 0, 0f));

            // simplifying down to 2 triangles given that all triangles are degenerate results in 0 as well
            Assert.Equal(0, Simplifier.SimplifySloppy(target, ib, vb, 3, 3, default, 6, 0f));
        }

        [Fact]
        public void SimplifySloppyLocks()
        {
            uint[] ib = { 0, 2, 1, 1, 2, 3, 3, 2, 4, 2, 5, 4 };
            float[] vb = { 0, 4, 0, 0, 1, 0, 2, 2, 0, 0, 0, 0, 1, 0, 0, 4, 0, 0 };

            // lock spine
            var locks = new SimplifyVertexFlags[] { SimplifyVertexFlags.Lock, 0, SimplifyVertexFlags.Lock, 0, 0, SimplifyVertexFlags.Lock };

            Assert.Equal(6, Simplifier.SimplifySloppy(ib, ib, vb, 6, 3, locks, 3, 1f, out float error));
            Assert.Equal(0f, error);
            Same(new uint[] { 0, 2, 1, 1, 2, 5 }, ib);
        }

        [Fact]
        public void SimplifyPointsStuck()
        {
            float[] vb = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };

            // simplifying down to 0 points results in 0 immediately
            Assert.Equal(0, Simplifier.SimplifyPoints(default, vb, 3, 3, default, 0, 0, 0));
        }

        [Fact]
        public void SimplifyFlip()
        {
            // this mesh has been constructed by taking a tessellated irregular grid with a square cutout
            // and progressively collapsing edges until the only ones left violate border or flip constraints.
            // there is only one valid non-flip collapse, so we validate that we take it; when flips are allowed,
            // the wrong collapse is picked instead.
            float[] vb =
            {
                1.000000f, 1.000000f, -1.000000f,
                1.000000f, 1.000000f, 1.000000f,
                1.000000f, -1.000000f, 1.000000f,
                1.000000f, -0.200000f, -0.200000f,
                1.000000f, 0.200000f, -0.200000f,
                1.000000f, -0.200000f, 0.200000f,
                1.000000f, 0.200000f, 0.200000f,
                1.000000f, 0.500000f, -0.500000f,
                1.000000f, -1.000000f, 0.000000f,
            };

            // the collapse we expect is 7 -> 0
            uint[] ib =
            {
                7, 4, 3,
                1, 2, 5,
                7, 1, 6,
                7, 8, 0, // gets removed
                7, 6, 4,
                8, 5, 2,
                8, 7, 3,
                8, 3, 5,
                5, 6, 1,
                7, 0, 1, // gets removed
            };

            uint[] expected = { 0, 4, 3, 1, 2, 5, 0, 1, 6, 0, 6, 4, 8, 5, 2, 8, 0, 3, 8, 3, 5, 5, 6, 1 };

            Assert.Equal(24, Simplifier.Simplify(ib, ib, vb, 9, 3, 3, 1e-3f));
            Same(expected, ib);
        }

        [Fact]
        public void SimplifyScale()
        {
            float[] vb = { 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 3 };

            Assert.Equal(3f, Simplifier.SimplifyScale(vb, 4, 3));
        }

        [Fact]
        public void SimplifyDegenerate()
        {
            float[] vb = { 0, 0, 0, 0, 1, 0, 0, 2, 0, 1, 0, 0, 2, 0, 0, 1, 1, 0 };

            // 0 1 2
            // 3 5
            // 4
            uint[] ib =
            {
                0, 1, 3,
                3, 1, 5,
                1, 2, 5,
                3, 5, 4,
                1, 0, 1, // these two degenerate triangles create a fake reverse edge
                0, 3, 0, // which breaks border classification
            };

            Assert.Equal(6, Simplifier.Simplify(ib, ib, vb, 6, 3, 3, 1e-3f));
            Same(new uint[] { 0, 1, 4, 4, 1, 2 }, ib);
        }

        static readonly float[] Grid3 = { 0, 0, 0, 0, 1, 0, 0, 2, 0, 1, 0, 0, 1, 1, 0, 1, 2, 0, 2, 0, 0, 2, 1, 0, 2, 2, 0 };

        // 0 1 2
        // 3 4 5
        // 6 7 8
        static uint[] Grid3Indices() => new uint[] { 0, 1, 3, 3, 1, 4, 1, 2, 4, 4, 2, 5, 3, 4, 6, 6, 4, 7, 4, 5, 7, 7, 5, 8 };

        [Fact]
        public void SimplifyLockBorder()
        {
            uint[] ib = Grid3Indices();

            Assert.Equal(18, Simplifier.Simplify(ib, ib, Grid3, 9, 3, 3, 1e-3f, SimplifyOptions.LockBorder));
            Same(new uint[] { 0, 1, 3, 1, 2, 3, 3, 2, 5, 6, 3, 7, 3, 5, 7, 7, 5, 8 }, ib);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SimplifyAttr(bool skipG)
        {
            var vb = new float[8 * 3 * 6];

            for (int y = 0; y < 8; ++y)
            {
                // first four rows are a blue gradient, next four rows are a yellow gradient
                float r = (y < 4) ? 0.8f + y * 0.05f : 0f;
                float g = (y < 4) ? 0.8f + y * 0.05f : 0f;
                float b = (y < 4) ? 0f : 0.8f + (7 - y) * 0.05f;

                for (int x = 0; x < 3; ++x)
                {
                    int v = (y * 3 + x) * 6;
                    vb[v + 0] = x;
                    vb[v + 1] = y;
                    vb[v + 2] = 0.03f * x + 0.03f * (y % 2) + (x == 2 && y == 7 ? 1 : 0) * 0.03f;
                    vb[v + 3] = r;
                    vb[v + 4] = g;
                    vb[v + 5] = b;
                }
            }

            var ib = new uint[7 * 2 * 6];

            for (int y = 0; y < 7; ++y)
            {
                for (int x = 0; x < 2; ++x)
                {
                    int t = (y * 2 + x) * 6;
                    ib[t + 0] = (uint)((y + 0) * 3 + (x + 0));
                    ib[t + 1] = (uint)((y + 0) * 3 + (x + 1));
                    ib[t + 2] = (uint)((y + 1) * 3 + (x + 0));
                    ib[t + 3] = (uint)((y + 1) * 3 + (x + 0));
                    ib[t + 4] = (uint)((y + 0) * 3 + (x + 1));
                    ib[t + 5] = (uint)((y + 1) * 3 + (x + 1));
                }
            }

            float[] attrWeights = { 0.5f, skipG ? 0f : 0.5f, 0.5f };

            // *0  1   *2
            //  3  4    5
            //  6  7    8
            // *9  10 *11
            // *12 13 *14
            //  15 16  17
            //  18 19  20
            // *21 22 *23
            uint[] expected = { 0, 2, 11, 0, 11, 9, 9, 11, 12, 12, 11, 14, 12, 14, 23, 12, 23, 21 };

            Assert.Equal(18, Simplifier.SimplifyWithAttributes(ib, ib, vb, 8 * 3, 6, vb.AsSpan(3), 6, attrWeights, default, 6 * 3, 1e-2f));
            Same(expected, ib);
        }

        [Fact]
        public void SimplifyLockFlags()
        {
            var L = SimplifyVertexFlags.Lock;
            var locks = new[] { L, L, L, L, SimplifyVertexFlags.None, L, L, L, L };
            uint[] ib = Grid3Indices();

            Assert.Equal(18, Simplifier.SimplifyWithAttributes(ib, ib, Grid3, 9, 3, default, 0, default, locks, 3, 1e-3f, SimplifyOptions.None));
            Same(new uint[] { 0, 1, 3, 1, 2, 3, 3, 2, 5, 6, 3, 7, 3, 5, 7, 7, 5, 8 }, ib);
        }

        [Fact]
        public void SimplifyLockFlagsSeam()
        {
            float[] vb = { 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 2, 0, 1, 0, 0, 1, 1, 0, 1, 1, 0, 1, 2, 0, 2, 0, 0, 2, 1, 0, 2, 1, 0, 2, 2, 0 };

            static SimplifyVertexFlags[] Locks(params int[] l) => Array.ConvertAll(l, v => (SimplifyVertexFlags)v);
            var lock0 = Locks(1, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 1);
            var lock1 = Locks(1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1);
            var lock2 = Locks(1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1);
            var lock3 = Locks(1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1);

            // 0 1-2 3
            // 4 5-6 7
            // 8 9-10 11
            uint[] ib = { 0, 1, 4, 4, 1, 5, 4, 5, 8, 8, 5, 9, 2, 3, 6, 6, 3, 7, 6, 7, 10, 10, 7, 11 };

            var res = new uint[24];
            // with no locks, we should be able to collapse the entire mesh (vertices 1-2 and 9-10 are locked but others can move towards them)
            Assert.Equal(0, Simplifier.SimplifyWithAttributes(res, ib, vb, 12, 3, default, 0, default, default, 0, 1f, SimplifyOptions.None));

            // with corners locked, we should get two quads
            Assert.Equal(12, Simplifier.SimplifyWithAttributes(res, ib, vb, 12, 3, default, 0, default, lock0, 0, 1f, SimplifyOptions.None));

            // with both sides locked, we can only collapse the seam spine
            Assert.Equal(18, Simplifier.SimplifyWithAttributes(res, ib, vb, 12, 3, default, 0, default, lock1, 0, 1f, SimplifyOptions.None));

            // with seam spine locked, we can collapse nothing; note that we intentionally test two different lock configurations
            // they each lock only one side of the seam spine, which should be equivalent
            Assert.Equal(24, Simplifier.SimplifyWithAttributes(res, ib, vb, 12, 3, default, 0, default, lock2, 0, 1f, SimplifyOptions.None));
            Assert.Equal(24, Simplifier.SimplifyWithAttributes(res, ib, vb, 12, 3, default, 0, default, lock3, 0, 1f, SimplifyOptions.None));
        }

        [Fact]
        public void SimplifySparse()
        {
            float[] vb = { 0, 0, 100, 0, 1, 0, 0, 2, 100, 1, 0, 0.1f, 1, 1, 0.1f, 1, 2, 0.1f, 2, 0, 100, 2, 1, 0, 2, 2, 100 };
            float[] vba = { 100, 0.5f, 100, 0.5f, 0.5f, 0, 100, 0.5f, 100 };
            float[] aw = { 0.5f };
            var locks = Array.ConvertAll(new[] { 8, 1, 8, 1, 0, 1, 8, 1, 8 }, v => (SimplifyVertexFlags)v);

            //   1
            // 3 4 5
            //   7
            uint[] ib = { 3, 1, 4, 1, 5, 4, 3, 4, 7, 4, 5, 7 };

            var res = new uint[12];

            // vertices 3-4-5 are slightly elevated along Z which guides the collapses when only using geometry
            uint[] expected = { 1, 5, 3, 3, 5, 7 };

            Assert.Equal(6, Simplifier.Simplify(res, ib, vb, 9, 3, 6, 1e-3f, SimplifyOptions.Sparse));
            Same(expected, res);

            // vertices 1-4-7 have a crease in the attribute value which guides the collapses the opposite way when weighing attributes sufficiently
            uint[] expecteda = { 3, 1, 7, 1, 5, 7 };

            Assert.Equal(6, Simplifier.SimplifyWithAttributes(res, ib, vb, 9, 3, vba, 1, aw, locks, 6, 1e-1f, SimplifyOptions.Sparse));
            Same(expecteda, res);

            // a final test validates that destination can alias when using sparsity
            Assert.Equal(6, Simplifier.Simplify(ib, ib, vb, 9, 3, 6, 1e-3f, SimplifyOptions.Sparse));
            Same(expected, ib);
        }

        [Fact]
        public void SimplifyErrorAbsolute()
        {
            float[] vb = { 0, 0, 0, 0, 1, 0, 0, 2, 0, 1, 0, 0, 1, 1, 1, 1, 2, 0, 2, 0, 0, 2, 1, 0, 2, 2, 0 };
            uint[] ib = Grid3Indices();

            Assert.Equal(18, Simplifier.Simplify(ib, ib, vb, 9, 3, 18, 2f, SimplifyOptions.LockBorder | SimplifyOptions.ErrorAbsolute, out float error));
            Assert.True(MathF.Abs(error - 0.85f) < 0.01f);
        }

        [Fact]
        public void SimplifySeam()
        {
            // xyz+attr
            float[] vb =
            {
                0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 0, 2, 0, 1,
                1, 0, 0, 0, 1, 1, 0.3f, 0, 1, 1, 0.3f, 1, 1, 2, 0, 1,
                2, 0, 0, 0, 2, 1, 0.1f, 0, 2, 1, 0.1f, 1, 2, 2, 0, 1,
                3, 0, 0, 0, 3, 1, 0, 0, 3, 1, 0, 1, 3, 2, 0, 1,
            };

            // 0   1-2   3
            // 4   5-6   7
            // 8   9-10 11
            // 12 13-14 15
            uint[] ib = { 0, 1, 4, 4, 1, 5, 2, 3, 6, 6, 3, 7, 4, 5, 8, 8, 5, 9, 6, 7, 10, 10, 7, 11, 8, 9, 12, 12, 9, 13, 10, 11, 14, 14, 11, 15 };

            // note: vertices 1-2 and 13-14 are classified as locked, because they are on a seam & a border
            uint[] expected = { 0, 1, 13, 2, 3, 14, 0, 13, 12, 14, 3, 15 };

            var res = new uint[36];

            Assert.Equal(12, Simplifier.Simplify(res, ib, vb, 16, 4, 12, 1f, SimplifyOptions.None, out float error));
            Same(expected, res);
            Assert.True(MathF.Abs(error - 0.1f) < 0.01f); // the error is not zero because there is a difference in height between the seam vertices

            float[] aw = { 1 };
            Assert.Equal(12, Simplifier.SimplifyWithAttributes(res, ib, vb, 16, 4, vb.AsSpan(3), 4, aw, default, 12, 2f, SimplifyOptions.None, out error));
            Same(expected, res);
            Assert.True(MathF.Abs(error - 0.1f) < 0.01f); // the same error as above because the attribute is constant on either side of the seam
        }

        [Fact]
        public void SimplifySeamFake()
        {
            // xyz+attr
            float[] vb = { 0, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 2, 0, 0, 0, 3 };
            uint[] ib = { 0, 1, 2, 2, 1, 3 };

            Assert.Equal(6, Simplifier.Simplify(ib, ib, vb, 4, 4, 0, 1f));
        }

        [Fact]
        public void SimplifySeamAttr()
        {
            // xyz+attr
            float[] vb =
            {
                0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0,
                1, 0, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 2, 0, 1,
                4, 0, 0, 2, 4, 1, 0, 2, 4, 1, 0, 2, 4, 2, 0, 2,
            };

            // 0   1-2   3
            // 4   5-6   7
            // 8   9-10 11
            uint[] ib = { 0, 1, 4, 4, 1, 5, 2, 3, 6, 6, 3, 7, 4, 5, 8, 8, 5, 9, 6, 7, 10, 10, 7, 11 };

            // note: vertices 1-2 and 9-10 are classified as locked, because they are on a seam & a border
            uint[] expected = { 0, 1, 4, 2, 3, 7, 4, 1, 8, 8, 1, 9, 2, 7, 10, 10, 7, 11 };

            var res = new uint[24];
            float[] aw = { 1 };

            Assert.Equal(18, Simplifier.SimplifyWithAttributes(res, ib, vb, 12, 4, vb.AsSpan(3), 4, aw, default, 12, 2f, SimplifyOptions.LockBorder, out float error));
            Same(expected, res);
            Assert.True(MathF.Abs(error - 0.35f) < 0.01f);
        }

        [Fact]
        public void SimplifyDebug()
        {
            uint[] ib = { 0, 2, 1, 1, 2, 3, 3, 2, 4, 2, 5, 4 };
            float[] vb = { 0, 4, 0, 0, 1, 0, 2, 2, 0, 0, 0, 0, 1, 0, 0, 4, 0, 0 };

            uint[] expected = { 0 | (9u << 28), 5 | (9u << 28), 3 | (9u << 28) };

            // InternalDebug isn't public, as in meshoptimizer
            Assert.Equal(3, SimplifierCore.SimplifyEdge(ib, 12, vb, 6, 3, default, 0, default, 0, default, 3, 1e-2f, SimplifierCore.InternalDebug, out float error, default, default));
            Assert.True(error < 1e-4f);
            Same(expected, ib);
        }

        [Fact]
        public void SimplifyPrune()
        {
            // 0
            // 1 2
            // 3 4 5
            // +
            // 6 7 8 (same position)
            uint[] ib = { 3, 2, 4, 0, 2, 1, 1, 2, 3, 2, 5, 4, 6, 7, 8 };
            float[] vb = { 0, 4, 0, 0, 1, 0, 2, 2, 0, 0, 0, 0, 1, 0, 0, 4, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1 };

            uint[] expected = { 0, 5, 3 };

            Assert.Equal(3, Simplifier.Simplify(ib, ib, vb, 9, 3, 3, 1e-2f, SimplifyOptions.Prune, out float error));
            Assert.True(error < 1e-4f);
            Same(expected, ib);

            // re-run prune with and without sparsity on a small subset to make sure the component code correctly handles sparse subsets
            Assert.Equal(3, Simplifier.Simplify(ib.AsSpan(0, 3), ib.AsSpan(0, 3), vb, 9, 3, 3, 1e-2f, SimplifyOptions.Prune, out error));
            Assert.Equal(3, Simplifier.Simplify(ib.AsSpan(0, 3), ib.AsSpan(0, 3), vb, 9, 3, 3, 1e-2f, SimplifyOptions.Prune | SimplifyOptions.Sparse, out error));
            Same(expected, ib);
        }

        static readonly float[] ThreeTriangles = { 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 2, 1, 2, 0, 1, 0, 0, 2, 0, 4, 2, 4, 0, 2 };

        [Fact]
        public void SimplifyPruneCleanup()
        {
            uint[] ib = { 0, 1, 2, 3, 4, 5, 6, 7, 8 };

            Assert.Equal(3, Simplifier.Simplify(ib, ib, ThreeTriangles, 9, 3, 3, 1f, SimplifyOptions.LockBorder | SimplifyOptions.Prune, out float error));
            Assert.True(MathF.Abs(error - 0.37f) < 0.01f);
            Same(new uint[] { 6, 7, 8 }, ib);
        }

        [Fact]
        public void SimplifyPruneFunc()
        {
            uint[] ib = { 0, 1, 2, 3, 4, 5, 6, 7, 8 };

            Assert.Equal(3, Simplifier.SimplifyPrune(ib, ib, ThreeTriangles, 9, 3, 0.5f));
            Same(new uint[] { 6, 7, 8 }, ib);
        }

        static float[] UpdateVertices() => new[]
        {
            0, 0, 0, 0,
            1, 1, 0, 0,
            2, 0, 0, 0,
            0.9f, 0.2f, 0.1f, 0.2f,
            1.1f, 0.2f, 0.1f, 0.1f,
        };

        //     1
        //    3 4
        // 0       2
        static uint[] UpdateIndices() => new uint[] { 0, 1, 3, 3, 1, 4, 4, 1, 2, 0, 3, 2, 3, 4, 2 };

        [Fact]
        public void SimplifyUpdate()
        {
            float[] vb = UpdateVertices();
            uint[] ib = UpdateIndices();
            float[] attrWeight = { 1f };

            Assert.Equal(9, Simplifier.SimplifyWithUpdate(ib, vb, 5, 4, vb.AsSpan(3), 4, attrWeight, default, 9, 1f));
            Same(new uint[] { 0, 1, 3, 3, 1, 2, 0, 3, 2 }, ib);

            // border vertices haven't moved but may have small floating point drift
            for (int i = 0; i < 3; ++i)
                Assert.True(MathF.Abs(vb[i * 4 + 3]) < 1e-6f);

            // center vertex got updated
            Assert.True(MathF.Abs(vb[3 * 4 + 0] - 0.88f) < 1e-2f);
            Assert.True(MathF.Abs(vb[3 * 4 + 1] - 0.19f) < 1e-2f);
            Assert.True(MathF.Abs(vb[3 * 4 + 2] - 0.11f) < 1e-2f);
            Assert.True(MathF.Abs(vb[3 * 4 + 3] - 0.18f) < 1e-2f);
        }

        [Theory]
        [InlineData(SimplifyOptions.None)]
        [InlineData(SimplifyOptions.Sparse)]
        public void SimplifyUpdateLocked(SimplifyOptions options)
        {
            float[] vb = UpdateVertices();
            uint[] ib = UpdateIndices();
            float[] attrWeight = { 1f };
            var locks = new SimplifyVertexFlags[] { SimplifyVertexFlags.None, 0, 0, SimplifyVertexFlags.Lock, 0 };

            Assert.Equal(9, Simplifier.SimplifyWithUpdate(ib, vb, 5, 4, vb.AsSpan(3), 4, attrWeight, locks, 9, 1f, options));
            Same(new uint[] { 0, 1, 3, 3, 1, 2, 0, 3, 2 }, ib);

            for (int i = 0; i < 3; ++i)
                Assert.True(MathF.Abs(vb[i * 4 + 3]) < 1e-6f);

            // locking guarantees exact result
            Assert.Equal(0.9f, vb[3 * 4 + 0]);
            Assert.Equal(0.2f, vb[3 * 4 + 1]);
            Assert.Equal(0.1f, vb[3 * 4 + 2]);
            Assert.Equal(0.2f, vb[3 * 4 + 3]);
        }

        [Fact]
        public void SimplifyFolds()
        {
            float[] vb = { 0, 0, 0, 1, 0, 0, 2, 0, 0, 0, 1, 0, 1, 1, 0, 2, 1, 0 };

            // 0 1 2
            // 3 4 5 + flipped versions
            uint[] ib = { 0, 1, 3, 3, 1, 4, 1, 2, 4, 4, 2, 5, 0, 3, 1, 3, 4, 1, 1, 4, 2, 4, 5, 2 };

            var result = new uint[24];

            // without fold preservation, the errors for all collapses are close to zero because there are no open edges to prevent this
            Assert.Equal(0, Simplifier.Simplify(result, ib, vb, 6, 3, 0, 1e-3f));
            Assert.Equal(12, Simplifier.Simplify(result, ib, vb, 6, 3, 0, 1e-3f, SimplifyOptions.PreserveFolds));

            Same(new uint[] { 0, 2, 3, 3, 2, 5, 0, 3, 2, 3, 5, 2 }, result);
        }
    }
}
