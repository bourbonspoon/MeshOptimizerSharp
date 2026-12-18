// A port of meshoptimizer's src/simplifier.cpp (meshoptimizer 1.3, MIT, Copyright (c) 2016-2026 Arseny Kapoulkine).
// Kept function for function and expression for expression with the C++ so that results match it bit for bit:
// float arithmetic runs in the same order (C# never fuses a multiply and an add), and the hash tables, sort and
// collapse order are the same. Pointers became managed arrays and spans; an "absent" pointer is a null array or an
// empty span. Argument checks live in the public Simplifier; the asserts here only guard the port.
//
// This work is based on:
// Michael Garland and Paul S. Heckbert. Surface simplification using quadric error metrics. 1997
// Michael Garland. Quadric-based polygonal surface simplification. 1999
// Peter Lindstrom. Out-of-Core Simplification of Large Polygonal Models. 2000
// Matthias Teschner, Bruno Heidelberger, Matthias Mueller, Danat Pomeranets, Markus Gross. Optimized Spatial Hashing for Collision Detection of Deformable Objects. 2003
// Peter Van Sandt, Yannis Chronis, Jignesh M. Patel. Efficiently Searching In-Memory Sorted Arrays: Revenge of the Interpolation Search? 2019
// Hugues Hoppe. New Quadric Metric for Simplifying Meshes with Appearance Attributes. 1999
// Hugues Hoppe, Steve Marschner. Efficient Minimization of New Quadric Metric for Simplifying Meshes with Appearance Attributes. 2000

using System;
using System.Diagnostics;
using System.Runtime.InteropServices;

namespace MeshOptimizerSharp.Internal
{
    internal static class SimplifierCore
    {
        // Options (the public SimplifyOptions values) and vertex flags (SimplifyVertexFlags).
        internal const uint LockBorder = 1 << 0;
        internal const uint Sparse = 1 << 1;
        internal const uint ErrorAbsolute = 1 << 2;
        internal const uint Prune = 1 << 3;
        internal const uint Regularize = 1 << 4;
        internal const uint Permissive = 1 << 5;
        internal const uint RegularizeLight = 1 << 6;
        internal const uint PreserveFolds = 1 << 7;
        internal const uint ErrorClamped = 1 << 8;

        // Only exposed for development in meshoptimizer; InternalSolve is what SimplifyWithUpdate sets.
        internal const uint InternalSolve = 1u << 29;
        internal const uint InternalDebug = 1u << 30;

        internal const byte VertexLock = 1 << 0;
        internal const byte VertexProtect = 1 << 1;
        internal const byte VertexPriority = 1 << 2;

        internal const int MaxAttributes = 32;

        const uint None = ~0u;

        // ---- Edge adjacency ----

        internal struct Edge
        {
            public uint next;
            public uint prev;
        }

        internal struct EdgeAdjacency
        {
            public uint[] offsets;
            public Edge[] data;
        }

        static EdgeAdjacency PrepareEdgeAdjacency(int indexCount, int vertexCount)
        {
            return new EdgeAdjacency { offsets = new uint[vertexCount + 1], data = new Edge[indexCount] };
        }

        static void UpdateEdgeAdjacency(EdgeAdjacency adjacency, ReadOnlySpan<uint> indices, int indexCount, int vertexCount, uint[]? remap)
        {
            int faceCount = indexCount / 3;
            uint[] offsets = adjacency.offsets; // offsets[v + 1] is the C++ (offsets + 1)[v]
            Edge[] data = adjacency.data;

            // fill edge counts
            Array.Clear(offsets, 1, vertexCount);

            for (int i = 0; i < indexCount; ++i)
            {
                uint v = remap != null ? remap[indices[i]] : indices[i];
                Debug.Assert(v < vertexCount);

                offsets[v + 1]++;
            }

            // fill offset table
            uint offset = 0;

            for (int i = 0; i < vertexCount; ++i)
            {
                uint count = offsets[i + 1];
                offsets[i + 1] = offset;
                offset += count;
            }

            Debug.Assert(offset == indexCount);

            // fill edge data
            for (int i = 0; i < faceCount; ++i)
            {
                uint a = indices[i * 3 + 0], b = indices[i * 3 + 1], c = indices[i * 3 + 2];

                if (remap != null)
                {
                    a = remap[a];
                    b = remap[b];
                    c = remap[c];
                }

                data[offsets[a + 1]].next = b;
                data[offsets[a + 1]].prev = c;
                offsets[a + 1]++;

                data[offsets[b + 1]].next = c;
                data[offsets[b + 1]].prev = a;
                offsets[b + 1]++;

                data[offsets[c + 1]].next = a;
                data[offsets[c + 1]].prev = b;
                offsets[c + 1]++;
            }

            // finalize offsets
            offsets[0] = 0;
            Debug.Assert(offsets[vertexCount] == indexCount);
        }

        // ---- Hash tables ----

        internal interface IHasher
        {
            uint Hash(uint key);
            bool Equal(uint lhs, uint rhs);
        }

        // Positions copied out densely (x, y, z per vertex, after any sparse remap): hashing reads only these.
        struct PositionHasher : IHasher
        {
            public float[] positions;

            public uint Hash(uint index)
            {
                uint x = (uint)BitConverter.SingleToInt32Bits(positions[index * 3 + 0]);
                uint y = (uint)BitConverter.SingleToInt32Bits(positions[index * 3 + 1]);
                uint z = (uint)BitConverter.SingleToInt32Bits(positions[index * 3 + 2]);

                // replace negative zero with zero
                x = (x == 0x80000000) ? 0 : x;
                y = (y == 0x80000000) ? 0 : y;
                z = (z == 0x80000000) ? 0 : z;

                // scramble bits to make sure that integer coordinates have entropy in lower bits
                x ^= x >> 17;
                y ^= y >> 17;
                z ^= z >> 17;

                // Optimized Spatial Hashing for Collision Detection of Deformable Objects
                return (x * 73856093) ^ (y * 19349663) ^ (z * 83492791);
            }

            public bool Equal(uint lhs, uint rhs)
            {
                return positions[lhs * 3 + 0] == positions[rhs * 3 + 0] && positions[lhs * 3 + 1] == positions[rhs * 3 + 1] && positions[lhs * 3 + 2] == positions[rhs * 3 + 2];
            }
        }

        struct RemapHasher : IHasher
        {
            public uint[] remap;

            public uint Hash(uint id) => id * 0x5bd1e995;

            public bool Equal(uint lhs, uint rhs) => remap[lhs] == rhs;
        }

        struct CellHasher : IHasher
        {
            public uint[]? vertexIds;

            public uint Hash(uint i)
            {
                uint h = vertexIds != null ? vertexIds[i] : i;

                // MurmurHash2 finalizer
                h ^= h >> 13;
                h *= 0x5bd1e995;
                h ^= h >> 15;
                return h;
            }

            public bool Equal(uint lhs, uint rhs) => vertexIds != null ? vertexIds[lhs] == vertexIds[rhs] : lhs == rhs;
        }

        internal static int HashBuckets2(int count)
        {
            long buckets = 1;
            while (buckets < count + count / 4)
                buckets *= 2;

            return checked((int)buckets);
        }

        // Returns the slot: the key's own, or the empty one it goes in.
        static int HashLookup2<THasher>(uint[] table, int buckets, ref THasher hasher, uint key, uint empty) where THasher : struct, IHasher
        {
            Debug.Assert(buckets > 0);
            Debug.Assert((buckets & (buckets - 1)) == 0);

            uint hashmod = (uint)buckets - 1;
            uint bucket = hasher.Hash(key) & hashmod;

            for (uint probe = 0; probe <= hashmod; ++probe)
            {
                uint item = table[bucket];

                if (item == empty)
                    return (int)bucket;

                if (hasher.Equal(item, key))
                    return (int)bucket;

                // hash collision, quadratic probing
                bucket = (bucket + probe + 1) & hashmod;
            }

            throw new InvalidOperationException("Hash table is full"); // unreachable
        }

        static void BuildPositionRemap(uint[] remap, uint[]? wedge, ReadOnlySpan<float> vertexPositionsData, int vertexCount, int vertexPositionsStride, uint[]? sparseRemap)
        {
            var dense = new float[vertexCount * 3];
            for (int i = 0; i < vertexCount; ++i)
            {
                int ri = (int)(sparseRemap != null ? sparseRemap[i] : (uint)i);
                dense[i * 3 + 0] = vertexPositionsData[ri * vertexPositionsStride + 0];
                dense[i * 3 + 1] = vertexPositionsData[ri * vertexPositionsStride + 1];
                dense[i * 3 + 2] = vertexPositionsData[ri * vertexPositionsStride + 2];
            }

            var hasher = new PositionHasher { positions = dense };

            int tableSize = HashBuckets2(vertexCount);
            var table = new uint[tableSize];
            table.AsSpan().Fill(None);

            // build forward remap: for each vertex, which other (canonical) vertex does it map to?
            // we use position equivalence for this, and remap vertices to other existing vertices
            for (int i = 0; i < vertexCount; ++i)
            {
                uint index = (uint)i;
                int entry = HashLookup2(table, tableSize, ref hasher, index, None);

                if (table[entry] == None)
                    table[entry] = index;

                remap[index] = table[entry];
            }

            if (wedge == null)
                return;

            // build wedge table: for each vertex, which other vertex is the next wedge that also maps to the same vertex?
            // entries in table form a (cyclic) wedge loop per vertex; for manifold vertices, wedge[i] == remap[i] == i
            for (int i = 0; i < vertexCount; ++i)
                wedge[i] = (uint)i;

            for (int i = 0; i < vertexCount; ++i)
                if (remap[i] != i)
                {
                    uint r = remap[i];

                    wedge[i] = wedge[r];
                    wedge[r] = (uint)i;
                }
        }

        static uint[] BuildSparseRemap(Span<uint> indices, int indexCount, int vertexCount, out int outVertexCount)
        {
            // use a bit set to compute the precise number of unique vertices
            var filter = new byte[(vertexCount + 7) / 8];

            int unique = 0;
            for (int i = 0; i < indexCount; ++i)
            {
                uint index = indices[i];
                Debug.Assert(index < vertexCount);
                unique += (filter[index / 8] & (1 << (int)(index % 8))) == 0 ? 1 : 0;
                filter[index / 8] |= (byte)(1 << (int)(index % 8));
            }

            var remap = new uint[unique];
            uint offset = 0;

            // temporary map dense => sparse
            int revremapSize = HashBuckets2(unique);
            var revremap = new uint[revremapSize];
            revremap.AsSpan().Fill(None);

            // fill remap, using revremap as a helper, and rewrite indices in the same pass
            var hasher = new RemapHasher { remap = remap };

            for (int i = 0; i < indexCount; ++i)
            {
                uint index = indices[i];
                int entry = HashLookup2(revremap, revremapSize, ref hasher, index, None);

                if (revremap[entry] == None)
                {
                    remap[offset] = index;
                    revremap[entry] = offset;
                    offset++;
                }

                indices[i] = revremap[entry];
            }

            Debug.Assert(offset == unique);
            outVertexCount = unique;

            return remap;
        }

        // ---- Vertex classification ----

        const byte KindManifold = 0; // not on an attribute seam, not on any boundary
        const byte KindBorder = 1;   // not on an attribute seam, has exactly two open edges
        const byte KindSeam = 2;     // on an attribute seam with exactly two attribute seam edges
        const byte KindComplex = 3;  // none of the above; these vertices can move as long as all wedges move to the target vertex
        const byte KindFringe = 4;   // complex vertex on a geometric border; can only move to another fringe vertex
        const byte KindLocked = 5;   // none of the above; these vertices can't move
        const int KindCount = 6;

        // manifold vertices can collapse onto anything
        // border/seam vertices can collapse onto border/seam respectively, or locked
        // complex vertices can collapse onto complex/locked
        // fringe vertices can only collapse onto fringe vertices; border, manifold and complex vertices can collapse onto them
        // a rule of thumb is that collapsing kind A into kind B preserves the kind B in the target vertex
        // for example, while we could collapse Complex into Manifold, this would mean the target vertex isn't Manifold anymore
        static readonly byte[] CanCollapse =
        {
            1, 1, 1, 1, 1, 1,
            0, 1, 0, 0, 1, 1,
            0, 0, 1, 0, 0, 1,
            0, 0, 0, 1, 1, 1,
            0, 0, 0, 0, 1, 0,
            0, 0, 0, 0, 0, 0,
        };

        // if a vertex is manifold or seam, adjoining edges are guaranteed to have an opposite edge
        // note that for seam edges, the opposite edge isn't present in the attribute-based topology
        // but is present if you consider a position-only mesh variant
        // while many complex collapses have the opposite edge, since complex vertices collapse to the
        // same wedge, keeping opposite edges separate improves the quality by considering both targets
        static readonly byte[] HasOpposite =
        {
            1, 1, 1, 1, 1, 1,
            1, 0, 1, 0, 0, 0,
            1, 1, 1, 0, 0, 1,
            1, 0, 0, 0, 0, 0,
            1, 0, 0, 0, 0, 0,
            1, 0, 1, 0, 0, 0,
        };

        static bool HasEdge(EdgeAdjacency adjacency, uint a, uint b)
        {
            uint count = adjacency.offsets[a + 1] - adjacency.offsets[a];
            uint start = adjacency.offsets[a];

            for (uint i = 0; i < count; ++i)
                if (adjacency.data[start + i].next == b)
                    return true;

            return false;
        }

        static bool HasEdge(EdgeAdjacency adjacency, uint a, uint b, uint[] remap, uint[] wedge)
        {
            uint v = a;

            do
            {
                uint count = adjacency.offsets[v + 1] - adjacency.offsets[v];
                uint start = adjacency.offsets[v];

                for (uint i = 0; i < count; ++i)
                    if (remap[adjacency.data[start + i].next] == remap[b])
                        return true;

                v = wedge[v];
            } while (v != a);

            return false;
        }

        static void ClassifyVertices(byte[] result, uint[] loop, uint[] loopback, int vertexCount, EdgeAdjacency adjacency, uint[] remap, uint[] wedge, ReadOnlySpan<byte> vertexLock, uint[]? sparseRemap, uint options)
        {
            loop.AsSpan(0, vertexCount).Fill(None);
            loopback.AsSpan(0, vertexCount).Fill(None);

            // incoming & outgoing open edges: ~0u if no open edges, i if there are more than 1
            // note that this is the same data as required in loop[] arrays; loop[] data is only used for border/seam by default
            // in permissive mode we also use it to guide complex-complex collapses, so we fill it for all vertices
            uint[] openinc = loopback;
            uint[] openout = loop;

            for (int i = 0; i < vertexCount; ++i)
            {
                uint vertex = (uint)i;

                uint count = adjacency.offsets[vertex + 1] - adjacency.offsets[vertex];
                uint start = adjacency.offsets[vertex];

                for (uint j = 0; j < count; ++j)
                {
                    uint target = adjacency.data[start + j].next;

                    if (target == vertex)
                    {
                        // degenerate triangles have two distinct edges instead of three, and the self edge
                        // is bi-directional by definition; this can break border/seam classification by "closing"
                        // the open edge from another triangle and falsely marking the vertex as manifold
                        // instead we mark the vertex as having >1 open edges which turns it into locked/complex
                        openinc[vertex] = openout[vertex] = vertex;
                    }
                    else if (!HasEdge(adjacency, target, vertex))
                    {
                        openinc[target] = (openinc[target] == None) ? vertex : target;
                        openout[vertex] = (openout[vertex] == None) ? target : vertex;
                    }
                }
            }

            for (int i = 0; i < vertexCount; ++i)
            {
                if (remap[i] == i)
                {
                    if (wedge[i] == i)
                    {
                        // no attribute seam, need to check if it's manifold
                        uint openi = openinc[i], openo = openout[i];

                        // note: we classify any vertices with no open edges as manifold
                        // this is technically incorrect - if 4 triangles share an edge, we'll classify vertices as manifold
                        // it's unclear if this is a problem in practice
                        if (openi == None && openo == None)
                        {
                            result[i] = KindManifold;
                        }
                        else if (openi != None && openo != None && remap[openi] == remap[openo] && openi != i)
                        {
                            // classify half-seams as seams (the branch below would mis-classify them as borders)
                            // half-seam is a single vertex that connects to both vertices of a potential seam
                            // treating these as seams allows collapsing the "full" seam vertex onto them
                            result[i] = KindSeam;
                        }
                        else if (openi != i && openo != i)
                        {
                            result[i] = KindBorder;
                        }
                        else
                        {
                            result[i] = KindLocked;
                        }
                    }
                    else if (wedge[wedge[i]] == i)
                    {
                        // attribute seam; need to distinguish between Seam and Locked
                        uint w = wedge[i];
                        uint openiv = openinc[i], openov = openout[i];
                        uint openiw = openinc[w], openow = openout[w];

                        // seam should have one open half-edge for each vertex, and the edges need to "connect" - point to the same vertex post-remap
                        if (openiv != None && openiv != i && openov != None && openov != i &&
                            openiw != None && openiw != w && openow != None && openow != w &&
                            remap[openiv] == remap[openow] && remap[openov] == remap[openiw] && remap[openiv] != remap[openov])
                        {
                            result[i] = KindSeam;
                        }
                        else
                        {
                            // mismatched seam endpoints or disconnected seam; we don't have classification available
                            result[i] = KindLocked;
                        }
                    }
                    else
                    {
                        // more than one vertex maps to this one; we don't have classification available
                        result[i] = KindLocked;
                    }
                }
                else
                {
                    Debug.Assert(remap[i] < i);

                    result[i] = result[remap[i]];
                }
            }

            if ((options & Permissive) != 0)
                for (int i = 0; i < vertexCount; ++i)
                    if (result[i] == KindSeam || result[i] == KindLocked)
                    {
                        if (remap[i] != i)
                        {
                            // only process primary vertices; wedges will be updated to match the primary vertex
                            result[i] = result[remap[i]];
                            continue;
                        }

                        uint v = (uint)i;

                        // vertex_lock may protect any wedge, not just the primary vertex, so we switch to complex only if no wedges are protected
                        bool protect = false;
                        do
                        {
                            uint rv = sparseRemap != null ? sparseRemap[v] : v;
                            protect |= !vertexLock.IsEmpty && (vertexLock[(int)rv] & VertexProtect) != 0;
                            v = wedge[v];
                        } while (v != i);

                        // check if any adjoining edge doesn't have an opposite edge (indicating vertex is on the border)
                        bool border = false;
                        do
                        {
                            uint start = adjacency.offsets[v];
                            uint count = adjacency.offsets[v + 1] - adjacency.offsets[v];

                            for (uint j = 0; j < count; ++j)
                                border |= !HasEdge(adjacency, adjacency.data[start + j].next, v, remap, wedge);
                            v = wedge[v];
                        } while (v != i);

                        // border vertices with attribute discontinuities can only collapse along the border, so they need a separate tagging
                        result[i] = protect ? result[i] : (border ? KindFringe : KindComplex);
                    }

            if (!vertexLock.IsEmpty)
            {
                // vertex_lock may lock any wedge, not just the primary vertex, so we need to lock the primary vertex and relock any wedges
                for (int i = 0; i < vertexCount; ++i)
                {
                    uint ri = sparseRemap != null ? sparseRemap[i] : (uint)i;

                    if ((vertexLock[(int)ri] & VertexLock) != 0)
                        result[remap[i]] = KindLocked;
                }

                for (int i = 0; i < vertexCount; ++i)
                    if (result[remap[i]] == KindLocked)
                        result[i] = KindLocked;
            }

            if ((options & LockBorder) != 0)
                for (int i = 0; i < vertexCount; ++i)
                    if (result[i] == KindBorder || result[i] == KindFringe)
                        result[i] = KindLocked;
        }

        // ---- Positions and attributes ----

        internal struct Vector3
        {
            public float x, y, z;

            public Vector3(float x, float y, float z)
            {
                this.x = x;
                this.y = y;
                this.z = z;
            }
        }

        internal static float RescalePositions(Vector3[]? result, ReadOnlySpan<float> vertexPositionsData, int vertexCount, int vertexPositionsStride, uint[]? sparseRemap = null, float[]? outOffset = null)
        {
            float min0 = float.MaxValue, min1 = float.MaxValue, min2 = float.MaxValue;
            float max0 = -float.MaxValue, max1 = -float.MaxValue, max2 = -float.MaxValue;

            for (int i = 0; i < vertexCount; ++i)
            {
                int ri = (int)(sparseRemap != null ? sparseRemap[i] : (uint)i);
                int v = ri * vertexPositionsStride;

                float v0 = vertexPositionsData[v + 0], v1 = vertexPositionsData[v + 1], v2 = vertexPositionsData[v + 2];

                if (result != null)
                {
                    result[i].x = v0;
                    result[i].y = v1;
                    result[i].z = v2;
                }

                min0 = min0 > v0 ? v0 : min0;
                max0 = max0 < v0 ? v0 : max0;
                min1 = min1 > v1 ? v1 : min1;
                max1 = max1 < v1 ? v1 : max1;
                min2 = min2 > v2 ? v2 : min2;
                max2 = max2 < v2 ? v2 : max2;
            }

            float extent = 0f;

            extent = (max0 - min0) < extent ? extent : (max0 - min0);
            extent = (max1 - min1) < extent ? extent : (max1 - min1);
            extent = (max2 - min2) < extent ? extent : (max2 - min2);

            if (result != null)
            {
                float scale = extent == 0 ? 0f : 1f / extent;

                for (int i = 0; i < vertexCount; ++i)
                {
                    result[i].x = (result[i].x - min0) * scale;
                    result[i].y = (result[i].y - min1) * scale;
                    result[i].z = (result[i].z - min2) * scale;
                }
            }

            if (outOffset != null)
            {
                outOffset[0] = min0;
                outOffset[1] = min1;
                outOffset[2] = min2;
            }

            return extent;
        }

        static void RescaleAttributes(float[] result, ReadOnlySpan<float> vertexAttributesData, int vertexCount, int vertexAttributesStride, ReadOnlySpan<float> attributeWeights, int attributeCount, uint[] attributeRemap, uint[]? sparseRemap)
        {
            for (int i = 0; i < vertexCount; ++i)
            {
                int ri = (int)(sparseRemap != null ? sparseRemap[i] : (uint)i);

                for (int k = 0; k < attributeCount; ++k)
                {
                    int rk = (int)attributeRemap[k];
                    float a = vertexAttributesData[ri * vertexAttributesStride + rk];

                    result[i * attributeCount + k] = a * attributeWeights[rk];
                }
            }
        }

        static void FinalizeVertices(Span<float> vertexPositionsData, int vertexPositionsStride, Span<float> vertexAttributesData, int vertexAttributesStride, ReadOnlySpan<float> attributeWeights, int attributeCount, int vertexCount, Vector3[] vertexPositions, float[]? vertexAttributes, uint[]? sparseRemap, uint[] attributeRemap, float vertexScale, float[] vertexOffset, byte[] vertexKind, byte[] vertexUpdate, ReadOnlySpan<byte> vertexLock)
        {
            for (int i = 0; i < vertexCount; ++i)
            {
                if (vertexUpdate[i] == 0)
                    continue;

                int ri = (int)(sparseRemap != null ? sparseRemap[i] : (uint)i);

                // updating externally locked vertices is not allowed
                if (!vertexLock.IsEmpty && (vertexLock[ri] & VertexLock) != 0)
                    continue;

                // moving locked vertices may result in floating point drift
                if (vertexKind[i] != KindLocked)
                {
                    Vector3 p = vertexPositions[i];
                    int v = ri * vertexPositionsStride;

                    vertexPositionsData[v + 0] = p.x * vertexScale + vertexOffset[0];
                    vertexPositionsData[v + 1] = p.y * vertexScale + vertexOffset[1];
                    vertexPositionsData[v + 2] = p.z * vertexScale + vertexOffset[2];
                }

                if (attributeCount != 0)
                {
                    int sa = i * attributeCount;
                    int va = ri * vertexAttributesStride;

                    for (int k = 0; k < attributeCount; ++k)
                    {
                        int rk = (int)attributeRemap[k];

                        vertexAttributesData[va + rk] = vertexAttributes![sa + k] / attributeWeights[rk];
                    }
                }
            }
        }

        // ---- Quadrics ----

        internal struct Quadric
        {
            // a00*x^2 + a11*y^2 + a22*z^2 + 2*a10*xy + 2*a20*xz + 2*a21*yz + 2*b0*x + 2*b1*y + 2*b2*z + c
            public float a00, a11, a22;
            public float a10, a20, a21;
            public float b0, b1, b2, c;
            public float w;
        }

        internal struct QuadricGrad
        {
            // gx*x + gy*y + gz*z + gw
            public float gx, gy, gz, gw;
        }

        struct Reservoir
        {
            public float x, y, z;
            public float r, g, b;
            public float w;
        }

        [StructLayout(LayoutKind.Explicit)]
        struct Collapse
        {
            [FieldOffset(0)] public uint v0;
            [FieldOffset(4)] public uint v1;

            // the C++ union { bidi, error, errorui }
            [FieldOffset(8)] public uint bidi;
            [FieldOffset(8)] public float error;
            [FieldOffset(8)] public uint errorui;
        }

        static float Normalize(ref Vector3 v)
        {
            float length = MathF.Sqrt(v.x * v.x + v.y * v.y + v.z * v.z);

            if (length > 0)
            {
                v.x /= length;
                v.y /= length;
                v.z /= length;
            }

            return length;
        }

        static void QuadricAdd(ref Quadric Q, in Quadric R)
        {
            Q.a00 += R.a00;
            Q.a11 += R.a11;
            Q.a22 += R.a22;
            Q.a10 += R.a10;
            Q.a20 += R.a20;
            Q.a21 += R.a21;
            Q.b0 += R.b0;
            Q.b1 += R.b1;
            Q.b2 += R.b2;
            Q.c += R.c;
            Q.w += R.w;
        }

        static void QuadricAdd(ref QuadricGrad G, in QuadricGrad R)
        {
            G.gx += R.gx;
            G.gy += R.gy;
            G.gz += R.gz;
            G.gw += R.gw;
        }

        static void QuadricAdd(QuadricGrad[] G, int g, ReadOnlySpan<QuadricGrad> R, int attributeCount)
        {
            for (int k = 0; k < attributeCount; ++k)
            {
                G[g + k].gx += R[k].gx;
                G[g + k].gy += R[k].gy;
                G[g + k].gz += R[k].gz;
                G[g + k].gw += R[k].gw;
            }
        }

        static float QuadricEval(in Quadric Q, in Vector3 v)
        {
            float rx = (Q.b0 + Q.a10 * v.y) * 2f;
            float ry = (Q.b1 + Q.a21 * v.z) * 2f;
            float rz = (Q.b2 + Q.a20 * v.x) * 2f;

            rx += Q.a00 * v.x;
            ry += Q.a11 * v.y;
            rz += Q.a22 * v.z;

            return Q.c + rx * v.x + ry * v.y + rz * v.z;
        }

        static float QuadricError(in Quadric Q, in Vector3 v)
        {
            float r = QuadricEval(Q, v);
            float s = Q.w == 0f ? 0f : 1f / Q.w;

            return MathF.Abs(r) * s;
        }

        static float QuadricError(in Quadric Q, QuadricGrad[] G, int g, int attributeCount, in Vector3 v, float[] va, int a0, bool clamped)
        {
            float r = QuadricEval(Q, v);

            // see quadricFromAttributes for general derivation; here we need to add the parts of (eval(pos) - attr)^2 that depend on attr
            for (int k = 0; k < attributeCount; ++k)
            {
                float a = va[a0 + k];
                float gk = v.x * G[g + k].gx + v.y * G[g + k].gy + v.z * G[g + k].gz + G[g + k].gw;

                r += a * (a * Q.w - 2 * gk);
            }

            // note: unlike position error, we do not normalize by Q.w to retain edge scaling as described in quadricFromAttributes
            // we do support clamping, with the error limited to the cumulative weight (= area), which makes perceptual error map to position error more closely
            float e = MathF.Abs(r);
            return clamped ? (e < Q.w ? e : Q.w) : e;
        }

        static void QuadricFromPlane(out Quadric Q, float a, float b, float c, float d, float w)
        {
            float aw = a * w;
            float bw = b * w;
            float cw = c * w;
            float dw = d * w;

            Q.a00 = a * aw;
            Q.a11 = b * bw;
            Q.a22 = c * cw;
            Q.a10 = a * bw;
            Q.a20 = a * cw;
            Q.a21 = b * cw;
            Q.b0 = a * dw;
            Q.b1 = b * dw;
            Q.b2 = c * dw;
            Q.c = d * dw;
            Q.w = w;
        }

        static void QuadricFromPoint(out Quadric Q, float x, float y, float z, float w)
        {
            Q.a00 = Q.a11 = Q.a22 = w;
            Q.a10 = Q.a20 = Q.a21 = 0;
            Q.b0 = -x * w;
            Q.b1 = -y * w;
            Q.b2 = -z * w;
            Q.c = (x * x + y * y + z * z) * w;
            Q.w = w;
        }

        static void QuadricFromTriangle(out Quadric Q, in Vector3 p0, in Vector3 p1, in Vector3 p2, float weight)
        {
            var p10 = new Vector3(p1.x - p0.x, p1.y - p0.y, p1.z - p0.z);
            var p20 = new Vector3(p2.x - p0.x, p2.y - p0.y, p2.z - p0.z);

            // normal = cross(p1 - p0, p2 - p0)
            var normal = new Vector3(p10.y * p20.z - p10.z * p20.y, p10.z * p20.x - p10.x * p20.z, p10.x * p20.y - p10.y * p20.x);
            float area = Normalize(ref normal);

            float distance = normal.x * p0.x + normal.y * p0.y + normal.z * p0.z;

            // we use sqrtf(area) so that the error is scaled linearly; this tends to improve silhouettes
            QuadricFromPlane(out Q, normal.x, normal.y, normal.z, -distance, MathF.Sqrt(area) * weight);
        }

        static void QuadricFromTriangleEdge(out Quadric Q, in Vector3 p0, in Vector3 p1, in Vector3 p2, float weight)
        {
            var p10 = new Vector3(p1.x - p0.x, p1.y - p0.y, p1.z - p0.z);

            // edge length; keep squared length around for projection correction
            float lengthsq = p10.x * p10.x + p10.y * p10.y + p10.z * p10.z;
            float length = MathF.Sqrt(lengthsq);

            // p20p = length of projection of p2-p0 onto p1-p0; note that p10 is unnormalized so we need to correct it later
            var p20 = new Vector3(p2.x - p0.x, p2.y - p0.y, p2.z - p0.z);
            float p20p = p20.x * p10.x + p20.y * p10.y + p20.z * p10.z;

            // perp = perpendicular vector from p2 to line segment p1-p0
            // note: since p10 is unnormalized we need to correct the projection; we scale p20 instead to take advantage of normalize below
            var perp = new Vector3(p20.x * lengthsq - p10.x * p20p, p20.y * lengthsq - p10.y * p20p, p20.z * lengthsq - p10.z * p20p);
            Normalize(ref perp);

            float distance = perp.x * p0.x + perp.y * p0.y + perp.z * p0.z;

            // note: the weight is scaled linearly with edge length; this has to match the triangle weight
            QuadricFromPlane(out Q, perp.x, perp.y, perp.z, -distance, length * weight);
        }

        static void QuadricFromAttributes(out Quadric Q, Span<QuadricGrad> G, in Vector3 p0, in Vector3 p1, in Vector3 p2, float[] va, int va0, int va1, int va2, int attributeCount)
        {
            // for each attribute we want to encode the following function into the quadric:
            // (eval(pos) - attr)^2
            // where eval(pos) interpolates attribute across the triangle like so:
            // eval(pos) = pos.x * gx + pos.y * gy + pos.z * gz + gw
            // where gx/gy/gz/gw are gradients
            var p10 = new Vector3(p1.x - p0.x, p1.y - p0.y, p1.z - p0.z);
            var p20 = new Vector3(p2.x - p0.x, p2.y - p0.y, p2.z - p0.z);

            // normal = cross(p1 - p0, p2 - p0)
            var normal = new Vector3(p10.y * p20.z - p10.z * p20.y, p10.z * p20.x - p10.x * p20.z, p10.x * p20.y - p10.y * p20.x);
            float area = MathF.Sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z) * 0.5f;

            // quadric is weighted with the square of edge length (= area)
            // this equalizes the units with the positional error (which, after normalization, is a square of distance)
            // as a result, a change in weighted attribute of 1 along distance d is approximately equivalent to a change in position of d
            float w = area;

            // we compute gradients using barycentric coordinates; barycentric coordinates can be computed as follows:
            // v = (d11 * d20 - d01 * d21) / denom
            // w = (d00 * d21 - d01 * d20) / denom
            // u = 1 - v - w
            // here v0, v1 are triangle edge vectors, v2 is a vector from point to triangle corner, and dij = dot(vi, vj)
            // note: v2 and d20/d21 can not be evaluated here as v2 is effectively an unknown variable; we need these only as variables for derivation of gradients
            Vector3 v0 = p10;
            Vector3 v1 = p20;
            float d00 = v0.x * v0.x + v0.y * v0.y + v0.z * v0.z;
            float d01 = v0.x * v1.x + v0.y * v1.y + v0.z * v1.z;
            float d11 = v1.x * v1.x + v1.y * v1.y + v1.z * v1.z;
            float denom = d00 * d11 - d01 * d01;
            float denomr = denom == 0 ? 0f : 1f / denom;

            // precompute gradient factors
            // these are derived by directly computing derivative of eval(pos) = a0 * u + a1 * v + a2 * w and factoring out expressions that are shared between attributes
            float gx1 = (d11 * v0.x - d01 * v1.x) * denomr;
            float gx2 = (d00 * v1.x - d01 * v0.x) * denomr;
            float gy1 = (d11 * v0.y - d01 * v1.y) * denomr;
            float gy2 = (d00 * v1.y - d01 * v0.y) * denomr;
            float gz1 = (d11 * v0.z - d01 * v1.z) * denomr;
            float gz2 = (d00 * v1.z - d01 * v0.z) * denomr;

            Q = default;

            Q.w = w;

            for (int k = 0; k < attributeCount; ++k)
            {
                float a0 = va[va0 + k], a1 = va[va1 + k], a2 = va[va2 + k];

                // compute gradient of eval(pos) for x/y/z/w
                // the formulas below are obtained by directly computing derivative of eval(pos) = a0 * u + a1 * v + a2 * w
                float gx = gx1 * (a1 - a0) + gx2 * (a2 - a0);
                float gy = gy1 * (a1 - a0) + gy2 * (a2 - a0);
                float gz = gz1 * (a1 - a0) + gz2 * (a2 - a0);
                float gw = a0 - p0.x * gx - p0.y * gy - p0.z * gz;

                // quadric encodes (eval(pos)-attr)^2; this means that the resulting expansion needs to compute, for example, pos.x * pos.y * K
                // since quadrics already encode factors for pos.x * pos.y, we can accumulate almost everything in basic quadric fields
                // note: for simplicity we scale all factors by weight here instead of outside the loop
                Q.a00 += w * (gx * gx);
                Q.a11 += w * (gy * gy);
                Q.a22 += w * (gz * gz);

                Q.a10 += w * (gy * gx);
                Q.a20 += w * (gz * gx);
                Q.a21 += w * (gz * gy);

                Q.b0 += w * (gx * gw);
                Q.b1 += w * (gy * gw);
                Q.b2 += w * (gz * gw);

                Q.c += w * (gw * gw);

                // the only remaining sum components are ones that depend on attr; these will be added during error evaluation, see quadricError
                G[k].gx = w * gx;
                G[k].gy = w * gy;
                G[k].gz = w * gz;
                G[k].gw = w * gw;
            }
        }

        static void QuadricVolumeGradient(out QuadricGrad G, in Vector3 p0, in Vector3 p1, in Vector3 p2)
        {
            var p10 = new Vector3(p1.x - p0.x, p1.y - p0.y, p1.z - p0.z);
            var p20 = new Vector3(p2.x - p0.x, p2.y - p0.y, p2.z - p0.z);

            // normal = cross(p1 - p0, p2 - p0)
            var normal = new Vector3(p10.y * p20.z - p10.z * p20.y, p10.z * p20.x - p10.x * p20.z, p10.x * p20.y - p10.y * p20.x);
            float area = Normalize(ref normal) * 0.5f;

            G.gx = normal.x * area;
            G.gy = normal.y * area;
            G.gz = normal.z * area;
            G.gw = (-p0.x * normal.x - p0.y * normal.y - p0.z * normal.z) * area;
        }

        static bool QuadricSolve(out Vector3 p, in Quadric Q, in QuadricGrad GV)
        {
            // solve A*p = -b where A is the quadric matrix and b is the linear term
            float a00 = Q.a00, a11 = Q.a11, a22 = Q.a22;
            float a10 = Q.a10, a20 = Q.a20, a21 = Q.a21;
            float x0 = -Q.b0, x1 = -Q.b1, x2 = -Q.b2;

            float eps = 1e-6f * Q.w;

            // LDL decomposition: A = LDL^T
            float d0 = a00;
            float l10 = a10 / d0;
            float l20 = a20 / d0;

            float d1 = a11 - a10 * l10;
            float dl21 = a21 - a20 * l10;
            float l21 = dl21 / d1;

            float d2 = a22 - a20 * l20 - dl21 * l21;

            // solve L*y = x
            float y0 = x0;
            float y1 = x1 - l10 * y0;
            float y2 = x2 - l20 * y0 - l21 * y1;

            // solve D*z = y
            float z0 = y0 / d0;
            float z1 = y1 / d1;
            float z2 = y2 / d2;

            // augment system with linear constraint GV using Lagrange multiplier
            float a30 = GV.gx, a31 = GV.gy, a32 = GV.gz;
            float x3 = -GV.gw;

            float l30 = a30 / d0;
            float dl31 = a31 - a30 * l10;
            float l31 = dl31 / d1;
            float dl32 = a32 - a30 * l20 - dl31 * l21;
            float l32 = dl32 / d2;
            float d3 = 0f - a30 * l30 - dl31 * l31 - dl32 * l32;

            float y3 = x3 - l30 * y0 - l31 * y1 - l32 * y2;
            float z3 = MathF.Abs(d3) > eps ? y3 / d3 : 0f; // if d3 is zero, we can ignore the constraint

            // substitute L^T*p = z
            float lambda = z3;
            float pz = z2 - l32 * lambda;
            float py = z1 - l21 * pz - l31 * lambda;
            float px = z0 - l10 * py - l20 * pz - l30 * lambda;

            p.x = px;
            p.y = py;
            p.z = pz;

            return MathF.Abs(d0) > eps && MathF.Abs(d1) > eps && MathF.Abs(d2) > eps;
        }

        static void QuadricReduceAttributes(ref Quadric Q, in Quadric A, QuadricGrad[] G, int g, int attributeCount)
        {
            // update vertex quadric with attribute quadric; multiply by vertex weight to minimize normalized error
            Q.a00 += A.a00 * Q.w;
            Q.a11 += A.a11 * Q.w;
            Q.a22 += A.a22 * Q.w;
            Q.a10 += A.a10 * Q.w;
            Q.a20 += A.a20 * Q.w;
            Q.a21 += A.a21 * Q.w;
            Q.b0 += A.b0 * Q.w;
            Q.b1 += A.b1 * Q.w;
            Q.b2 += A.b2 * Q.w;

            float iaw = A.w == 0 ? 0f : Q.w / A.w;

            // update linear system based on attribute gradients (BB^T/a)
            for (int k = 0; k < attributeCount; ++k)
            {
                QuadricGrad gk = G[g + k];

                Q.a00 -= (gk.gx * gk.gx) * iaw;
                Q.a11 -= (gk.gy * gk.gy) * iaw;
                Q.a22 -= (gk.gz * gk.gz) * iaw;
                Q.a10 -= (gk.gx * gk.gy) * iaw;
                Q.a20 -= (gk.gx * gk.gz) * iaw;
                Q.a21 -= (gk.gy * gk.gz) * iaw;

                Q.b0 -= (gk.gx * gk.gw) * iaw;
                Q.b1 -= (gk.gy * gk.gw) * iaw;
                Q.b2 -= (gk.gz * gk.gw) * iaw;
            }
        }

        static void FillFaceQuadrics(Quadric[] vertexQuadrics, QuadricGrad[]? volumeGradients, ReadOnlySpan<uint> indices, int indexCount, Vector3[] vertexPositions, uint[] remap)
        {
            for (int i = 0; i < indexCount; i += 3)
            {
                uint i0 = indices[i + 0];
                uint i1 = indices[i + 1];
                uint i2 = indices[i + 2];

                QuadricFromTriangle(out Quadric Q, vertexPositions[i0], vertexPositions[i1], vertexPositions[i2], 1f);

                QuadricAdd(ref vertexQuadrics[remap[i0]], Q);
                QuadricAdd(ref vertexQuadrics[remap[i1]], Q);
                QuadricAdd(ref vertexQuadrics[remap[i2]], Q);

                if (volumeGradients != null)
                {
                    QuadricVolumeGradient(out QuadricGrad GV, vertexPositions[i0], vertexPositions[i1], vertexPositions[i2]);

                    QuadricAdd(ref volumeGradients[remap[i0]], GV);
                    QuadricAdd(ref volumeGradients[remap[i1]], GV);
                    QuadricAdd(ref volumeGradients[remap[i2]], GV);
                }
            }
        }

        static void FillVertexQuadrics(Quadric[] vertexQuadrics, Vector3[] vertexPositions, int vertexCount, uint[] remap, ReadOnlySpan<byte> vertexLock, uint[]? sparseRemap, uint options)
        {
            // by default, we use a very small weight to improve triangulation and numerical stability without affecting the shape or error
            float factor = (options & RegularizeLight) != 0 ? 1e-2f : ((options & Regularize) != 0 ? 1e-1f : 1e-7f);

            for (int i = 0; i < vertexCount; ++i)
            {
                if (remap[i] != i)
                    continue;

                // increase regularization weight for vertices marked as priority; for now we only examine the primary vertex
                uint ri = sparseRemap != null ? sparseRemap[i] : (uint)i;
                bool priority = !vertexLock.IsEmpty && (vertexLock[(int)ri] & VertexPriority) != 0;

                Vector3 p = vertexPositions[i];
                float w = vertexQuadrics[i].w * (priority ? 1.0f : factor);

                QuadricFromPoint(out Quadric Q, p.x, p.y, p.z, w);

                QuadricAdd(ref vertexQuadrics[i], Q);
            }
        }

        static readonly int[] Next4 = { 1, 2, 0, 1 };

        static void FillEdgeQuadrics(Quadric[] vertexQuadrics, ReadOnlySpan<uint> indices, int indexCount, Vector3[] vertexPositions, uint[] remap, byte[] vertexKind, uint[] loop, uint[] loopback)
        {
            for (int i = 0; i < indexCount; i += 3)
            {
                for (int e = 0; e < 3; ++e)
                {
                    uint i0 = indices[i + e];
                    uint i1 = indices[i + Next4[e]];

                    byte k0 = vertexKind[i0];
                    byte k1 = vertexKind[i1];

                    // early out: manifold vertices never lie on a border
                    if (k0 == KindManifold || k1 == KindManifold)
                        continue;

                    // one of the vertices must be border/seam/fringe; additional checks help validate the border
                    if (k0 != KindBorder && k0 != KindSeam && k0 != KindFringe && k1 != KindBorder && k1 != KindSeam && k1 != KindFringe)
                        continue;

                    // if i0/i1 are border/seam we check if they are on the same edge loop
                    // note that we need to add the error even for edges that connect e.g. border & locked
                    // if we don't do that, the adjacent border->border edge won't have correct errors for corners
                    if ((k0 == KindBorder || k0 == KindSeam) && loop[i0] != i1)
                        continue;

                    if ((k1 == KindBorder || k1 == KindSeam) && loopback[i1] != i0)
                        continue;

                    // fringe vertices don't have proper edge loops, so we need to add edge quadrics to fringe-fringe or fringe-locked edges
                    // note that border-fringe edges are still processed, guarded by the loop check above
                    if ((k0 == KindFringe || k1 == KindFringe) && (k0 == KindComplex || k1 == KindComplex))
                        continue;

                    uint i2 = indices[i + Next4[e + 1]];

                    // we try hard to maintain border edge geometry; seam edges can move more freely
                    // due to topological restrictions on collapses, seam quadrics slightly improve collapse structure but aren't critical
                    const float EdgeWeightSeam = 0.5f; // applied twice due to opposite edges
                    const float EdgeWeightBorder = 10f;

                    float edgeWeight = (k0 == KindSeam || k1 == KindSeam) ? EdgeWeightSeam : EdgeWeightBorder;

                    QuadricFromTriangleEdge(out Quadric Q, vertexPositions[i0], vertexPositions[i1], vertexPositions[i2], edgeWeight);

                    QuadricFromTriangle(out Quadric QT, vertexPositions[i0], vertexPositions[i1], vertexPositions[i2], edgeWeight);

                    // mix edge quadric with triangle quadric to stabilize collapses in both directions; both quadrics inherit edge weight so that their error is added
                    QT.w = 0;
                    QuadricAdd(ref Q, QT);

                    QuadricAdd(ref vertexQuadrics[remap[i0]], Q);
                    QuadricAdd(ref vertexQuadrics[remap[i1]], Q);
                }
            }
        }

        static uint OppositeVertex(EdgeAdjacency adjacency, uint a, uint b, uint[] remap, uint[] wedge)
        {
            uint v = a;
            uint r = None;

            do
            {
                uint count = adjacency.offsets[v + 1] - adjacency.offsets[v];
                uint start = adjacency.offsets[v];

                for (uint i = 0; i < count; ++i)
                    if (remap[adjacency.data[start + i].next] == remap[b])
                        r = (r == None) ? adjacency.data[start + i].prev : a;

                v = wedge[v];
            } while (v != a);

            // we only return the opposite vertex if it's unique
            return r == a ? None : r;
        }

        static void FillFoldQuadrics(Quadric[] vertexQuadrics, EdgeAdjacency adjacency, Vector3[] vertexPositions, int vertexCount, uint[] remap, uint[] wedge)
        {
            for (int i0 = 0; i0 < vertexCount; ++i0)
                for (uint i = adjacency.offsets[i0]; i < adjacency.offsets[i0 + 1]; ++i)
                {
                    uint i1 = adjacency.data[i].next;
                    uint i2 = adjacency.data[i].prev;

                    // since we only process paired edges each edge should occur twice; skip redundant edges
                    if (remap[i1] > remap[i0])
                        continue;

                    uint i3 = OppositeVertex(adjacency, i1, (uint)i0, remap, wedge);

                    if (i3 == None)
                        continue;

                    var p10 = new Vector3(vertexPositions[i1].x - vertexPositions[i0].x, vertexPositions[i1].y - vertexPositions[i0].y, vertexPositions[i1].z - vertexPositions[i0].z);
                    var p20 = new Vector3(vertexPositions[i2].x - vertexPositions[i0].x, vertexPositions[i2].y - vertexPositions[i0].y, vertexPositions[i2].z - vertexPositions[i0].z);
                    var p30 = new Vector3(vertexPositions[i3].x - vertexPositions[i0].x, vertexPositions[i3].y - vertexPositions[i0].y, vertexPositions[i3].z - vertexPositions[i0].z);

                    var normal = new Vector3(p10.y * p20.z - p10.z * p20.y, p10.z * p20.x - p10.x * p20.z, p10.x * p20.y - p10.y * p20.x);
                    var opposite = new Vector3(p30.y * p10.z - p30.z * p10.y, p30.z * p10.x - p30.x * p10.z, p30.x * p10.y - p30.y * p10.x);
                    float nl = MathF.Sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);
                    float ol = MathF.Sqrt(opposite.x * opposite.x + opposite.y * opposite.y + opposite.z * opposite.z);

                    // identify folds by checking dihedral angle against a somewhat arbitrary ~30 degree cutoff
                    if (normal.x * opposite.x + normal.y * opposite.y + normal.z * opposite.z >= -0.85f * nl * ol)
                        continue;

                    // use both triangles for symmetry since we won't visit this edge again
                    QuadricFromTriangleEdge(out Quadric Q, vertexPositions[i0], vertexPositions[i1], vertexPositions[i2], 1f);
                    QuadricFromTriangleEdge(out Quadric QO, vertexPositions[i0], vertexPositions[i1], vertexPositions[i3], 1f);
                    QuadricAdd(ref Q, QO);

                    QuadricAdd(ref vertexQuadrics[remap[i0]], Q);
                    QuadricAdd(ref vertexQuadrics[remap[i1]], Q);
                }
        }

        static void FillAttributeQuadrics(Quadric[] attributeQuadrics, QuadricGrad[] attributeGradients, ReadOnlySpan<uint> indices, int indexCount, Vector3[] vertexPositions, float[] vertexAttributes, int attributeCount)
        {
            Span<QuadricGrad> G = stackalloc QuadricGrad[MaxAttributes];

            for (int i = 0; i < indexCount; i += 3)
            {
                uint i0 = indices[i + 0];
                uint i1 = indices[i + 1];
                uint i2 = indices[i + 2];

                QuadricFromAttributes(out Quadric QA, G, vertexPositions[i0], vertexPositions[i1], vertexPositions[i2], vertexAttributes, (int)i0 * attributeCount, (int)i1 * attributeCount, (int)i2 * attributeCount, attributeCount);

                QuadricAdd(ref attributeQuadrics[i0], QA);
                QuadricAdd(ref attributeQuadrics[i1], QA);
                QuadricAdd(ref attributeQuadrics[i2], QA);

                QuadricAdd(attributeGradients, (int)i0 * attributeCount, G, attributeCount);
                QuadricAdd(attributeGradients, (int)i1 * attributeCount, G, attributeCount);
                QuadricAdd(attributeGradients, (int)i2 * attributeCount, G, attributeCount);
            }
        }

        // ---- Collapses ----

        // does triangle ABC flip when C is replaced with D?
        static bool HasTriangleFlip(in Vector3 a, in Vector3 b, in Vector3 c, in Vector3 d)
        {
            var eb = new Vector3(b.x - a.x, b.y - a.y, b.z - a.z);
            var ec = new Vector3(c.x - a.x, c.y - a.y, c.z - a.z);
            var ed = new Vector3(d.x - a.x, d.y - a.y, d.z - a.z);

            var nbc = new Vector3(eb.y * ec.z - eb.z * ec.y, eb.z * ec.x - eb.x * ec.z, eb.x * ec.y - eb.y * ec.x);
            var nbd = new Vector3(eb.y * ed.z - eb.z * ed.y, eb.z * ed.x - eb.x * ed.z, eb.x * ed.y - eb.y * ed.x);

            float ndp = nbc.x * nbd.x + nbc.y * nbd.y + nbc.z * nbd.z;
            float abc = nbc.x * nbc.x + nbc.y * nbc.y + nbc.z * nbc.z;
            float abd = nbd.x * nbd.x + nbd.y * nbd.y + nbd.z * nbd.z;

            // scale is cos(angle); somewhat arbitrarily set to ~75 degrees
            // note that the "pure" check is ndp <= 0 (90 degree cutoff) but that allows flipping through a series of close-to-90 collapses
            return ndp <= 0.25f * MathF.Sqrt(abc * abd);
        }

        static bool HasTriangleFlips(EdgeAdjacency adjacency, Vector3[] vertexPositions, uint[] collapseRemap, uint i0, uint i1)
        {
            Debug.Assert(collapseRemap[i0] == i0);
            Debug.Assert(collapseRemap[i1] == i1);

            Vector3 v0 = vertexPositions[i0];
            Vector3 v1 = vertexPositions[i1];

            uint start = adjacency.offsets[i0];
            uint count = adjacency.offsets[i0 + 1] - adjacency.offsets[i0];

            for (uint i = 0; i < count; ++i)
            {
                uint a = collapseRemap[adjacency.data[start + i].next];
                uint b = collapseRemap[adjacency.data[start + i].prev];

                // skip triangles that will get collapsed by i0->i1 collapse or already got collapsed previously
                if (a == i1 || b == i1 || a == b)
                    continue;

                // early-out when at least one triangle flips due to a collapse
                if (HasTriangleFlip(vertexPositions[a], vertexPositions[b], v0, v1))
                    return true;
            }

            return false;
        }

        static bool HasTriangleFlips(EdgeAdjacency adjacency, Vector3[] vertexPositions, uint i0, in Vector3 v1)
        {
            Vector3 v0 = vertexPositions[i0];

            uint start = adjacency.offsets[i0];
            uint count = adjacency.offsets[i0 + 1] - adjacency.offsets[i0];

            for (uint i = 0; i < count; ++i)
            {
                uint a = adjacency.data[start + i].next, b = adjacency.data[start + i].prev;

                if (HasTriangleFlip(vertexPositions[a], vertexPositions[b], v0, v1))
                    return true;
            }

            return false;
        }

        static float GetNeighborhoodRadius(EdgeAdjacency adjacency, Vector3[] vertexPositions, uint i0)
        {
            Vector3 v0 = vertexPositions[i0];

            uint start = adjacency.offsets[i0];
            uint count = adjacency.offsets[i0 + 1] - adjacency.offsets[i0];

            float result = 0f;

            for (uint i = 0; i < count; ++i)
            {
                uint a = adjacency.data[start + i].next, b = adjacency.data[start + i].prev;

                Vector3 va = vertexPositions[a];
                Vector3 vb = vertexPositions[b];

                float da = (va.x - v0.x) * (va.x - v0.x) + (va.y - v0.y) * (va.y - v0.y) + (va.z - v0.z) * (va.z - v0.z);
                float db = (vb.x - v0.x) * (vb.x - v0.x) + (vb.y - v0.y) * (vb.y - v0.y) + (vb.z - v0.z) * (vb.z - v0.z);

                result = result < da ? da : result;
                result = result < db ? db : result;
            }

            return MathF.Sqrt(result);
        }

        static uint GetComplexTarget(uint v, uint target, uint[] remap, uint[] loop, uint[] loopback)
        {
            uint r = remap[target];

            // use loop metadata to guide complex collapses towards the correct wedge
            // this works for edges on attribute discontinuities because loop/loopback track the single half-edge without a pair, similar to seams
            if (loop[v] != None && remap[loop[v]] == r)
                return loop[v];
            else if (loopback[v] != None && remap[loopback[v]] == r)
                return loopback[v];
            else
                return target;
        }

        static int BoundEdgeCollapses(EdgeAdjacency adjacency, int vertexCount, int indexCount, byte[] vertexKind)
        {
            long dualCount = 0;

            for (int i = 0; i < vertexCount; ++i)
            {
                byte k = vertexKind[i];
                uint e = adjacency.offsets[i + 1] - adjacency.offsets[i];

                dualCount += (k == KindManifold || k == KindSeam) ? e : 0;
            }

            Debug.Assert(dualCount <= indexCount);

            // pad capacity by 3 so that we can check for overflow once per triangle instead of once per edge
            return (int)((indexCount - dualCount / 2) + 3);
        }

        static readonly int[] Next3 = { 1, 2, 0 };

        static int PickEdgeCollapses(Collapse[] collapses, int collapseCapacity, ReadOnlySpan<uint> indices, int indexCount, uint[] remap, byte[] vertexKind, uint[] loop, uint[] loopback)
        {
            int collapseCount = 0;

            for (int i = 0; i < indexCount; i += 3)
            {
                // this should never happen as boundEdgeCollapses should give an upper bound for the collapse count, but in an unlikely event it does we can just drop extra collapses
                if (collapseCount + 3 > collapseCapacity)
                    break;

                for (int e = 0; e < 3; ++e)
                {
                    uint i0 = indices[i + e];
                    uint i1 = indices[i + Next3[e]];

                    // this can happen either when input has a zero-length edge, or when we perform collapses for complex
                    // topology w/seams and collapse a manifold vertex that connects to both wedges onto one of them
                    // we leave edges like this alone since they may be important for preserving mesh integrity
                    if (remap[i0] == remap[i1])
                        continue;

                    byte k0 = vertexKind[i0];
                    byte k1 = vertexKind[i1];

                    // the edge has to be collapsible in at least one direction
                    if ((CanCollapse[k0 * KindCount + k1] | CanCollapse[k1 * KindCount + k0]) == 0)
                        continue;

                    // manifold and seam edges should occur twice (i0->i1 and i1->i0) - skip redundant edges
                    if (HasOpposite[k0 * KindCount + k1] != 0 && remap[i1] > remap[i0])
                        continue;

                    // two vertices are on a border or a seam, but there's no direct edge between them
                    // this indicates that they belong to two different edge loops and we should not collapse this edge
                    // loop[] and loopback[] track half edges so we only need to check one of them
                    if ((k0 == KindBorder || k0 == KindSeam) && k1 != KindManifold && loop[i0] != i1)
                        continue;
                    if ((k1 == KindBorder || k1 == KindSeam) && k0 != KindManifold && loopback[i1] != i0)
                        continue;

                    // edge can be collapsed in either direction - we will pick the one with minimum error
                    // note: we evaluate error later during collapse ranking, here we just tag the edge as bidirectional
                    if ((CanCollapse[k0 * KindCount + k1] & CanCollapse[k1 * KindCount + k0]) != 0)
                    {
                        collapses[collapseCount++] = new Collapse { v0 = i0, v1 = i1, bidi = 1 };
                    }
                    else
                    {
                        // edge can only be collapsed in one direction
                        uint e0 = CanCollapse[k0 * KindCount + k1] != 0 ? i0 : i1;
                        uint e1 = CanCollapse[k0 * KindCount + k1] != 0 ? i1 : i0;

                        collapses[collapseCount++] = new Collapse { v0 = e0, v1 = e1, bidi = 0 };
                    }
                }
            }

            return collapseCount;
        }

        static void RankEdgeCollapses(Collapse[] collapses, int collapseCount, Vector3[] vertexPositions, float[]? vertexAttributes, Quadric[] vertexQuadrics, Quadric[]? attributeQuadrics, QuadricGrad[]? attributeGradients, int attributeCount, uint[] remap, uint[] wedge, byte[] vertexKind, uint[] loop, uint[] loopback, bool clamped)
        {
            for (int i = 0; i < collapseCount; ++i)
            {
                ref Collapse c = ref collapses[i];

                uint i0 = c.v0;
                uint i1 = c.v1;
                bool bidi = c.bidi != 0;

                float ei = QuadricError(vertexQuadrics[remap[i0]], vertexPositions[i1]);
                float ej = bidi ? QuadricError(vertexQuadrics[remap[i1]], vertexPositions[i0]) : float.MaxValue;

                if (attributeCount != 0)
                {
                    Quadric[] aq = attributeQuadrics!;
                    QuadricGrad[] ag = attributeGradients!;
                    float[] va = vertexAttributes!;
                    int n = attributeCount;

                    ei += QuadricError(aq[i0], ag, (int)i0 * n, n, vertexPositions[i1], va, (int)i1 * n, clamped);
                    ej += bidi ? QuadricError(aq[i1], ag, (int)i1 * n, n, vertexPositions[i0], va, (int)i0 * n, clamped) : 0;

                    // seam edges need to aggregate attribute errors between primary and secondary edges, as attribute quadrics are separate
                    if (vertexKind[i0] == KindSeam)
                    {
                        // for seam collapses we need to find the seam pair; this is a bit tricky since we need to rely on edge loops as target vertex may be locked (and thus have more than two wedges)
                        uint s0 = wedge[i0];
                        uint s1 = loop[i0] == i1 ? loopback[s0] : loop[s0];

                        Debug.Assert(wedge[s0] == i0); // s0 may be equal to i0 for half-seams
                        Debug.Assert(s1 != None && remap[s1] == remap[i1]);

                        // note: this should never happen due to the assertion above, but when disabled if we ever hit this case we'll get a memory safety issue; for now play it safe
                        s1 = (s1 != None) ? s1 : wedge[i1];

                        ei += QuadricError(aq[s0], ag, (int)s0 * n, n, vertexPositions[s1], va, (int)s1 * n, clamped);
                        ej += bidi ? QuadricError(aq[s1], ag, (int)s1 * n, n, vertexPositions[s0], va, (int)s0 * n, clamped) : 0;
                    }
                    else
                    {
                        // complex edges can have multiple wedges, so we need to aggregate errors for all wedges based on the selected target
                        if (vertexKind[i0] == KindComplex || vertexKind[i0] == KindFringe)
                            for (uint v = wedge[i0]; v != i0; v = wedge[v])
                            {
                                uint t = GetComplexTarget(v, i1, remap, loop, loopback);

                                ei += QuadricError(aq[v], ag, (int)v * n, n, vertexPositions[t], va, (int)t * n, clamped);
                            }

                        if ((vertexKind[i1] == KindComplex || vertexKind[i1] == KindFringe) && bidi)
                            for (uint v = wedge[i1]; v != i1; v = wedge[v])
                            {
                                uint t = GetComplexTarget(v, i0, remap, loop, loopback);

                                ej += QuadricError(aq[v], ag, (int)v * n, n, vertexPositions[t], va, (int)t * n, clamped);
                            }
                    }
                }

                // pick edge direction with minimal error (branchless)
                bool rev = bidi & (ej < ei);

                c.v0 = rev ? i1 : i0;
                c.v1 = rev ? i0 : i1;
                c.error = ej < ei ? ej : ei;
            }
        }

        static void SortEdgeCollapses(uint[] sortOrder, Collapse[] collapses, int collapseCount)
        {
            // we use counting sort to order collapses by error; since the exact sort order is not as critical,
            // only top 12 bits of exponent+mantissa (8 bits of exponent and 4 bits of mantissa) are used.
            // to avoid excessive stack usage, we clamp the exponent range as collapses with errors much higher than 1 are not useful.
            const int SortBits = 12;
            const uint SortBins = 2048 + 512; // exponent range [-127, 32)

            // fill histogram for counting sort
            Span<uint> histogram = stackalloc uint[(int)SortBins];
            histogram.Clear();

            for (int i = 0; i < collapseCount; ++i)
            {
                // skip sign bit since error is non-negative
                uint error = collapses[i].errorui;
                uint key = (error << 1) >> (32 - SortBits);
                key = key < SortBins ? key : SortBins - 1;

                histogram[(int)key]++;
            }

            // compute offsets based on histogram data
            uint histogramSum = 0;

            for (int i = 0; i < SortBins; ++i)
            {
                uint count = histogram[i];
                histogram[i] = histogramSum;
                histogramSum += count;
            }

            Debug.Assert(histogramSum == collapseCount);

            // compute sort order based on offsets
            for (int i = 0; i < collapseCount; ++i)
            {
                // skip sign bit since error is non-negative
                uint error = collapses[i].errorui;
                uint key = (error << 1) >> (32 - SortBits);
                key = key < SortBins ? key : SortBins - 1;

                sortOrder[histogram[(int)key]++] = (uint)i;
            }
        }

        static int PerformEdgeCollapses(uint[] collapseRemap, byte[] collapseLocked, Collapse[] collapses, int collapseCount, uint[] collapseOrder, uint[] remap, uint[] wedge, byte[] vertexKind, uint[] loop, uint[] loopback, Vector3[] vertexPositions, EdgeAdjacency adjacency, int triangleCollapseGoal, float errorLimit, ref float resultError)
        {
            int edgeCollapses = 0;
            int triangleCollapses = 0;

            // most collapses remove 2 triangles; use this to establish a bound on the pass in terms of error limit
            // note that edge_collapse_goal is an estimate; triangle_collapse_goal will be used to actually limit collapses
            int edgeCollapseGoal = triangleCollapseGoal / 2;

            for (int i = 0; i < collapseCount; ++i)
            {
                Collapse c = collapses[collapseOrder[i]];

                if (c.error > errorLimit)
                    break;

                if (triangleCollapses >= triangleCollapseGoal)
                    break;

                // we limit the error in each pass based on the error of optimal last collapse; since many collapses will be locked
                // as they will share vertices with other successful collapses, we need to increase the acceptable error by some factor
                float errorGoal = edgeCollapseGoal < collapseCount ? 1.5f * collapses[collapseOrder[edgeCollapseGoal]].error : float.MaxValue;

                // on average, each collapse is expected to lock 6 other collapses; to avoid degenerate passes on meshes with odd
                // topology, we only abort if we got over 1/6 collapses accordingly.
                if (c.error > errorGoal && c.error > resultError && triangleCollapses > triangleCollapseGoal / 6)
                    break;

                uint i0 = c.v0;
                uint i1 = c.v1;

                uint r0 = remap[i0];
                uint r1 = remap[i1];

                byte kind = vertexKind[i0];

                // we don't collapse vertices that had source or target vertex involved in a collapse
                // it's important to not move the vertices twice since it complicates the tracking/remapping logic
                // it's important to not move other vertices towards a moved vertex to preserve error since we don't re-rank collapses mid-pass
                if ((collapseLocked[r0] | collapseLocked[r1]) != 0)
                    continue;

                if (HasTriangleFlips(adjacency, vertexPositions, collapseRemap, r0, r1))
                {
                    // adjust collapse goal since this collapse is invalid and shouldn't factor into error goal
                    edgeCollapseGoal++;
                    continue;
                }

                Debug.Assert(collapseRemap[r0] == r0);
                Debug.Assert(collapseRemap[r1] == r1);

                if (kind == KindComplex || kind == KindFringe)
                {
                    collapseRemap[i0] = i1;

                    // remap all vertices in the complex to the target vertex, using the same ranking that we used to evaluate the collapses
                    for (uint v = wedge[i0]; v != i0; v = wedge[v])
                        collapseRemap[v] = GetComplexTarget(v, i1, remap, loop, loopback);
                }
                else if (kind == KindSeam)
                {
                    // for seam collapses we need to move the seam pair together; this is a bit tricky since we need to rely on edge loops as target vertex may be locked (and thus have more than two wedges)
                    uint s0 = wedge[i0];
                    uint s1 = loop[i0] == i1 ? loopback[s0] : loop[s0];
                    Debug.Assert(wedge[s0] == i0); // s0 may be equal to i0 for half-seams
                    Debug.Assert(s1 != None && remap[s1] == r1);

                    // note: this should never happen due to the assertion above, but when disabled if we ever hit this case we'll get a memory safety issue; for now play it safe
                    s1 = (s1 != None) ? s1 : wedge[i1];

                    collapseRemap[i0] = i1;
                    collapseRemap[s0] = s1;
                }
                else
                {
                    Debug.Assert(wedge[i0] == i0);

                    collapseRemap[i0] = i1;
                }

                // note: we technically don't need to lock r1 if it's a locked vertex, as it can't move and its quadric won't be used
                // however, this results in slightly worse error on some meshes because the locked collapses get an unfair advantage wrt scheduling
                collapseLocked[r0] = 1;
                collapseLocked[r1] = 1;

                // border edges collapse 1 triangle, other edges collapse 2 or more
                // fringe edges often collapse 1 but may also collapse 2 because they don't respect loops, so we conservatively assume 2
                triangleCollapses += (kind == KindBorder) ? 1 : 2;
                edgeCollapses++;

                resultError = resultError < c.error ? c.error : resultError;
            }

            return edgeCollapses;
        }

        static void UpdateQuadrics(uint[] collapseRemap, int vertexCount, Quadric[] vertexQuadrics, QuadricGrad[]? volumeGradients, Quadric[]? attributeQuadrics, QuadricGrad[]? attributeGradients, int attributeCount, Vector3[] vertexPositions, uint[] remap, ref float vertexError)
        {
            for (int i = 0; i < vertexCount; ++i)
            {
                if (collapseRemap[i] == i)
                    continue;

                uint i0 = (uint)i;
                uint i1 = collapseRemap[i];

                uint r0 = remap[i0];
                uint r1 = remap[i1];

                // ensure we only update vertex_quadrics once: primary vertex must be moved if any wedge is moved
                if (i0 == r0)
                {
                    QuadricAdd(ref vertexQuadrics[r1], vertexQuadrics[r0]);

                    if (volumeGradients != null)
                        QuadricAdd(ref volumeGradients[r1], volumeGradients[r0]);
                }

                if (attributeCount != 0)
                {
                    QuadricAdd(ref attributeQuadrics![i1], attributeQuadrics[i0]);
                    QuadricAdd(attributeGradients!, (int)i1 * attributeCount, new ReadOnlySpan<QuadricGrad>(attributeGradients, (int)i0 * attributeCount, attributeCount), attributeCount);

                    if (i0 == r0)
                    {
                        // when attributes are used, distance error needs to be recomputed as collapses don't track it; it is safe to do this after the quadric adjustment
                        float derr = QuadricError(vertexQuadrics[r0], vertexPositions[r1]);
                        vertexError = vertexError < derr ? derr : vertexError;
                    }
                }
            }
        }

        static void SolvePositions(Vector3[] vertexPositions, int vertexCount, Quadric[] vertexQuadrics, QuadricGrad[]? volumeGradients, Quadric[]? attributeQuadrics, QuadricGrad[]? attributeGradients, int attributeCount, uint[] remap, uint[] wedge, EdgeAdjacency adjacency, byte[] vertexKind, byte[] vertexUpdate)
        {
            for (int i = 0; i < vertexCount; ++i)
            {
                if (vertexUpdate[i] == 0)
                    continue;

                // moving vertices on an attribute discontinuity may result in extrapolating UV outside of the chart bounds
                // moving vertices on a border requires a stronger edge quadric to preserve the border geometry
                if (vertexKind[i] != KindManifold && vertexKind[i] != KindComplex)
                    continue;

                if (remap[i] != i)
                {
                    vertexPositions[i] = vertexPositions[remap[i]];
                    continue;
                }

                Vector3 vp = vertexPositions[i];

                Quadric Q = vertexQuadrics[i];
                QuadricGrad GV = default;

                // add a point quadric for regularization to stabilize the solution
                QuadricFromPoint(out Quadric R, vp.x, vp.y, vp.z, Q.w * 1e-4f);
                QuadricAdd(ref Q, R);

                if (attributeCount != 0)
                {
                    // optimal point simultaneously minimizes attribute quadrics for all wedges
                    uint v = (uint)i;
                    do
                    {
                        QuadricReduceAttributes(ref Q, attributeQuadrics![v], attributeGradients!, (int)v * attributeCount, attributeCount);
                        v = wedge[v];
                    } while (v != i);

                    // minimizing attribute quadrics results in volume loss so we incorporate volume gradient as a constraint
                    if (volumeGradients != null)
                        GV = volumeGradients[i];
                }

                if (!QuadricSolve(out Vector3 p, Q, GV))
                    continue;

                // reject updates that move the vertex too far from its neighborhood
                // this detects and fixes most cases when the quadric is not well-defined
                float nr = GetNeighborhoodRadius(adjacency, vertexPositions, (uint)i);
                float dp = (p.x - vp.x) * (p.x - vp.x) + (p.y - vp.y) * (p.y - vp.y) + (p.z - vp.z) * (p.z - vp.z);

                if (dp > nr * nr)
                    continue;

                // reject updates that would flip a neighboring triangle, as we do for edge collapse
                if (HasTriangleFlips(adjacency, vertexPositions, (uint)i, p))
                    continue;

                // reject updates that increase positional error too much; allow some tolerance to improve attribute quality
                if (QuadricError(vertexQuadrics[i], p) > QuadricError(vertexQuadrics[i], vp) * 1.5f + 1e-6f)
                    continue;

                vertexPositions[i] = p;
            }
        }

        static void SolveAttributes(Vector3[] vertexPositions, float[] vertexAttributes, int vertexCount, Quadric[] attributeQuadrics, QuadricGrad[] attributeGradients, int attributeCount, uint[] remap, uint[] wedge, byte[] vertexKind, byte[] vertexUpdate)
        {
            for (int i = 0; i < vertexCount; ++i)
            {
                if (vertexUpdate[i] == 0)
                    continue;

                if (remap[i] != i)
                    continue;

                for (int k = 0; k < attributeCount; ++k)
                {
                    uint shared = None;

                    // for complex vertices, preserve attribute continuity and use highest weight wedge if values were shared
                    if (vertexKind[i] == KindComplex || vertexKind[i] == KindFringe)
                    {
                        shared = (uint)i;

                        for (uint w = wedge[i]; w != i; w = wedge[w])
                            if (vertexAttributes[w * attributeCount + k] != vertexAttributes[i * attributeCount + k])
                                shared = None;
                            else if (shared != None && attributeQuadrics[w].w > attributeQuadrics[shared].w)
                                shared = w;
                    }

                    // update attributes for all wedges
                    uint v = (uint)i;
                    do
                    {
                        uint r = (shared == None) ? v : shared;

                        Vector3 p = vertexPositions[i]; // same for all wedges
                        Quadric A = attributeQuadrics[r];
                        QuadricGrad G = attributeGradients[r * attributeCount + k];

                        float iw = A.w == 0 ? 0f : 1f / A.w;
                        float av = (G.gx * p.x + G.gy * p.y + G.gz * p.z + G.gw) * iw;

                        vertexAttributes[v * attributeCount + k] = av;
                        v = wedge[v];
                    } while (v != i);
                }
            }
        }

        static int RemapIndexBuffer(Span<uint> indices, int indexCount, uint[] collapseRemap, uint[] remap)
        {
            int write = 0;

            for (int i = 0; i < indexCount; i += 3)
            {
                uint v0 = collapseRemap[indices[i + 0]];
                uint v1 = collapseRemap[indices[i + 1]];
                uint v2 = collapseRemap[indices[i + 2]];

                // we never move the vertex twice during a single pass
                Debug.Assert(collapseRemap[v0] == v0);
                Debug.Assert(collapseRemap[v1] == v1);
                Debug.Assert(collapseRemap[v2] == v2);

                // collapse zero area triangles even if they are not topologically degenerate
                // this is required to cleanup manifold->seam collapses when a vertex is collapsed onto a seam pair
                // as well as complex collapses and some other cases where cross wedge collapses are performed
                uint r0 = remap[v0];
                uint r1 = remap[v1];
                uint r2 = remap[v2];

                if (r0 != r1 && r0 != r2 && r1 != r2)
                {
                    indices[write + 0] = v0;
                    indices[write + 1] = v1;
                    indices[write + 2] = v2;
                    write += 3;
                }
            }

            return write;
        }

        static void RemapEdgeLoops(uint[] loop, int vertexCount, uint[] collapseRemap)
        {
            for (int i = 0; i < vertexCount; ++i)
            {
                // note: this is a no-op for vertices that were remapped
                // ideally we would clear the loop entries for those for consistency, even though they aren't going to be used
                // however, the remapping process needs loop information for remapped vertices, so this would require a separate pass
                if (loop[i] != None)
                {
                    uint l = loop[i];
                    uint r = collapseRemap[l];

                    // i == r is a special case when the seam edge is collapsed in a direction opposite to where loop goes
                    if (i == r)
                        loop[i] = (loop[l] != None) ? collapseRemap[loop[l]] : None;
                    else
                        loop[i] = r;
                }
            }
        }

        // ---- Components (pruning) ----

        static uint Follow(uint[] parents, uint index)
        {
            while (index != parents[index])
            {
                uint parent = parents[index];
                parents[index] = parents[parent];
                index = parent;
            }

            return index;
        }

        static int BuildComponents(uint[] components, int vertexCount, ReadOnlySpan<uint> indices, int indexCount, uint[] remap)
        {
            for (int i = 0; i < vertexCount; ++i)
                components[i] = (uint)i;

            // compute a unique (but not sequential!) index for each component via union-find
            for (int i = 0; i < indexCount; i += 3)
            {
                for (int e = 0; e < 3; ++e)
                {
                    uint i0 = indices[i + e];
                    uint i1 = indices[i + Next4[e]];

                    uint r0 = remap[i0];
                    uint r1 = remap[i1];

                    r0 = Follow(components, r0);
                    r1 = Follow(components, r1);

                    // merge components with larger indices into components with smaller indices
                    // this guarantees that the root of the component is always the one with the smallest index
                    if (r0 != r1)
                        components[r0 < r1 ? r1 : r0] = r0 < r1 ? r0 : r1;
                }
            }

            // make sure each element points to the component root *before* we renumber the components
            for (int i = 0; i < vertexCount; ++i)
                if (remap[i] == i)
                    components[i] = Follow(components, (uint)i);

            uint nextComponent = 0;

            // renumber components using sequential indices
            // a sequential pass is sufficient because component root always has the smallest index
            // note: it is unsafe to use follow() in this pass because we're replacing component links with sequential indices inplace
            for (int i = 0; i < vertexCount; ++i)
            {
                if (remap[i] == i)
                {
                    uint root = components[i];
                    Debug.Assert(root <= i); // make sure we already computed the component for non-roots
                    components[i] = (root == i) ? nextComponent++ : components[root];
                }
                else
                {
                    Debug.Assert(remap[i] < i); // make sure we already computed the component
                    components[i] = components[remap[i]];
                }
            }

            return (int)nextComponent;
        }

        static void MeasureComponents(float[] componentErrors, int componentCount, uint[] components, Vector3[] vertexPositions, int vertexCount)
        {
            Array.Clear(componentErrors, 0, componentCount * 4);

            // compute approximate sphere center for each component as an average
            for (int i = 0; i < vertexCount; ++i)
            {
                uint c = components[i];
                Debug.Assert(components[i] < componentCount);

                Vector3 v = vertexPositions[i];

                componentErrors[c * 4 + 0] += v.x;
                componentErrors[c * 4 + 1] += v.y;
                componentErrors[c * 4 + 2] += v.z;
                componentErrors[c * 4 + 3] += 1; // weight
            }

            // complete the center computation, and reinitialize [3] as a radius
            for (int i = 0; i < componentCount; ++i)
            {
                float w = componentErrors[i * 4 + 3];
                float iw = w == 0f ? 0f : 1f / w;

                componentErrors[i * 4 + 0] *= iw;
                componentErrors[i * 4 + 1] *= iw;
                componentErrors[i * 4 + 2] *= iw;
                componentErrors[i * 4 + 3] = 0; // radius
            }

            // compute squared radius for each component
            for (int i = 0; i < vertexCount; ++i)
            {
                uint c = components[i];

                float dx = vertexPositions[i].x - componentErrors[c * 4 + 0];
                float dy = vertexPositions[i].y - componentErrors[c * 4 + 1];
                float dz = vertexPositions[i].z - componentErrors[c * 4 + 2];
                float r = dx * dx + dy * dy + dz * dz;

                componentErrors[c * 4 + 3] = componentErrors[c * 4 + 3] < r ? r : componentErrors[c * 4 + 3];
            }

            // we've used the output buffer as scratch space, so we need to move the results to proper indices
            // note: we keep the squared error to make it match quadric error metric
            for (int i = 0; i < componentCount; ++i)
                componentErrors[i] = componentErrors[i * 4 + 3];
        }

        static int PruneComponents(Span<uint> indices, int indexCount, uint[] components, float[] componentErrors, int componentCount, float errorCutoff, ref float nexterror)
        {
            int write = 0;
            float minError = float.MaxValue;

            for (int i = 0; i < indexCount; i += 3)
            {
                uint v0 = indices[i + 0], v1 = indices[i + 1], v2 = indices[i + 2];
                uint c = components[v0];
                Debug.Assert(c == components[v1] && c == components[v2]);

                if (componentErrors[c] > errorCutoff)
                {
                    minError = minError > componentErrors[c] ? componentErrors[c] : minError;

                    indices[write + 0] = v0;
                    indices[write + 1] = v1;
                    indices[write + 2] = v2;
                    write += 3;
                }
            }

            // update next error with the smallest error of the remaining components
            nexterror = minError;
            return write;
        }

        // ---- Sloppy and point simplification ----

        static void ComputeVertexIds(uint[] vertexIds, Vector3[] vertexPositions, ReadOnlySpan<byte> vertexLock, int vertexCount, int gridSize)
        {
            Debug.Assert(gridSize >= 1 && gridSize <= 1024);
            float cellScale = (float)(gridSize - 1);

            for (int i = 0; i < vertexCount; ++i)
            {
                Vector3 v = vertexPositions[i];

                int xi = (int)(v.x * cellScale + 0.5f);
                int yi = (int)(v.y * cellScale + 0.5f);
                int zi = (int)(v.z * cellScale + 0.5f);

                if (!vertexLock.IsEmpty && (vertexLock[i] & VertexLock) != 0)
                    vertexIds[i] = (1u << 30) | (uint)i;
                else
                    vertexIds[i] = (uint)((xi << 20) | (yi << 10) | zi);
            }
        }

        static int CountTriangles(uint[] vertexIds, ReadOnlySpan<uint> indices, int indexCount)
        {
            int result = 0;

            for (int i = 0; i < indexCount; i += 3)
            {
                uint id0 = vertexIds[indices[i + 0]];
                uint id1 = vertexIds[indices[i + 1]];
                uint id2 = vertexIds[indices[i + 2]];

                result += (id0 != id1) & (id0 != id2) & (id1 != id2) ? 1 : 0;
            }

            return result;
        }

        static int FillVertexCells(uint[] table, int tableSize, uint[] vertexCells, uint[] vertexIds, int vertexCount)
        {
            var hasher = new CellHasher { vertexIds = vertexIds };

            table.AsSpan(0, tableSize).Fill(None);

            uint result = 0;

            for (int i = 0; i < vertexCount; ++i)
            {
                int entry = HashLookup2(table, tableSize, ref hasher, (uint)i, None);

                if (table[entry] == None)
                {
                    table[entry] = (uint)i;
                    vertexCells[i] = result++;
                }
                else
                {
                    vertexCells[i] = vertexCells[table[entry]];
                }
            }

            return (int)result;
        }

        static int CountVertexCells(uint[] table, int tableSize, uint[] vertexIds, int vertexCount)
        {
            var hasher = new CellHasher { vertexIds = null };

            table.AsSpan(0, tableSize).Fill(None);

            int result = 0;

            for (int i = 0; i < vertexCount; ++i)
            {
                uint id = vertexIds[i];
                int entry = HashLookup2(table, tableSize, ref hasher, id, None);

                result += (table[entry] == None) ? 1 : 0;
                table[entry] = id;
            }

            return result;
        }

        static void FillCellQuadrics(Quadric[] cellQuadrics, ReadOnlySpan<uint> indices, int indexCount, Vector3[] vertexPositions, uint[] vertexCells)
        {
            for (int i = 0; i < indexCount; i += 3)
            {
                uint i0 = indices[i + 0];
                uint i1 = indices[i + 1];
                uint i2 = indices[i + 2];

                uint c0 = vertexCells[i0];
                uint c1 = vertexCells[i1];
                uint c2 = vertexCells[i2];

                bool singleCell = (c0 == c1) & (c0 == c2);

                QuadricFromTriangle(out Quadric Q, vertexPositions[i0], vertexPositions[i1], vertexPositions[i2], singleCell ? 3f : 1f);

                if (singleCell)
                {
                    QuadricAdd(ref cellQuadrics[c0], Q);
                }
                else
                {
                    QuadricAdd(ref cellQuadrics[c0], Q);
                    QuadricAdd(ref cellQuadrics[c1], Q);
                    QuadricAdd(ref cellQuadrics[c2], Q);
                }
            }
        }

        static void FillCellReservoirs(Reservoir[] cellReservoirs, int cellCount, Vector3[] vertexPositions, ReadOnlySpan<float> vertexColors, int vertexColorsStride, int vertexCount, uint[] vertexCells)
        {
            bool hasColors = !vertexColors.IsEmpty;

            for (int i = 0; i < vertexCount; ++i)
            {
                uint cell = vertexCells[i];
                Vector3 v = vertexPositions[i];
                ref Reservoir r = ref cellReservoirs[cell];

                float c0 = hasColors ? vertexColors[i * vertexColorsStride + 0] : 0f;
                float c1 = hasColors ? vertexColors[i * vertexColorsStride + 1] : 0f;
                float c2 = hasColors ? vertexColors[i * vertexColorsStride + 2] : 0f;

                r.x += v.x;
                r.y += v.y;
                r.z += v.z;
                r.r += c0;
                r.g += c1;
                r.b += c2;
                r.w += 1f;
            }

            for (int i = 0; i < cellCount; ++i)
            {
                ref Reservoir r = ref cellReservoirs[i];

                float iw = r.w == 0f ? 0f : 1f / r.w;

                r.x *= iw;
                r.y *= iw;
                r.z *= iw;
                r.r *= iw;
                r.g *= iw;
                r.b *= iw;
            }
        }

        static void FillCellRemap(uint[] cellRemap, float[] cellErrors, int cellCount, uint[] vertexCells, Quadric[] cellQuadrics, Vector3[] vertexPositions, int vertexCount)
        {
            cellRemap.AsSpan(0, cellCount).Fill(None);

            for (int i = 0; i < vertexCount; ++i)
            {
                uint cell = vertexCells[i];
                float error = QuadricError(cellQuadrics[cell], vertexPositions[i]);

                if (cellRemap[cell] == None || cellErrors[cell] > error)
                {
                    cellRemap[cell] = (uint)i;
                    cellErrors[cell] = error;
                }
            }
        }

        static void FillCellRemap(uint[] cellRemap, float[] cellErrors, int cellCount, uint[] vertexCells, Reservoir[] cellReservoirs, Vector3[] vertexPositions, ReadOnlySpan<float> vertexColors, int vertexColorsStride, float colorWeight, int vertexCount)
        {
            bool hasColors = !vertexColors.IsEmpty;

            cellRemap.AsSpan(0, cellCount).Fill(None);

            for (int i = 0; i < vertexCount; ++i)
            {
                uint cell = vertexCells[i];
                Vector3 v = vertexPositions[i];
                Reservoir r = cellReservoirs[cell];

                float c0 = hasColors ? vertexColors[i * vertexColorsStride + 0] : 0f;
                float c1 = hasColors ? vertexColors[i * vertexColorsStride + 1] : 0f;
                float c2 = hasColors ? vertexColors[i * vertexColorsStride + 2] : 0f;

                float posError = (v.x - r.x) * (v.x - r.x) + (v.y - r.y) * (v.y - r.y) + (v.z - r.z) * (v.z - r.z);
                float colError = (c0 - r.r) * (c0 - r.r) + (c1 - r.g) * (c1 - r.g) + (c2 - r.b) * (c2 - r.b);
                float error = posError + colorWeight * colError;

                if (cellRemap[cell] == None || cellErrors[cell] > error)
                {
                    cellRemap[cell] = (uint)i;
                    cellErrors[cell] = error;
                }
            }
        }

        // The TriangleHasher's lookup, over triangles already written to destination.
        static int TriangleLookup(uint[] table, int buckets, Span<uint> tri, uint key)
        {
            uint hashmod = (uint)buckets - 1;
            uint hash = (tri[(int)key * 3 + 0] * 73856093) ^ (tri[(int)key * 3 + 1] * 19349663) ^ (tri[(int)key * 3 + 2] * 83492791);
            uint bucket = hash & hashmod;

            for (uint probe = 0; probe <= hashmod; ++probe)
            {
                uint item = table[bucket];

                if (item == None)
                    return (int)bucket;

                if (tri[(int)item * 3 + 0] == tri[(int)key * 3 + 0] && tri[(int)item * 3 + 1] == tri[(int)key * 3 + 1] && tri[(int)item * 3 + 2] == tri[(int)key * 3 + 2])
                    return (int)bucket;

                // hash collision, quadratic probing
                bucket = (bucket + probe + 1) & hashmod;
            }

            throw new InvalidOperationException("Hash table is full"); // unreachable
        }

        static int FilterTriangles(Span<uint> destination, uint[] tritable, int tritableSize, ReadOnlySpan<uint> indices, int indexCount, uint[] vertexCells, uint[] cellRemap)
        {
            tritable.AsSpan(0, tritableSize).Fill(None);

            uint result = 0;

            for (int i = 0; i < indexCount; i += 3)
            {
                uint c0 = vertexCells[indices[i + 0]];
                uint c1 = vertexCells[indices[i + 1]];
                uint c2 = vertexCells[indices[i + 2]];

                if (c0 != c1 && c0 != c2 && c1 != c2)
                {
                    uint a = cellRemap[c0];
                    uint b = cellRemap[c1];
                    uint c = cellRemap[c2];

                    if (b < a && b < c)
                    {
                        uint t = a;
                        a = b;
                        b = c;
                        c = t;
                    }
                    else if (c < a && c < b)
                    {
                        uint t = c;
                        c = b;
                        b = a;
                        a = t;
                    }

                    destination[(int)result * 3 + 0] = a;
                    destination[(int)result * 3 + 1] = b;
                    destination[(int)result * 3 + 2] = c;

                    int entry = TriangleLookup(tritable, tritableSize, destination, result);

                    if (tritable[entry] == None)
                        tritable[entry] = result++;
                }
            }

            return (int)result * 3;
        }

        static float Interpolate(float y, float x0, float y0, float x1, float y1, float x2, float y2)
        {
            // three point interpolation from "revenge of interpolation search" paper
            float num = (y1 - y) * (x1 - x2) * (x1 - x0) * (y2 - y0);
            float den = (y2 - y) * (x1 - x2) * (y0 - y1) + (y0 - y) * (x1 - x0) * (y1 - y2);
            return x1 + (den == 0f ? 0f : num / den);
        }

        // ---- Entry points (meshopt_simplify*) ----

        // meshopt_simplifyEdge. destination already holds a copy of the indices (index_count of them).
        // vertexPositionsUpdate / vertexAttributesUpdate are where InternalSolve writes back (the inputs, for WithUpdate).
        internal static int SimplifyEdge(Span<uint> destination, int indexCount, ReadOnlySpan<float> vertexPositionsData, int vertexCount, int vertexPositionsStride, ReadOnlySpan<float> vertexAttributesData, int vertexAttributesStride, ReadOnlySpan<float> attributeWeights, int attributeCount, ReadOnlySpan<byte> vertexLock, int targetIndexCount, float targetError, uint options, out float outResultError, Span<float> vertexPositionsUpdate, Span<float> vertexAttributesUpdate)
        {
            Span<uint> result = destination;

            // build an index remap and update indices/vertex_count to minimize the subsequent work
            // note: as a consequence, errors will be computed relative to the subset extent
            uint[]? sparseRemap = null;
            if ((options & Sparse) != 0)
                sparseRemap = BuildSparseRemap(result, indexCount, vertexCount, out vertexCount);

            // build adjacency information
            EdgeAdjacency adjacency = PrepareEdgeAdjacency(indexCount, vertexCount);
            UpdateEdgeAdjacency(adjacency, result, indexCount, vertexCount, null);

            // build position remap that maps each vertex to the one with identical position
            // wedge table stores next vertex with identical position for each vertex
            var remap = new uint[vertexCount];
            var wedge = new uint[vertexCount];
            BuildPositionRemap(remap, wedge, vertexPositionsData, vertexCount, vertexPositionsStride, sparseRemap);

            // classify vertices; vertex kind determines collapse rules, see kCanCollapse
            var vertexKind = new byte[vertexCount];
            var loop = new uint[vertexCount];
            var loopback = new uint[vertexCount];
            ClassifyVertices(vertexKind, loop, loopback, vertexCount, adjacency, remap, wedge, vertexLock, sparseRemap, options);

            var vertexPositions = new Vector3[vertexCount];
            var vertexOffset = new float[3];
            float vertexScale = RescalePositions(vertexPositions, vertexPositionsData, vertexCount, vertexPositionsStride, sparseRemap, vertexOffset);

            float[]? vertexAttributes = null;
            var attributeRemap = new uint[MaxAttributes];

            if (attributeCount != 0)
            {
                // remap attributes to only include ones with weight > 0 to minimize memory/compute overhead for quadrics
                int attributesUsed = 0;
                for (int i = 0; i < attributeCount; ++i)
                    if (attributeWeights[i] > 0)
                        attributeRemap[attributesUsed++] = (uint)i;

                attributeCount = attributesUsed;
                vertexAttributes = new float[vertexCount * attributeCount];
                RescaleAttributes(vertexAttributes, vertexAttributesData, vertexCount, vertexAttributesStride, attributeWeights, attributeCount, attributeRemap, sparseRemap);
            }

            var vertexQuadrics = new Quadric[vertexCount];

            Quadric[]? attributeQuadrics = null;
            QuadricGrad[]? attributeGradients = null;
            QuadricGrad[]? volumeGradients = null;

            if (attributeCount != 0)
            {
                attributeQuadrics = new Quadric[vertexCount];
                attributeGradients = new QuadricGrad[vertexCount * attributeCount];

                if ((options & InternalSolve) != 0)
                    volumeGradients = new QuadricGrad[vertexCount];
            }

            FillFaceQuadrics(vertexQuadrics, volumeGradients, result, indexCount, vertexPositions, remap);
            FillVertexQuadrics(vertexQuadrics, vertexPositions, vertexCount, remap, vertexLock, sparseRemap, options);
            FillEdgeQuadrics(vertexQuadrics, result, indexCount, vertexPositions, remap, vertexKind, loop, loopback);

            if ((options & PreserveFolds) != 0)
                FillFoldQuadrics(vertexQuadrics, adjacency, vertexPositions, vertexCount, remap, wedge);

            if (attributeCount != 0)
                FillAttributeQuadrics(attributeQuadrics!, attributeGradients!, result, indexCount, vertexPositions, vertexAttributes!, attributeCount);

            uint[]? components = null;
            float[]? componentErrors = null;
            int componentCount = 0;
            float componentNexterror = 0;

            if ((options & Prune) != 0)
            {
                components = new uint[vertexCount];
                componentCount = BuildComponents(components, vertexCount, result, indexCount, remap);

                componentErrors = new float[componentCount * 4]; // overallocate for temporary use inside measureComponents
                MeasureComponents(componentErrors, componentCount, components, vertexPositions, vertexCount);

                componentNexterror = float.MaxValue;
                for (int i = 0; i < componentCount; ++i)
                    componentNexterror = componentNexterror > componentErrors[i] ? componentErrors[i] : componentNexterror;
            }

            int collapseCapacity = BoundEdgeCollapses(adjacency, vertexCount, indexCount, vertexKind);

            var edgeCollapses = new Collapse[collapseCapacity];
            var collapseOrder = new uint[collapseCapacity];
            var collapseRemap = new uint[vertexCount];
            var collapseLocked = new byte[vertexCount];

            int resultCount = indexCount;
            float resultError = 0;
            float vertexError = 0;

            // target_error input is linear; we need to adjust it to match quadricError units
            float errorScale = (options & ErrorAbsolute) != 0 ? vertexScale : 1f;
            float errorLimit = (targetError * targetError) / (errorScale * errorScale);

            while (resultCount > targetIndexCount)
            {
                // note: throughout the simplification process adjacency structure reflects welded topology for result-in-progress
                UpdateEdgeAdjacency(adjacency, result, resultCount, vertexCount, remap);

                int edgeCollapseCount = PickEdgeCollapses(edgeCollapses, collapseCapacity, result, resultCount, remap, vertexKind, loop, loopback);
                Debug.Assert(edgeCollapseCount <= collapseCapacity);

                // no edges can be collapsed any more due to topology restrictions
                if (edgeCollapseCount == 0)
                    break;

                RankEdgeCollapses(edgeCollapses, edgeCollapseCount, vertexPositions, vertexAttributes, vertexQuadrics, attributeQuadrics, attributeGradients, attributeCount, remap, wedge, vertexKind, loop, loopback, (options & ErrorClamped) != 0);

                SortEdgeCollapses(collapseOrder, edgeCollapses, edgeCollapseCount);

                int triangleCollapseGoal = (resultCount - targetIndexCount) / 3;

                for (int i = 0; i < vertexCount; ++i)
                    collapseRemap[i] = (uint)i;

                Array.Clear(collapseLocked, 0, vertexCount);

                int collapses = PerformEdgeCollapses(collapseRemap, collapseLocked, edgeCollapses, edgeCollapseCount, collapseOrder, remap, wedge, vertexKind, loop, loopback, vertexPositions, adjacency, triangleCollapseGoal, errorLimit, ref resultError);

                // no edges can be collapsed any more due to hitting the error limit or triangle collapse limit
                if (collapses == 0)
                    break;

                UpdateQuadrics(collapseRemap, vertexCount, vertexQuadrics, volumeGradients, attributeQuadrics, attributeGradients, attributeCount, vertexPositions, remap, ref vertexError);

                // updateQuadrics will update vertex error if we use attributes, but if we don't then result_error and vertex_error are equivalent
                vertexError = attributeCount == 0 ? resultError : vertexError;

                // note: we update loops following edge collapses, but after this we might still have stale loop data
                // this can happen when a triangle with a loop edge gets collapsed along a non-loop edge
                // that works since a loop that points to a vertex that is no longer connected is not affecting collapse logic
                RemapEdgeLoops(loop, vertexCount, collapseRemap);
                RemapEdgeLoops(loopback, vertexCount, collapseRemap);

                resultCount = RemapIndexBuffer(result, resultCount, collapseRemap, remap);

                if ((options & Prune) != 0 && resultCount > targetIndexCount && componentNexterror <= vertexError)
                    resultCount = PruneComponents(result, resultCount, components!, componentErrors!, componentCount, vertexError, ref componentNexterror);
            }

            // at this point, component_nexterror might be stale: component it references may have been removed through a series of edge collapses
            bool componentNextstale = true;

            // we're done with the regular simplification but we're still short of the target; try pruning more aggressively towards error_limit
            while ((options & Prune) != 0 && resultCount > targetIndexCount && componentNexterror <= errorLimit)
            {
                float componentCutoff = componentNexterror * 1.5f < errorLimit ? componentNexterror * 1.5f : errorLimit;

                // track maximum error in eligible components as we are increasing resulting error
                float componentMaxerror = 0;
                for (int i = 0; i < componentCount; ++i)
                    if (componentErrors![i] > componentMaxerror && componentErrors[i] <= componentCutoff)
                        componentMaxerror = componentErrors[i];

                int newCount = PruneComponents(result, resultCount, components!, componentErrors!, componentCount, componentCutoff, ref componentNexterror);
                if (newCount == resultCount && !componentNextstale)
                    break;

                componentNextstale = false; // pruneComponents guarantees next error is up to date
                resultCount = newCount;
                resultError = resultError < componentMaxerror ? componentMaxerror : resultError;
                vertexError = vertexError < componentMaxerror ? componentMaxerror : vertexError;
            }

            // if solve is requested, update input buffers destructively from internal data
            if ((options & InternalSolve) != 0)
            {
                byte[] vertexUpdate = collapseLocked; // reuse as scratch space
                Array.Clear(vertexUpdate, 0, vertexCount);

                // limit quadric solve to vertices that are still used in the result
                for (int i = 0; i < resultCount; ++i)
                {
                    uint v = result[i];

                    // mark the vertex for finalizeVertices and root vertex for solve*
                    vertexUpdate[remap[v]] = vertexUpdate[v] = 1;
                }

                // edge adjacency may be stale as we haven't updated it after last series of edge collapses
                UpdateEdgeAdjacency(adjacency, result, resultCount, vertexCount, remap);

                SolvePositions(vertexPositions, vertexCount, vertexQuadrics, volumeGradients, attributeQuadrics, attributeGradients, attributeCount, remap, wedge, adjacency, vertexKind, vertexUpdate);

                if (attributeCount != 0)
                    SolveAttributes(vertexPositions, vertexAttributes!, vertexCount, attributeQuadrics!, attributeGradients!, attributeCount, remap, wedge, vertexKind, vertexUpdate);

                FinalizeVertices(vertexPositionsUpdate, vertexPositionsStride, vertexAttributesUpdate, vertexAttributesStride, attributeWeights, attributeCount, vertexCount, vertexPositions, vertexAttributes, sparseRemap, attributeRemap, vertexScale, vertexOffset, vertexKind, vertexUpdate, vertexLock);
            }

            // if debug visualization data is requested, fill it instead of index data; for simplicity, this doesn't work with sparsity
            if ((options & InternalDebug) != 0 && sparseRemap == null)
            {
                Debug.Assert(KindCount <= 8 && vertexCount < (1 << 28)); // 3 bit kind, 1 bit loop

                for (int i = 0; i < resultCount; i += 3)
                {
                    uint a = result[i + 0], b = result[i + 1], c = result[i + 2];

                    result[i + 0] |= ((uint)vertexKind[a] << 28) | ((loop[a] == b || loopback[b] == a) ? 1u << 31 : 0);
                    result[i + 1] |= ((uint)vertexKind[b] << 28) | ((loop[b] == c || loopback[c] == b) ? 1u << 31 : 0);
                    result[i + 2] |= ((uint)vertexKind[c] << 28) | ((loop[c] == a || loopback[a] == c) ? 1u << 31 : 0);
                }
            }

            // convert resulting indices back into the dense space of the larger mesh
            if (sparseRemap != null)
                for (int i = 0; i < resultCount; ++i)
                    result[i] = sparseRemap[result[i]];

            // result_error is quadratic; we need to remap it back to linear
            outResultError = MathF.Sqrt(resultError) * errorScale;

            return resultCount;
        }

        // meshopt_simplifySloppy. destination may be the same memory as indices.
        internal static int SimplifySloppy(Span<uint> destination, ReadOnlySpan<uint> indices, int indexCount, ReadOnlySpan<float> vertexPositionsData, int vertexCount, int vertexPositionsStride, ReadOnlySpan<byte> vertexLock, int targetIndexCount, float targetError, out float outResultError)
        {
            // we expect to get ~2 triangles/vertex in the output
            int targetCellCount = targetIndexCount / 6;

            var vertexPositions = new Vector3[vertexCount];
            RescalePositions(vertexPositions, vertexPositionsData, vertexCount, vertexPositionsStride);

            // find the optimal grid size using guided binary search
            var vertexIds = new uint[vertexCount];

            const int InterpolationPasses = 5;

            // invariant: # of triangles in min_grid <= target_count
            int minGrid = (int)(1f / (targetError < 1e-3f ? 1e-3f : (targetError < 1f ? targetError : 1f)));
            int maxGrid = 1025;
            int minTriangles = 0;
            int maxTriangles = indexCount / 3;

            // when we're error-limited, we compute the triangle count for the min. size; this accelerates convergence and provides the correct answer when we can't use a larger grid
            if (minGrid > 1 || !vertexLock.IsEmpty)
            {
                ComputeVertexIds(vertexIds, vertexPositions, vertexLock, vertexCount, minGrid);
                minTriangles = CountTriangles(vertexIds, indices, indexCount);
            }

            // instead of starting in the middle, let's guess as to what the answer might be! triangle count usually grows as a square of grid size...
            int nextGridSize = (int)(MathF.Sqrt((float)targetCellCount) + 0.5f);

            for (int pass = 0; pass < 10 + InterpolationPasses; ++pass)
            {
                if (minTriangles >= targetIndexCount / 3 || maxGrid - minGrid <= 1)
                    break;

                // we clamp the prediction of the grid size to make sure that the search converges
                int gridSize = nextGridSize;
                gridSize = (gridSize <= minGrid) ? minGrid + 1 : (gridSize >= maxGrid ? maxGrid - 1 : gridSize);

                ComputeVertexIds(vertexIds, vertexPositions, vertexLock, vertexCount, gridSize);
                int triangles = CountTriangles(vertexIds, indices, indexCount);

                float tip = Interpolate((float)(targetIndexCount / 3), (float)minGrid, (float)minTriangles, (float)gridSize, (float)triangles, (float)maxGrid, (float)maxTriangles);

                if (triangles <= targetIndexCount / 3)
                {
                    minGrid = gridSize;
                    minTriangles = triangles;
                }
                else
                {
                    maxGrid = gridSize;
                    maxTriangles = triangles;
                }

                // we start by using interpolation search - it usually converges faster
                // however, interpolation search has a worst case of O(N) so we switch to binary search after a few iterations which converges in O(logN)
                nextGridSize = (pass < InterpolationPasses) ? (int)(tip + 0.5f) : (minGrid + maxGrid) / 2;
            }

            if (minTriangles == 0)
            {
                outResultError = 1f;
                return 0;
            }

            // build vertex->cell association by mapping all vertices with the same quantized position to the same cell
            int tableSize = HashBuckets2(vertexCount);
            var table = new uint[tableSize];

            var vertexCells = new uint[vertexCount];

            ComputeVertexIds(vertexIds, vertexPositions, vertexLock, vertexCount, minGrid);
            int cellCount = FillVertexCells(table, tableSize, vertexCells, vertexIds, vertexCount);

            // build a quadric for each target cell
            var cellQuadrics = new Quadric[cellCount];

            FillCellQuadrics(cellQuadrics, indices, indexCount, vertexPositions, vertexCells);

            // for each target cell, find the vertex with the minimal error
            var cellRemap = new uint[cellCount];
            var cellErrors = new float[cellCount];

            FillCellRemap(cellRemap, cellErrors, cellCount, vertexCells, cellQuadrics, vertexPositions, vertexCount);

            // compute error
            float resultError = 0f;

            for (int i = 0; i < cellCount; ++i)
                resultError = resultError < cellErrors[i] ? cellErrors[i] : resultError;

            // vertex collapses often result in duplicate triangles; we need a table to filter them out
            int tritableSize = HashBuckets2(minTriangles);
            var tritable = new uint[tritableSize];

            // note: this is the first and last write to destination, which allows aliasing destination with indices
            int write = FilterTriangles(destination, tritable, tritableSize, indices, indexCount, vertexCells, cellRemap);

            outResultError = MathF.Sqrt(resultError);

            return write;
        }

        // meshopt_simplifyPrune. destination already holds a copy of the indices.
        internal static int SimplifyPrune(Span<uint> destination, int indexCount, ReadOnlySpan<float> vertexPositionsData, int vertexCount, int vertexPositionsStride, float targetError)
        {
            Span<uint> result = destination;

            // build position remap that maps each vertex to the one with identical position
            var remap = new uint[vertexCount];
            BuildPositionRemap(remap, null, vertexPositionsData, vertexCount, vertexPositionsStride, null);

            var vertexPositions = new Vector3[vertexCount];
            RescalePositions(vertexPositions, vertexPositionsData, vertexCount, vertexPositionsStride, null);

            var components = new uint[vertexCount];
            int componentCount = BuildComponents(components, vertexCount, result, indexCount, remap);

            var componentErrors = new float[componentCount * 4]; // overallocate for temporary use inside measureComponents
            MeasureComponents(componentErrors, componentCount, components, vertexPositions, vertexCount);

            float componentNexterror = 0;
            int resultCount = PruneComponents(result, indexCount, components, componentErrors, componentCount, targetError * targetError, ref componentNexterror);

            return resultCount;
        }

        // meshopt_simplifyPoints.
        internal static int SimplifyPoints(Span<uint> destination, ReadOnlySpan<float> vertexPositionsData, int vertexCount, int vertexPositionsStride, ReadOnlySpan<float> vertexColors, int vertexColorsStride, float colorWeight, int targetVertexCount)
        {
            int targetCellCount = targetVertexCount;

            if (targetCellCount == 0)
                return 0;

            var vertexPositions = new Vector3[vertexCount];
            RescalePositions(vertexPositions, vertexPositionsData, vertexCount, vertexPositionsStride);

            // find the optimal grid size using guided binary search
            var vertexIds = new uint[vertexCount];

            int tableSize = HashBuckets2(vertexCount);
            var table = new uint[tableSize];

            const int InterpolationPasses = 5;

            // invariant: # of vertices in min_grid <= target_count
            int minGrid = 0;
            int maxGrid = 1025;
            int minVertices = 0;
            int maxVertices = vertexCount;

            // instead of starting in the middle, let's guess as to what the answer might be! surface point count usually grows as a square of grid size...
            int nextGridSize = (int)(MathF.Sqrt((float)targetCellCount) + 0.5f);

            for (int pass = 0; pass < 10 + InterpolationPasses; ++pass)
            {
                Debug.Assert(minVertices < targetVertexCount);
                Debug.Assert(maxGrid - minGrid > 1);

                // we clamp the prediction of the grid size to make sure that the search converges
                int gridSize = nextGridSize;
                gridSize = (gridSize <= minGrid) ? minGrid + 1 : (gridSize >= maxGrid ? maxGrid - 1 : gridSize);

                ComputeVertexIds(vertexIds, vertexPositions, default, vertexCount, gridSize);
                int vertices = CountVertexCells(table, tableSize, vertexIds, vertexCount);

                float tip = Interpolate((float)targetVertexCount, (float)minGrid, (float)minVertices, (float)gridSize, (float)vertices, (float)maxGrid, (float)maxVertices);

                if (vertices <= targetVertexCount)
                {
                    minGrid = gridSize;
                    minVertices = vertices;
                }
                else
                {
                    maxGrid = gridSize;
                    maxVertices = vertices;
                }

                if (vertices == targetVertexCount || maxGrid - minGrid <= 1)
                    break;

                // we start by using interpolation search - it usually converges faster
                // however, interpolation search has a worst case of O(N) so we switch to binary search after a few iterations which converges in O(logN)
                nextGridSize = (pass < InterpolationPasses) ? (int)(tip + 0.5f) : (minGrid + maxGrid) / 2;
            }

            if (minVertices == 0)
                return 0;

            // build vertex->cell association by mapping all vertices with the same quantized position to the same cell
            var vertexCells = new uint[vertexCount];

            ComputeVertexIds(vertexIds, vertexPositions, default, vertexCount, minGrid);
            int cellCount = FillVertexCells(table, tableSize, vertexCells, vertexIds, vertexCount);

            // accumulate points into a reservoir for each target cell
            var cellReservoirs = new Reservoir[cellCount];

            FillCellReservoirs(cellReservoirs, cellCount, vertexPositions, vertexColors, vertexColorsStride, vertexCount, vertexCells);

            // for each target cell, find the vertex with the minimal error
            var cellRemap = new uint[cellCount];
            var cellErrors = new float[cellCount];

            // we scale the color weight to bring it to the same scale as position so that error addition makes sense
            float colorWeightScaled = colorWeight * (minGrid == 1 ? 1f : 1f / (minGrid - 1));

            FillCellRemap(cellRemap, cellErrors, cellCount, vertexCells, cellReservoirs, vertexPositions, vertexColors, vertexColorsStride, colorWeightScaled * colorWeightScaled, vertexCount);

            // copy results to the output
            Debug.Assert(cellCount <= targetVertexCount);
            cellRemap.AsSpan(0, cellCount).CopyTo(destination);

            return cellCount;
        }
    }
}
