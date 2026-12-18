using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using Xunit;

namespace MeshOptimizerSharp.Tests
{
    /// <summary>
    /// Every case in testdata/*.cases (written by tools/make-testdata.sh from meshoptimizer itself) must give exactly
    /// meshoptimizer's result: the same index count, the same error to the bit, and the same indices (and, for
    /// SimplifyWithUpdate, the same updated positions and attributes) by hash.
    /// </summary>
    public class ReferenceTests
    {
        public static IEnumerable<object[]> Meshes() =>
            new[] { "grid", "sphere", "rock", "pieces", "messy" }.Select(name => new object[] { name });

        [Theory]
        [MemberData(nameof(Meshes))]
        public void MatchesMeshoptimizer(string name)
        {
            var mesh = TestMesh.Load(Path.Combine(TestData.Directory, name + ".mesh"));
            var cases = ReferenceCase.Load(Path.Combine(TestData.Directory, name + ".cases"));

            var failures = new List<string>();
            foreach (var c in cases)
            {
                string? problem = Run(mesh, c);
                if (problem != null)
                    failures.Add(problem);
            }

            Assert.True(failures.Count == 0, $"{failures.Count} of {cases.Count} cases differ from meshoptimizer:\n" + string.Join("\n", failures.Take(20)));
        }

        static string? Run(TestMesh mesh, ReferenceCase c)
        {
            int vc = mesh.VertexCount;
            var lockFlags = (c.Flags & 1) != 0 ? MemoryMarshal.Cast<byte, SimplifyVertexFlags>(mesh.Lock) : default;
            var dest = new uint[mesh.Indices.Length + vc];
            var input = mesh.Indices.AsSpan(0, (int)c.InputIndexCount);
            int count = 0;
            float error = 0;
            ulong positionsHash = 0, attributesHash = 0;

            switch (c.Kind)
            {
                case ReferenceCase.Simplify:
                    count = Simplifier.Simplify(dest, input, mesh.Vertices, vc, 8, (int)c.Target, c.Error, (SimplifyOptions)c.Options, out error);
                    break;
                case ReferenceCase.Attributes:
                    count = Simplifier.SimplifyWithAttributes(dest, input, mesh.Vertices, vc, 8, mesh.Vertices.AsSpan(3), 8, c.Weights, lockFlags, (int)c.Target, c.Error, (SimplifyOptions)c.Options, out error);
                    break;
                case ReferenceCase.Update:
                {
                    var vertices = (float[])mesh.Vertices.Clone();
                    input.CopyTo(dest);
                    count = Simplifier.SimplifyWithUpdate(dest.AsSpan(0, input.Length), vertices, vc, 8, vertices.AsSpan(3), 8, c.Weights, lockFlags, (int)c.Target, c.Error, (SimplifyOptions)c.Options, out error);
                    var p = new float[vc * 3];
                    var a = new float[vc * 5];
                    for (int i = 0; i < vc; ++i)
                    {
                        Array.Copy(vertices, i * 8, p, i * 3, 3);
                        Array.Copy(vertices, i * 8 + 3, a, i * 5, 5);
                    }
                    positionsHash = Fnv.Hash(MemoryMarshal.AsBytes(p.AsSpan()));
                    attributesHash = Fnv.Hash(MemoryMarshal.AsBytes(a.AsSpan()));
                    break;
                }
                case ReferenceCase.Sloppy:
                    count = Simplifier.SimplifySloppy(dest, input, mesh.Vertices, vc, 8, lockFlags, (int)c.Target, c.Error, out error);
                    break;
                case ReferenceCase.Prune:
                    count = Simplifier.SimplifyPrune(dest, input, mesh.Vertices, vc, 8, c.Error);
                    break;
                case ReferenceCase.Points:
                    count = Simplifier.SimplifyPoints(dest, mesh.Vertices, vc, 8, (c.Flags & 2) != 0 ? mesh.Vertices.AsSpan(3) : default, (c.Flags & 2) != 0 ? 8 : 0, c.ColorWeight, (int)c.Target);
                    break;
                case ReferenceCase.Scale:
                    error = Simplifier.SimplifyScale(mesh.Vertices, vc, 8);
                    break;
            }

            ulong indicesHash = Fnv.Hash(MemoryMarshal.AsBytes(dest.AsSpan(0, count)));

            if (count != c.ResultCount)
                return $"{c}: {count} indices, meshoptimizer {c.ResultCount}";
            if (BitConverter.SingleToInt32Bits(error) != BitConverter.SingleToInt32Bits(c.ResultError))
                return $"{c}: error {error:R}, meshoptimizer {c.ResultError:R}";
            if (indicesHash != c.IndicesHash)
                return $"{c}: indices differ";
            if (positionsHash != c.PositionsHash)
                return $"{c}: updated positions differ";
            if (attributesHash != c.AttributesHash)
                return $"{c}: updated attributes differ";
            return null;
        }
    }

    static class TestData
    {
        // testdata/ at the repository root, found from the test assembly's folder.
        public static string Directory
        {
            get
            {
                for (var dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent)
                {
                    string candidate = Path.Combine(dir.FullName, "testdata");
                    if (File.Exists(Path.Combine(candidate, "grid.mesh")))
                        return candidate;
                }
                throw new DirectoryNotFoundException("testdata/ not found: run tools/make-testdata.sh");
            }
        }
    }

    static class Fnv
    {
        public static ulong Hash(ReadOnlySpan<byte> data)
        {
            ulong h = 1469598103934665603ul;
            foreach (byte b in data)
            {
                h ^= b;
                h *= 1099511628211ul;
            }
            return h;
        }
    }

    sealed class TestMesh
    {
        public int VertexCount;
        public float[] Vertices = Array.Empty<float>(); // position 3, normal 3, uv 2
        public uint[] Indices = Array.Empty<uint>();
        public byte[] Lock = Array.Empty<byte>();

        public static TestMesh Load(string path)
        {
            using var reader = new BinaryReader(File.OpenRead(path));
            if (new string(reader.ReadChars(4)) != "MOSM" || reader.ReadUInt32() != 1)
                throw new InvalidDataException(path);
            var mesh = new TestMesh { VertexCount = (int)reader.ReadUInt32() };
            int stride = (int)reader.ReadUInt32();
            int indexCount = (int)reader.ReadUInt32();
            mesh.Vertices = MemoryMarshal.Cast<byte, float>(reader.ReadBytes(mesh.VertexCount * stride * 4)).ToArray();
            mesh.Indices = MemoryMarshal.Cast<byte, uint>(reader.ReadBytes(indexCount * 4)).ToArray();
            mesh.Lock = reader.ReadBytes(mesh.VertexCount);
            return mesh;
        }
    }

    sealed class ReferenceCase
    {
        public const uint Simplify = 0, Attributes = 1, Update = 2, Sloppy = 3, Prune = 4, Points = 5, Scale = 6;

        public uint Kind, Options, InputIndexCount, Target, Flags;
        public float Error, ColorWeight;
        public float[] Weights = Array.Empty<float>();
        public uint ResultCount;
        public float ResultError;
        public ulong IndicesHash, PositionsHash, AttributesHash;
        public int Number;

        static readonly string[] Names = { "Simplify", "WithAttributes", "WithUpdate", "Sloppy", "Prune", "Points", "Scale" };

        public override string ToString() =>
            $"#{Number} {Names[Kind]} options {(SimplifyOptions)Options} input {InputIndexCount} target {Target} error {Error:R}" +
            ((Flags & 1) != 0 ? " locked" : "") + ((Flags & 2) != 0 ? " colors" : "") +
            (Weights.Length > 0 ? $" weights [{string.Join(", ", Weights)}]" : "");

        public static List<ReferenceCase> Load(string path)
        {
            using var reader = new BinaryReader(File.OpenRead(path));
            if (new string(reader.ReadChars(4)) != "MOSC" || reader.ReadUInt32() != 1)
                throw new InvalidDataException(path);
            int count = (int)reader.ReadUInt32();
            var cases = new List<ReferenceCase>(count);
            for (int i = 0; i < count; ++i)
            {
                var c = new ReferenceCase { Number = i };
                c.Kind = reader.ReadUInt32();
                c.Options = reader.ReadUInt32();
                c.InputIndexCount = reader.ReadUInt32();
                c.Target = reader.ReadUInt32();
                c.Error = reader.ReadSingle();
                c.Flags = reader.ReadUInt32();
                c.Weights = new float[reader.ReadUInt32()];
                for (int k = 0; k < c.Weights.Length; ++k)
                    c.Weights[k] = reader.ReadSingle();
                c.ColorWeight = reader.ReadSingle();
                c.ResultCount = reader.ReadUInt32();
                c.ResultError = reader.ReadSingle();
                c.IndicesHash = reader.ReadUInt64();
                c.PositionsHash = reader.ReadUInt64();
                c.AttributesHash = reader.ReadUInt64();
                cases.Add(c);
            }
            return cases;
        }
    }
}
