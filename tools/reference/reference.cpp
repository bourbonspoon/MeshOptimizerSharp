// Reference results from meshoptimizer itself, for MeshOptimizerSharp's tests.
//
// Builds a few meshes procedurally (deterministic: integer hashing, float math done here once and written out),
// runs meshoptimizer's simplifiers over them with many settings, and writes, per mesh:
//   <name>.mesh   the mesh: vertices (position 3, normal 3, uv 2 = 8 floats), indices, per-vertex lock flags
//   <name>.cases  every run: its settings, and the result count, exact result error and FNV-1a hashes of the
//                 result indices (and, for simplifyWithUpdate, of the updated positions and attributes)
// The C# tests replay every case and must match exactly. Built by tools/make-testdata.sh with
// -ffp-contract=off: the C# port never fuses a multiply and an add, so the C++ mustn't either.

#include "meshoptimizer.h"

#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

struct Mesh
{
	std::vector<float> vertices; // 8 floats per vertex
	std::vector<unsigned int> indices;
	std::vector<unsigned char> lock;

	size_t vertexCount() const { return vertices.size() / 8; }

	unsigned int add(float px, float py, float pz, float nx, float ny, float nz, float u, float v)
	{
		float data[8] = {px, py, pz, nx, ny, nz, u, v};
		vertices.insert(vertices.end(), data, data + 8);
		return unsigned(vertices.size() / 8 - 1);
	}

	void tri(unsigned int a, unsigned int b, unsigned int c)
	{
		indices.push_back(a);
		indices.push_back(b);
		indices.push_back(c);
	}
};

static uint32_t hash32(uint32_t x)
{
	x ^= x >> 16;
	x *= 0x7feb352d;
	x ^= x >> 15;
	x *= 0x846ca68b;
	x ^= x >> 16;
	return x;
}

// deterministic value in [0, 1)
static float rnd(uint32_t a, uint32_t b = 0, uint32_t c = 0)
{
	return float(hash32(a * 0x9e3779b9u ^ hash32(b * 0x85ebca6bu ^ hash32(c + 0x1234567u))) >> 8) / 16777216.f;
}

// value noise on an integer lattice, smoothly interpolated
static float lattice(int x, int y, int z, uint32_t seed)
{
	return rnd(uint32_t(x) + seed, uint32_t(y), uint32_t(z)) * 2.f - 1.f;
}

static float smooth(float t)
{
	return t * t * (3.f - 2.f * t);
}

static float noise(float x, float y, float z, uint32_t seed)
{
	int xi = int(floorf(x)), yi = int(floorf(y)), zi = int(floorf(z));
	float tx = smooth(x - float(xi)), ty = smooth(y - float(yi)), tz = smooth(z - float(zi));

	float r = 0;
	for (int k = 0; k < 8; ++k)
	{
		int dx = k & 1, dy = (k >> 1) & 1, dz = (k >> 2) & 1;
		float w = (dx ? tx : 1 - tx) * (dy ? ty : 1 - ty) * (dz ? tz : 1 - tz);
		r += w * lattice(xi + dx, yi + dy, zi + dz, seed);
	}
	return r;
}

static void setLocks(Mesh& mesh, uint32_t seed)
{
	mesh.lock.assign(mesh.vertexCount(), 0);
	for (size_t i = 0; i < mesh.vertexCount(); ++i)
	{
		uint32_t h = hash32(uint32_t(i) * 2654435761u + seed);
		unsigned char f = 0;
		if (h % 23 == 0)
			f |= meshopt_SimplifyVertex_Lock;
		if (h % 7 == 1)
			f |= meshopt_SimplifyVertex_Protect;
		if (h % 11 == 2)
			f |= meshopt_SimplifyVertex_Priority;
		mesh.lock[i] = f;
	}
}

// A height field with a UV seam down the middle (the right half's vertices on the seam column are duplicated).
static Mesh makeGrid(int n)
{
	Mesh mesh;
	std::vector<unsigned int> left((n + 1) * (n + 1)), right((n + 1) * (n + 1));

	for (int y = 0; y <= n; ++y)
		for (int x = 0; x <= n; ++x)
		{
			float fx = float(x) / float(n), fy = float(y) / float(n);
			float h = noise(fx * 4.f, fy * 4.f, 0.5f, 1) * 0.15f + noise(fx * 16.f, fy * 16.f, 1.5f, 2) * 0.02f;
			unsigned int v = mesh.add(fx, fy, h, 0, 0, 1, fx, fy);
			left[y * (n + 1) + x] = right[y * (n + 1) + x] = v;
			if (x == n / 2)
				right[y * (n + 1) + x] = mesh.add(fx, fy, h, 0, 0, 1, fx + 1.f, fy);
		}

	for (int y = 0; y < n; ++y)
		for (int x = 0; x < n; ++x)
		{
			const std::vector<unsigned int>& m = x < n / 2 ? left : right;
			unsigned int a = m[y * (n + 1) + x], b = m[y * (n + 1) + x + 1], c = m[(y + 1) * (n + 1) + x], d = m[(y + 1) * (n + 1) + x + 1];
			mesh.tri(a, b, d);
			mesh.tri(a, d, c);
		}

	setLocks(mesh, 11);
	return mesh;
}

// A UV sphere: a seam where u wraps, and a vertex per slice at each pole.
static Mesh makeSphere(int stacks, int slices)
{
	Mesh mesh;
	const float pi = 3.14159265358979f;

	for (int i = 0; i <= stacks; ++i)
		for (int j = 0; j <= slices; ++j)
		{
			float v = float(i) / float(stacks), u = float(j) / float(slices);
			float theta = v * pi, phi = u * 2.f * pi;
			float x = sinf(theta) * cosf(phi), y = cosf(theta), z = sinf(theta) * sinf(phi);
			mesh.add(x, y, z, x, y, z, u, v);
		}

	for (int i = 0; i < stacks; ++i)
		for (int j = 0; j < slices; ++j)
		{
			unsigned int a = i * (slices + 1) + j, b = a + 1, c = a + (slices + 1), d = c + 1;
			if (i != 0)
				mesh.tri(a, c, b);
			if (i != stacks - 1)
				mesh.tri(b, c, d);
		}

	setLocks(mesh, 22);
	return mesh;
}

// A lumpy rock: a subdivided icosahedron pushed out by noise, with box-projected UVs (a split wherever the
// projection changes, as image-to-3D generators produce) and flat normals on some faces (normal seams).
static Mesh makeRock(int subdivisions)
{
	std::vector<float> pos;
	std::vector<unsigned int> tris;

	const float t = 1.6180339887f;
	float ico[12][3] = {{-1, t, 0}, {1, t, 0}, {-1, -t, 0}, {1, -t, 0}, {0, -1, t}, {0, 1, t}, {0, -1, -t}, {0, 1, -t}, {t, 0, -1}, {t, 0, 1}, {-t, 0, -1}, {-t, 0, 1}};
	unsigned int faces[20][3] = {{0, 11, 5}, {0, 5, 1}, {0, 1, 7}, {0, 7, 10}, {0, 10, 11}, {1, 5, 9}, {5, 11, 4}, {11, 10, 2}, {10, 7, 6}, {7, 1, 8}, {3, 9, 4}, {3, 4, 2}, {3, 2, 6}, {3, 6, 8}, {3, 8, 9}, {4, 9, 5}, {2, 4, 11}, {6, 2, 10}, {8, 6, 7}, {9, 8, 1}};

	for (int i = 0; i < 12; ++i)
	{
		float l = sqrtf(ico[i][0] * ico[i][0] + ico[i][1] * ico[i][1] + ico[i][2] * ico[i][2]);
		pos.push_back(ico[i][0] / l);
		pos.push_back(ico[i][1] / l);
		pos.push_back(ico[i][2] / l);
	}
	for (int i = 0; i < 20; ++i)
		tris.insert(tris.end(), faces[i], faces[i] + 3);

	for (int s = 0; s < subdivisions; ++s)
	{
		std::vector<unsigned int> next;
		std::vector<std::pair<uint64_t, unsigned int> > mids;

		for (size_t i = 0; i < tris.size(); i += 3)
		{
			unsigned int m[3];
			for (int e = 0; e < 3; ++e)
			{
				unsigned int a = tris[i + e], b = tris[i + (e + 1) % 3];
				uint64_t key = a < b ? (uint64_t(a) << 32 | b) : (uint64_t(b) << 32 | a);
				unsigned int found = ~0u;
				for (size_t k = 0; k < mids.size(); ++k)
					if (mids[k].first == key)
						found = mids[k].second;
				if (found == ~0u)
				{
					float x = pos[a * 3 + 0] + pos[b * 3 + 0], y = pos[a * 3 + 1] + pos[b * 3 + 1], z = pos[a * 3 + 2] + pos[b * 3 + 2];
					float l = sqrtf(x * x + y * y + z * z);
					found = unsigned(pos.size() / 3);
					pos.push_back(x / l);
					pos.push_back(y / l);
					pos.push_back(z / l);
					mids.push_back(std::make_pair(key, found));
				}
				m[e] = found;
			}
			unsigned int a = tris[i], b = tris[i + 1], c = tris[i + 2];
			unsigned int sub[12] = {a, m[0], m[2], b, m[1], m[0], c, m[2], m[1], m[0], m[1], m[2]};
			next.insert(next.end(), sub, sub + 12);
		}
		tris.swap(next);
	}

	// displace
	for (size_t i = 0; i < pos.size(); i += 3)
	{
		float x = pos[i], y = pos[i + 1], z = pos[i + 2];
		float d = 1.f + noise(x * 1.5f, y * 1.5f, z * 1.5f, 3) * 0.3f + noise(x * 5.f, y * 5.f, z * 5.f, 4) * 0.08f;
		pos[i] = x * d * 1.3f;
		pos[i + 1] = y * d * 0.8f;
		pos[i + 2] = z * d;
	}

	// one vertex per (position, projection axis, flat-or-smooth) - so seams where those change
	Mesh mesh;
	std::vector<std::pair<uint64_t, unsigned int> > made;

	for (size_t i = 0; i < tris.size(); i += 3)
	{
		const float* p0 = &pos[tris[i] * 3];
		const float* p1 = &pos[tris[i + 1] * 3];
		const float* p2 = &pos[tris[i + 2] * 3];
		float ex = p1[0] - p0[0], ey = p1[1] - p0[1], ez = p1[2] - p0[2];
		float fx = p2[0] - p0[0], fy = p2[1] - p0[1], fz = p2[2] - p0[2];
		float nx = ey * fz - ez * fy, ny = ez * fx - ex * fz, nz = ex * fy - ey * fx;
		float nl = sqrtf(nx * nx + ny * ny + nz * nz);
		nx /= nl, ny /= nl, nz /= nl;

		int axis = fabsf(nx) > fabsf(ny) ? (fabsf(nx) > fabsf(nz) ? 0 : 2) : (fabsf(ny) > fabsf(nz) ? 1 : 2);
		bool flat = rnd(uint32_t(i), 77) < 0.08f;

		unsigned int v[3];
		for (int k = 0; k < 3; ++k)
		{
			unsigned int pi = tris[i + k];
			uint64_t key = (uint64_t(pi) << 8) | (uint64_t(axis) << 1) | (flat ? (uint64_t(i) << 40 | 1) : 0);
			unsigned int found = ~0u;
			if (!flat)
				for (size_t m = 0; m < made.size(); ++m)
					if (made[m].first == key)
						found = made[m].second;
			if (found == ~0u)
			{
				const float* p = &pos[pi * 3];
				float l = sqrtf(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
				float sx = flat ? nx : p[0] / l, sy = flat ? ny : p[1] / l, sz = flat ? nz : p[2] / l;
				float u = axis == 0 ? p[1] : p[0], w = axis == 2 ? p[1] : p[2];
				found = mesh.add(p[0], p[1], p[2], sx, sy, sz, u * 0.5f + 0.5f + float(axis), w * 0.5f + 0.5f);
				made.push_back(std::make_pair(key, found));
			}
			v[k] = found;
		}
		mesh.tri(v[0], v[1], v[2]);
	}

	setLocks(mesh, 33);
	return mesh;
}

// Many small boxes and a ground plate: disconnected parts for pruning.
static Mesh makePieces(int count)
{
	Mesh mesh;

	unsigned int g0 = mesh.add(-5, 0, -5, 0, 1, 0, 0, 0), g1 = mesh.add(5, 0, -5, 0, 1, 0, 1, 0);
	unsigned int g2 = mesh.add(-5, 0, 5, 0, 1, 0, 0, 1), g3 = mesh.add(5, 0, 5, 0, 1, 0, 1, 1);
	mesh.tri(g0, g2, g1);
	mesh.tri(g1, g2, g3);

	for (int b = 0; b < count; ++b)
	{
		float cx = rnd(b, 1) * 9.f - 4.5f, cz = rnd(b, 2) * 9.f - 4.5f, s = 0.02f + rnd(b, 3) * rnd(b, 4) * 0.8f;
		static const int faces[6][4] = {{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5}};
		for (int f = 0; f < 6; ++f)
		{
			unsigned int v[4];
			for (int k = 0; k < 4; ++k)
			{
				int c = faces[f][k];
				v[k] = mesh.add(cx + ((c & 1) ? s : -s), (c & 2) ? 2 * s : 0, cz + ((c & 4) ? s : -s), 0, 0, 0, float(k & 1), float(k >> 1));
			}
			mesh.tri(v[0], v[1], v[2]);
			mesh.tri(v[0], v[2], v[3]);
		}
	}

	setLocks(mesh, 44);
	return mesh;
}

// Awkward topology: a grid with degenerate triangles, duplicated triangles, a fin of triangles sharing one edge,
// unused vertices and vertices at identical positions that aren't seams.
static Mesh makeMessy()
{
	Mesh mesh = makeGrid(12);

	size_t base = mesh.indices.size();
	for (size_t i = 0; i < base; i += 9)
	{
		mesh.tri(mesh.indices[i], mesh.indices[i], mesh.indices[i + 1]);           // degenerate
		mesh.tri(mesh.indices[i], mesh.indices[i + 1], mesh.indices[i + 2]);       // duplicate
	}

	// a fin: three more triangles on the edge of the first triangle
	unsigned int a = mesh.indices[0], b = mesh.indices[1];
	for (int k = 0; k < 3; ++k)
	{
		unsigned int c = mesh.add(0.02f * k, 0.03f, 0.3f + 0.1f * k, 0, 1, 0, 0.5f, 0.5f);
		mesh.tri(a, b, c);
	}

	// unused vertices, and copies of existing positions with other normals (wedges that aren't seams)
	for (int k = 0; k < 20; ++k)
	{
		mesh.add(rnd(k, 5), rnd(k, 6), 2.f, 0, 0, 1, 0, 0);
		const float* p = &mesh.vertices[(k * 7) * 8];
		unsigned int w = mesh.add(p[0], p[1], p[2], 1, 0, 0, p[6], p[7]);
		mesh.tri(w, unsigned(k * 7 + 1), unsigned(k * 7 + 14));
	}

	setLocks(mesh, 55);
	return mesh;
}

// ---- Output ----

static uint64_t fnv(const void* data, size_t size, uint64_t h = 1469598103934665603ull)
{
	const unsigned char* p = static_cast<const unsigned char*>(data);
	for (size_t i = 0; i < size; ++i)
	{
		h ^= p[i];
		h *= 1099511628211ull;
	}
	return h;
}

static void put32(FILE* f, uint32_t v)
{
	fwrite(&v, 4, 1, f);
}

static void putf(FILE* f, float v)
{
	fwrite(&v, 4, 1, f);
}

static void put64(FILE* f, uint64_t v)
{
	fwrite(&v, 8, 1, f);
}

static void writeMesh(const Mesh& mesh, const std::string& path)
{
	FILE* f = fopen(path.c_str(), "wb");
	if (!f)
	{
		fprintf(stderr, "can't write %s\n", path.c_str());
		exit(1);
	}
	fwrite("MOSM", 4, 1, f);
	put32(f, 1);
	put32(f, uint32_t(mesh.vertexCount()));
	put32(f, 8);
	put32(f, uint32_t(mesh.indices.size()));
	fwrite(mesh.vertices.data(), 4, mesh.vertices.size(), f);
	fwrite(mesh.indices.data(), 4, mesh.indices.size(), f);
	fwrite(mesh.lock.data(), 1, mesh.lock.size(), f);
	fclose(f);
}

enum Kind
{
	Kind_Simplify,
	Kind_Attributes,
	Kind_Update,
	Kind_Sloppy,
	Kind_Prune,
	Kind_Points,
	Kind_Scale,
};

struct Case
{
	uint32_t kind, options, inputIndexCount, target;
	float error;
	uint32_t flags; // 1 = with lock, 2 = with colors
	std::vector<float> weights;
	float colorWeight;

	uint32_t resultCount;
	float resultError;
	uint64_t indicesHash, positionsHash, attributesHash;
};

static const float kWeights[5] = {1.f, 1.f, 1.f, 0.5f, 0.5f};

static void run(const Mesh& mesh, Case& c)
{
	size_t vc = mesh.vertexCount();
	const unsigned char* lock = (c.flags & 1) ? mesh.lock.data() : NULL;
	std::vector<unsigned int> dest(mesh.indices.size() + vc);
	c.resultError = 0;
	c.positionsHash = c.attributesHash = 0;

	switch (c.kind)
	{
	case Kind_Simplify:
		c.resultCount = unsigned(meshopt_simplify(dest.data(), mesh.indices.data(), c.inputIndexCount, mesh.vertices.data(), vc, 32, c.target, c.error, c.options, &c.resultError));
		break;
	case Kind_Attributes:
		c.resultCount = unsigned(meshopt_simplifyWithAttributes(dest.data(), mesh.indices.data(), c.inputIndexCount, mesh.vertices.data(), vc, 32, mesh.vertices.data() + 3, 32, c.weights.data(), c.weights.size(), lock, c.target, c.error, c.options, &c.resultError));
		break;
	case Kind_Update:
	{
		std::vector<float> vertices = mesh.vertices;
		memcpy(dest.data(), mesh.indices.data(), c.inputIndexCount * 4);
		c.resultCount = unsigned(meshopt_simplifyWithUpdate(dest.data(), c.inputIndexCount, vertices.data(), vc, 32, vertices.data() + 3, 32, c.weights.data(), c.weights.size(), lock, c.target, c.error, c.options, &c.resultError));
		// positions and attributes hashed apart, as the C# test sees them: all 8 floats per vertex in one array
		std::vector<float> p(vc * 3), a(vc * 5);
		for (size_t i = 0; i < vc; ++i)
		{
			memcpy(&p[i * 3], &vertices[i * 8], 12);
			memcpy(&a[i * 5], &vertices[i * 8 + 3], 20);
		}
		c.positionsHash = fnv(p.data(), p.size() * 4);
		c.attributesHash = fnv(a.data(), a.size() * 4);
		break;
	}
	case Kind_Sloppy:
		c.resultCount = unsigned(meshopt_simplifySloppy(dest.data(), mesh.indices.data(), c.inputIndexCount, mesh.vertices.data(), vc, 32, lock, c.target, c.error, &c.resultError));
		break;
	case Kind_Prune:
		c.resultCount = unsigned(meshopt_simplifyPrune(dest.data(), mesh.indices.data(), c.inputIndexCount, mesh.vertices.data(), vc, 32, c.error));
		break;
	case Kind_Points:
		c.resultCount = unsigned(meshopt_simplifyPoints(dest.data(), mesh.vertices.data(), vc, 32, (c.flags & 2) ? mesh.vertices.data() + 3 : NULL, (c.flags & 2) ? 32 : 0, c.colorWeight, c.target));
		break;
	case Kind_Scale:
		c.resultCount = 0;
		c.resultError = meshopt_simplifyScale(mesh.vertices.data(), vc, 32);
		break;
	}

	c.indicesHash = fnv(dest.data(), size_t(c.resultCount) * 4);
}

static void writeCases(const std::vector<Case>& cases, const std::string& path)
{
	FILE* f = fopen(path.c_str(), "wb");
	if (!f)
	{
		fprintf(stderr, "can't write %s\n", path.c_str());
		exit(1);
	}
	fwrite("MOSC", 4, 1, f);
	put32(f, 1);
	put32(f, uint32_t(cases.size()));
	for (size_t i = 0; i < cases.size(); ++i)
	{
		const Case& c = cases[i];
		put32(f, c.kind);
		put32(f, c.options);
		put32(f, c.inputIndexCount);
		put32(f, c.target);
		putf(f, c.error);
		put32(f, c.flags);
		put32(f, uint32_t(c.weights.size()));
		for (size_t k = 0; k < c.weights.size(); ++k)
			putf(f, c.weights[k]);
		putf(f, c.colorWeight);
		put32(f, c.resultCount);
		putf(f, c.resultError);
		put64(f, c.indicesHash);
		put64(f, c.positionsHash);
		put64(f, c.attributesHash);
	}
	fclose(f);
}

static void generate(const Mesh& mesh, const std::string& name, const std::string& dir)
{
	writeMesh(mesh, dir + "/" + name + ".mesh");

	std::vector<Case> cases;
	uint32_t ic = uint32_t(mesh.indices.size()), vc = uint32_t(mesh.vertexCount());

	const unsigned int optionSets[] = {
	    0,
	    meshopt_SimplifyLockBorder,
	    meshopt_SimplifySparse,
	    meshopt_SimplifyErrorAbsolute,
	    meshopt_SimplifyPrune,
	    meshopt_SimplifyRegularize,
	    meshopt_SimplifyPermissive,
	    meshopt_SimplifyRegularizeLight,
	    meshopt_SimplifyPreserveFolds,
	    meshopt_SimplifyErrorClamped,
	    meshopt_SimplifyPrune | meshopt_SimplifyRegularize | meshopt_SimplifyLockBorder,
	    meshopt_SimplifyPermissive | meshopt_SimplifyErrorClamped | meshopt_SimplifySparse,
	};
	const float targets[] = {0.5f, 0.2f, 0.05f, 0.f};
	const float errors[] = {1e-3f, 5e-2f, 1.f};

	for (size_t o = 0; o < sizeof(optionSets) / sizeof(optionSets[0]); ++o)
		for (size_t t = 0; t < 4; ++t)
			for (size_t e = 0; e < 3; ++e)
				for (uint32_t kind = Kind_Simplify; kind <= Kind_Update; ++kind)
					for (uint32_t withLock = 0; withLock <= (kind == Kind_Simplify ? 0u : 1u); ++withLock)
					{
						unsigned int options = optionSets[o];
						if (kind == Kind_Simplify && (options & meshopt_SimplifyErrorClamped))
							continue;

						// sparse runs on the first half of the triangles, as a subset of the whole mesh
						uint32_t input = (options & meshopt_SimplifySparse) ? (ic / 6) * 3 : ic;

						Case c = {};
						c.kind = kind;
						c.options = options;
						c.inputIndexCount = input;
						c.target = uint32_t(float(input) * targets[t]);
						c.error = (options & meshopt_SimplifyErrorAbsolute) ? errors[e] * 2.f : errors[e];
						c.flags = withLock;
						if (kind != Kind_Simplify)
							c.weights.assign(kWeights, kWeights + 5);
						cases.push_back(c);
					}

	// attribute weights that leave some out, and a single attribute
	{
		const float some[5] = {0.f, 2.f, 0.f, 1.f, 0.f};
		for (uint32_t kind = Kind_Attributes; kind <= Kind_Update; ++kind)
			for (size_t t = 0; t < 4; ++t)
			{
				Case c = {};
				c.kind = kind;
				c.inputIndexCount = ic;
				c.target = uint32_t(float(ic) * targets[t]);
				c.error = 1.f;
				c.weights.assign(some, some + 5);
				cases.push_back(c);

				c.weights.assign(1, 3.f);
				cases.push_back(c);
			}
	}

	for (size_t t = 0; t < 4; ++t)
		for (size_t e = 0; e < 3; ++e)
			for (uint32_t withLock = 0; withLock <= 1; ++withLock)
			{
				Case c = {};
				c.kind = Kind_Sloppy;
				c.inputIndexCount = ic;
				c.target = uint32_t(float(ic) * targets[t]);
				c.error = errors[e];
				c.flags = withLock;
				cases.push_back(c);
			}

	const float pruneErrors[] = {0.f, 1e-2f, 5e-2f, 0.2f, 1.f};
	for (size_t e = 0; e < 5; ++e)
	{
		Case c = {};
		c.kind = Kind_Prune;
		c.inputIndexCount = ic;
		c.error = pruneErrors[e];
		cases.push_back(c);
	}

	const float pointTargets[] = {1.f, 0.5f, 0.1f, 0.01f};
	for (size_t t = 0; t < 4; ++t)
		for (uint32_t colors = 0; colors <= 1; ++colors)
			for (int w = 0; w < 2; ++w)
			{
				Case c = {};
				c.kind = Kind_Points;
				c.target = uint32_t(float(vc) * pointTargets[t]);
				c.target = c.target ? c.target : 1;
				c.flags = colors ? 2 : 0;
				c.colorWeight = w ? 10.f : 1.f;
				cases.push_back(c);
			}

	{
		Case c = {};
		c.kind = Kind_Scale;
		cases.push_back(c);
	}

	for (size_t i = 0; i < cases.size(); ++i)
		run(mesh, cases[i]);

	writeCases(cases, dir + "/" + name + ".cases");
	printf("%s: %d vertices, %d triangles, %d cases\n", name.c_str(), int(vc), int(ic / 3), int(cases.size()));
}

int main(int argc, char** argv)
{
	if (argc < 2)
	{
		fprintf(stderr, "usage: reference <output dir>\n");
		return 1;
	}
	std::string dir = argv[1];

	generate(makeGrid(40), "grid", dir);
	generate(makeSphere(24, 32), "sphere", dir);
	generate(makeRock(4), "rock", dir);
	generate(makePieces(60), "pieces", dir);
	generate(makeMessy(), "messy", dir);
	return 0;
}
