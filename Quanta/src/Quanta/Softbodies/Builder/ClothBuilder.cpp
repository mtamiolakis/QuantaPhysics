#include "qtpch.h"
#include "ClothBuilder.h"

#include <Quanta/Math/Geometry.h>

#include <algorithm>

namespace Quanta
{
	using Math::Vector3;

	namespace
	{
		struct EdgeUse
		{
			uint64_t key;        // (smaller index << 32) | larger index
			uint32_t opposite;   // The triangle's third corner
			int material;        // The triangle's material
		};

		uint64_t EdgeKey(uint32_t a, uint32_t b)
		{
			if (a > b)
				std::swap(a, b);

			return ((uint64_t)a << 32) | b;
		}
	}

	ClothResult ClothBuilder::Build(Collections::Span<Vector3> vertices, Collections::Span<uint32_t> indices, const ClothOptions& options,
		SoftbodyDescription& outDesc, SoftbodyBuildOutput* output)
	{
		// TODO: weld vertices that share a position (UV seams) if imported meshes come apart at them
		const int vertexCount = vertices.Size();
		const int triangleCount = indices.Size() / 3;

		if (vertexCount < 3 || triangleCount < 1)
			return ClothResult::TooFewTriangles;

		if (options.triangleMaterials.Size() != 0 && options.triangleMaterials.Size() != triangleCount)
			return ClothResult::MaterialCountMismatch;

		// ---- Particle per used vertex, in vertex order ----
		constexpr uint32_t kNoParticle = SoftbodyBuildOutput::kNoParticle;
		std::vector<uint32_t> particleOf(vertexCount, kNoParticle);

		for (int i = 0; i < triangleCount * 3; i++)
		{
			if (indices[i] >= (uint32_t)vertexCount)
				return ClothResult::IndexOutOfRange;

			particleOf[indices[i]] = 0;
		}

		std::vector<Vector3> positions;
		for (int v = 0; v < vertexCount; v++)
		{
			if (particleOf[v] != kNoParticle)
			{
				particleOf[v] = (uint32_t)positions.size();
				positions.push_back(vertices[v]);
			}
		}

		const uint32_t particleCount = (uint32_t)positions.size();

		std::vector<uint32_t> triangles(triangleCount * 3);
		for (int i = 0; i < triangleCount * 3; i++)
			triangles[i] = particleOf[indices[i]];

		// ---- Edges, and each particle's area share ----
		std::vector<float> particleArea(particleCount, 0.0f);
		float totalArea = 0.0f;

		std::vector<EdgeUse> edges;
		edges.reserve(triangleCount * 3);

		for (int t = 0; t < triangleCount; t++)
		{
			const uint32_t i0 = triangles[t * 3 + 0];
			const uint32_t i1 = triangles[t * 3 + 1];
			const uint32_t i2 = triangles[t * 3 + 2];
			const int material = options.triangleMaterials.Size() != 0 ? options.triangleMaterials[t] : 0;

			const Vector3& a = positions[i0];
			const Vector3& b = positions[i1];
			const Vector3& c = positions[i2];

			const float area = 0.5f * Vector3::Cross(b - a, c - a).Length();
			totalArea += area;

			particleArea[i0] += area / 3.0f;
			particleArea[i1] += area / 3.0f;
			particleArea[i2] += area / 3.0f;

			edges.push_back({ EdgeKey(i0, i1), i2, material });
			edges.push_back({ EdgeKey(i1, i2), i0, material });
			edges.push_back({ EdgeKey(i2, i0), i1, material });
		}

		const bool uniformMass = options.distribution == MassDistribution::Uniform;
		if (uniformMass && totalArea <= 0.0f)
			return ClothResult::NoArea;

		// ---- Group the edges: an interior edge appears once from each of its two triangles ----
		std::sort(edges.begin(), edges.end(), [](const EdgeUse& x, const EdgeUse& y) { return x.key < y.key; });

		outDesc.ClearGeometry();

		const float density = uniformMass ? options.mass / totalArea : 0.0f;
		const float particleMass = options.mass / (float)particleCount;

		outDesc.particles.reserve(particleCount);
		for (uint32_t i = 0; i < particleCount; i++)
		{
			// Uniform: a vertex used only by zero-area triangles has no mass: pin it, with the average mass for if it's unpinned.
			const float m = uniformMass ? density * particleArea[i] : particleMass;
			outDesc.particles.push_back(ParticleDescription{ positions[i], m > 0.0f ? m : particleMass, m <= 0.0f });
		}

		outDesc.distanceConstraints.reserve(edges.size());
		if (options.bendConstraints)
			outDesc.dihedralBendConstraints.reserve(edges.size() / 2);

		for (size_t first = 0; first < edges.size();)
		{
			size_t last = first + 1;
			int material = edges[first].material;
			while (last < edges.size() && edges[last].key == edges[first].key)
				material = std::min(material, edges[last++].material);

			const uint64_t key = edges[first].key;
			const uint32_t a = (uint32_t)(key >> 32);
			const uint32_t b = (uint32_t)(key & 0xFFFFFFFFu);

			// Skip degenerate edges (a triangle using the same vertex twice).
			if (a != b)
			{
				DistanceConstraintDescription constraint;
				constraint.particleAIndex = (int)a;
				constraint.particleBIndex = (int)b;
				constraint.restDistance = Vector3::Distance(positions[a], positions[b]);
				constraint.physicsMaterialIndex = material;
				outDesc.distanceConstraints.push_back(constraint);

				// Bend only across edges exactly two triangles share: open edges have one, non-manifold edges more.
				const uint32_t c = edges[first].opposite;
				const uint32_t d = last - first == 2 ? edges[first + 1].opposite : c;

				if (options.bendConstraints && last - first == 2 && c != d && c != a && c != b && d != a && d != b)
				{
					DihedralBendConstraintDescription bend;
					bend.particleAIndex = (int)a;
					bend.particleBIndex = (int)b;
					bend.particleCIndex = (int)c;
					bend.particleDIndex = (int)d;
					bend.restAngle = Math::DihedralAngle(positions[a], positions[b], positions[c], positions[d]);
					bend.physicsMaterialIndex = material;
					outDesc.dihedralBendConstraints.push_back(bend);
				}
			}

			first = last;
		}

		if (output != nullptr)
		{
			output->particleOfVertex = std::move(particleOf);
			output->shapeIndices = std::move(triangles);
			output->surfaceParticles.clear();
		}

		return ClothResult::Success;
	}

	ClothResult ClothBuilder::BuildGrid(float width, float length, int columns, int rows, const ClothOptions& options,
		SoftbodyDescription& outDesc, SoftbodyBuildOutput* output)
	{
		if (columns < 1 || rows < 1)
			return ClothResult::TooFewTriangles;

		std::vector<Vector3> vertices;
		vertices.reserve((columns + 1) * (rows + 1));
		for (int r = 0; r <= rows; r++)
		{
			for (int c = 0; c <= columns; c++)
				vertices.push_back(Vector3(width * ((float)c / (float)columns - 0.5f), 0.0f, length * ((float)r / (float)rows - 0.5f)));
		}

		// Diagonals alternate per cell so the grid has no preferred shear direction. All triangles face +Y.
		std::vector<uint32_t> indices;
		indices.reserve(columns * rows * 6);
		for (int r = 0; r < rows; r++)
		{
			for (int c = 0; c < columns; c++)
			{
				const uint32_t a = (uint32_t)(r * (columns + 1) + c);
				const uint32_t b = a + 1;
				const uint32_t d = a + (uint32_t)(columns + 1);
				const uint32_t e = d + 1;

				if ((r + c) % 2 == 0)
					indices.insert(indices.end(), { a, d, b, b, d, e });
				else
					indices.insert(indices.end(), { a, d, e, a, e, b });
			}
		}

		return Build(vertices, indices, options, outDesc, output);
	}
}