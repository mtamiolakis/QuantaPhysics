#pragma once

#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Math/Geometry.h>

#include <algorithm>
#include <cstdint>
#include <vector>

namespace Quanta
{
	enum class ClothResult : uint8_t
	{
		Success,
		TooFewTriangles,    // Fewer than 3 vertices or no triangle
		IndexOutOfRange,    // A triangle index is invalid
		NoArea              // Uniform mass on triangles that all have zero area
	};

	// Builds cloth from a triangle mesh.
	class ClothBuilder
	{
	public:
		enum class MassDistribution : uint8_t
		{
			ParticleBased,  // Each particle gets mass / particle count
			Uniform         // Mass spread by triangle area: each triangle gives a third of its share to each corner
		};

		// One particle per vertex a triangle uses, sharing 'mass' (kg) as 'distribution' says. Vertices no triangle uses are left out.
		// 'outTriangles', if given, gets the triangles in particle indices (it can be use directly in SoftbodyTriangleShapeDescription).
		// 'bendConstraints' adds a dihedral bend constraint across every edge two triangles share, at its current angle.
		ClothResult Build(const Math::Vector3* vertices, int vertexCount, const uint32_t* indices, int indexCount,
			SoftbodyDescription& outDesc, float mass = 1.0f, MassDistribution distribution = MassDistribution::Uniform,
			std::vector<uint32_t>* outTriangles = nullptr, bool bendConstraints = true)
		{
			// TODO: weld vertices that share a position (UV seams) if imported meshes come apart at them
			using Math::Vector3;

			if (vertices == nullptr || indices == nullptr || vertexCount < 3 || indexCount < 3)
				return ClothResult::TooFewTriangles;

			const int triangleCount = indexCount / 3;

			// ---- Particle per used vertex, in the order the triangles first use them ----
			constexpr uint32_t kUnused = 0xFFFFFFFFu;
			std::vector<uint32_t> particleOf(vertexCount, kUnused);
			std::vector<uint32_t> triangles(triangleCount * 3);
			uint32_t particleCount = 0;

			for (int i = 0; i < triangleCount * 3; i++)
			{
				const uint32_t vertex = indices[i];
				if (vertex >= (uint32_t)vertexCount)
					return ClothResult::IndexOutOfRange;

				if (particleOf[vertex] == kUnused)
					particleOf[vertex] = particleCount++;

				triangles[i] = particleOf[vertex];
			}

			std::vector<Vector3> positions(particleCount);
			for (int v = 0; v < vertexCount; v++)
			{
				if (particleOf[v] != kUnused)
					positions[particleOf[v]] = vertices[v];
			}

			// ---- Edges, and each particle's area share ----
			std::vector<float> particleArea(particleCount, 0.0f);
			float totalArea = 0.0f;

			edges.clear();
			edges.reserve(triangleCount * 3);

			for (int t = 0; t < triangleCount; t++)
			{
				const uint32_t i0 = triangles[t * 3 + 0];
				const uint32_t i1 = triangles[t * 3 + 1];
				const uint32_t i2 = triangles[t * 3 + 2];

				const Vector3& a = positions[i0];
				const Vector3& b = positions[i1];
				const Vector3& c = positions[i2];

				const float area = 0.5f * Vector3::Cross(b - a, c - a).Length();
				totalArea += area;

				particleArea[i0] += area / 3.0f;
				particleArea[i1] += area / 3.0f;
				particleArea[i2] += area / 3.0f;

				edges.push_back({ EdgeKey(i0, i1), i2 });
				edges.push_back({ EdgeKey(i1, i2), i0 });
				edges.push_back({ EdgeKey(i2, i0), i1 });
			}

			const bool uniformMass = distribution == MassDistribution::Uniform;
			if (uniformMass && totalArea <= 0.0f)
				return ClothResult::NoArea;

			// ---- Group the edges: an interior edge appears once from each of its two triangles ----
			std::sort(edges.begin(), edges.end(), [](const EdgeUse& x, const EdgeUse& y) { return x.key < y.key; });

			SoftbodyDescription desc;

			const float density = uniformMass ? mass / totalArea : 0.0f;
			const float particleMass = mass / (float)particleCount;

			desc.particles.reserve(particleCount);
			for (uint32_t i = 0; i < particleCount; i++)
			{
				// Uniform: a vertex used only by zero-area triangles has no mass; inverse mass 0 keeps it fixed.
				const float m = uniformMass ? density * particleArea[i] : particleMass;
				const float inverseMass = m > 0.0f ? 1.0f / m : 0.0f;

				desc.particles.push_back(ParticleDescription{ positions[i], inverseMass });
			}

			desc.distanceConstraints.reserve(edges.size());
			if (bendConstraints)
				desc.dihedralBendConstraints.reserve(edges.size() / 2);

			for (size_t first = 0; first < edges.size();)
			{
				size_t last = first + 1;
				while (last < edges.size() && edges[last].key == edges[first].key)
					last++;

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
					constraint.physicsMaterialIndex = 0;

					desc.distanceConstraints.push_back(constraint);

					// Bend only across edges exactly two triangles share: open edges have one, non-manifold edges more.
					const uint32_t c = edges[first].opposite;
					const uint32_t d = last - first == 2 ? edges[first + 1].opposite : c;

					if (bendConstraints && last - first == 2 && c != d && c != a && c != b && d != a && d != b)
					{
						DihedralBendConstraintDescription bend;
						bend.particleAIndex = (int)a;
						bend.particleBIndex = (int)b;
						bend.particleCIndex = (int)c;
						bend.particleDIndex = (int)d;
						bend.restAngle = Math::DihedralAngle(positions[a], positions[b], positions[c], positions[d]);
						bend.physicsMaterialIndex = 0;

						desc.dihedralBendConstraints.push_back(bend);
					}
				}

				first = last;
			}

			outDesc = std::move(desc);
			if (outTriangles != nullptr)
				*outTriangles = std::move(triangles);

			return ClothResult::Success;
		}

		ClothResult Build(const std::vector<Math::Vector3>& vertices, const std::vector<uint32_t>& indices,
			SoftbodyDescription& outDesc, float mass = 1.0f, MassDistribution distribution = MassDistribution::Uniform,
			std::vector<uint32_t>* outTriangles = nullptr, bool bendConstraints = true)
		{
			return Build(vertices.data(), (int)vertices.size(), indices.data(), (int)indices.size(), outDesc, mass, distribution, outTriangles, bendConstraints);
		}

	private:
		struct EdgeUse
		{
			uint64_t key;        // (smaller index << 32) | larger index
			uint32_t opposite;   // The triangle's third corner
		};

		std::vector<EdgeUse> edges;   // One per triangle edge

		static uint64_t EdgeKey(uint32_t a, uint32_t b)
		{
			if (a > b)
				std::swap(a, b);

			return ((uint64_t)a << 32) | b;
		}
	};
}
