#include "qtpch.h"
#include "VolumetricSoftbodyBuilder.h"

#include <Quanta/Math/Geometry.h>
#include <Quanta/Utilities/TetrahedralMesh.h>
#include <Quanta/Utilities/SoftbodyUtilities.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>

namespace Quanta
{
	using Math::Vector3;

	namespace
	{
		constexpr uint32_t kNoParticle = SoftbodyBuildOutput::kNoParticle;

		float SignedVolume(const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& d)
		{
			return Math::TetrahedronVolume(a, b, c, d);
		}

		uint64_t EdgeKey(uint32_t a, uint32_t b)
		{
			if (a > b)
				std::swap(a, b);

			return ((uint64_t)a << 32) | b;
		}

		struct EdgeUse
		{
			uint64_t key;
			int material;
		};

		struct Face
		{
			std::array<uint32_t, 3> sorted;   // Ascending, to find the faces two tetrahedra share
			std::array<uint32_t, 3> corners;  // Wound outwards
		};

		VolumetricBuildResult BuildBody(Collections::Span<Vector3> vertices, Collections::Span<uint32_t> tetrahedra, Collections::Span<TetrahedronRange> ranges,
			const std::vector<Utilities::TetrahedralVertexSet>* vertexSets, const VolumetricBuildOptions& options, SoftbodyDescription& outDesc, SoftbodyBuildOutput* output)
		{
			const int vertexCount = vertices.Size();
			const int tetrahedronCount = tetrahedra.Size() / 4;
			if (tetrahedronCount < 1)
				return VolumetricBuildResult::TooFewTetrahedra;

			for (int i = 0; i < tetrahedronCount * 4; i++)
			{
				if (tetrahedra[i] >= (uint32_t)vertexCount)
					return VolumetricBuildResult::IndexOutOfRange;
			}

			// ---- Submeshes: none means one covering everything ----
			std::vector<TetrahedronRange> subMeshes(ranges.begin(), ranges.end());
			if (subMeshes.empty())
				subMeshes.push_back({ 0, tetrahedronCount });

			const int subMeshCount = (int)subMeshes.size();
			std::vector<uint8_t> covered(tetrahedronCount, 0);
			for (const TetrahedronRange& range : subMeshes)
			{
				if (range.first < 0 || range.count < 0 || range.first + range.count > tetrahedronCount)
					return VolumetricBuildResult::InvalidSubMesh;

				for (int t = range.first; t < range.first + range.count; t++)
				{
					if (covered[t]++ != 0)
						return VolumetricBuildResult::InvalidSubMesh;
				}
			}

			const bool perSubMeshMass = options.submeshMasses.Size() != 0;
			if ((perSubMeshMass && options.submeshMasses.Size() != subMeshCount) ||
				(options.submeshMaterials.Size() != 0 && options.submeshMaterials.Size() != subMeshCount))
				return VolumetricBuildResult::OptionCountMismatch;

			if (perSubMeshMass)
			{
				for (const float m : options.submeshMasses)
				{
					if (!(m > 0.0f))
						return VolumetricBuildResult::InvalidMass;
				}
			}
			else if (!(options.mass > 0.0f))
			{
				return VolumetricBuildResult::InvalidMass;
			}

			// ---- Particles: one per used vertex, in vertex order ----
			std::vector<uint32_t> particleOfVertex(vertexCount, kNoParticle);
			for (const TetrahedronRange& range : subMeshes)
			{
				for (int i = range.first * 4; i < (range.first + range.count) * 4; i++)
					particleOfVertex[tetrahedra[i]] = 0;
			}

			std::vector<Vector3> positions;
			for (int v = 0; v < vertexCount; v++)
			{
				if (particleOfVertex[v] != kNoParticle)
				{
					particleOfVertex[v] = (uint32_t)positions.size();
					positions.push_back(vertices[v]);
				}
			}

			// ---- Corners in particle indices. Glue: a vertex's first submesh keeps its particle, later ones get copies ----
			const bool glue = options.connection == SubMeshConnection::Glue && subMeshCount > 1;
			std::vector<int> firstSubMesh(glue ? vertexCount : 0, -1);
			std::unordered_map<uint64_t, uint32_t> copyOf;          // (vertex << 32) | submesh -> particle
			std::vector<std::pair<uint32_t, uint32_t>> copies;      // (vertex, particle)

			std::vector<uint32_t> corners;
			std::vector<int> tetSubMesh;

			for (int s = 0; s < subMeshCount; s++)
			{
				for (int t = subMeshes[s].first; t < subMeshes[s].first + subMeshes[s].count; t++)
				{
					for (int k = 0; k < 4; k++)
					{
						const uint32_t vertex = tetrahedra[t * 4 + k];
						uint32_t particle = particleOfVertex[vertex];

						if (glue)
						{
							if (firstSubMesh[vertex] == -1)
								firstSubMesh[vertex] = s;

							if (firstSubMesh[vertex] != s)
							{
								const auto [it, inserted] = copyOf.try_emplace(((uint64_t)vertex << 32) | (uint32_t)s, (uint32_t)positions.size());
								if (inserted)
								{
									positions.push_back(vertices[vertex]);
									copies.push_back({ vertex, it->second });
								}

								particle = it->second;
							}
						}

						corners.push_back(particle);
					}

					tetSubMesh.push_back(s);
				}
			}

			const uint32_t particleCount = (uint32_t)positions.size();
			const int builtCount = (int)tetSubMesh.size();
			const auto material = [&](int t) { return options.submeshMaterials.Size() != 0 ? options.submeshMaterials[tetSubMesh[t]] : 0; };

			// ---- Rest volumes, fixing inverted tetrahedra ----
			std::vector<float> volumes(builtCount);
			for (int t = 0; t < builtCount; t++)
			{
				uint32_t* c = &corners[t * 4];
				float volume = SignedVolume(positions[c[0]], positions[c[1]], positions[c[2]], positions[c[3]]);
				if (volume < 0.0f && options.fixInvertedTetrahedra)
				{
					std::swap(c[2], c[3]);
					volume = -volume;
				}

				volumes[t] = volume;
			}

			// ---- Mass: per submesh when given, otherwise the whole body as one ----
			const int massGroupCount = perSubMeshMass ? subMeshCount : 1;
			const auto massGroup = [&](int t) { return perSubMeshMass ? tetSubMesh[t] : 0; };

			std::vector<float> groupVolume(massGroupCount, 0.0f);
			std::vector<uint32_t> groupParticles(massGroupCount, 0);
			std::vector<int> stamp(particleCount, -1);

			for (int t = 0; t < builtCount; t++)
			{
				const int g = massGroup(t);
				groupVolume[g] += std::abs(volumes[t]);

				for (int k = 0; k < 4; k++)
				{
					const uint32_t p = corners[t * 4 + k];
					if (stamp[p] != g)
					{
						stamp[p] = g;
						groupParticles[g]++;
					}
				}
			}

			const bool uniform = options.distribution == MassDistribution::Uniform;
			if (uniform)
			{
				for (int g = 0; g < massGroupCount; g++)
				{
					if (groupParticles[g] > 0 && groupVolume[g] <= 0.0f)
						return VolumetricBuildResult::NoVolume;
				}
			}

			std::vector<float> particleMass(particleCount, 0.0f);
			std::fill(stamp.begin(), stamp.end(), -1);

			for (int t = 0; t < builtCount; t++)
			{
				const int g = massGroup(t);
				const float groupMass = perSubMeshMass ? options.submeshMasses[g] : options.mass;
				const uint32_t* c = &corners[t * 4];

				if (uniform)
				{
					// A tetrahedron's mass is shared equally by its corners.
					const float cornerMass = 0.25f * groupMass * std::abs(volumes[t]) / groupVolume[g];
					for (int k = 0; k < 4; k++)
						particleMass[c[k]] += cornerMass;
				}
				else
				{
					// Each particle of the group gets the same share, once.
					for (int k = 0; k < 4; k++)
					{
						if (stamp[c[k]] != g)
						{
							stamp[c[k]] = g;
							particleMass[c[k]] += groupMass / (float)groupParticles[g];
						}
					}
				}
			}

			// ---- Description ----
			outDesc.ClearGeometry();

			// A particle used only by zero-volume tetrahedra has no mass: pin it, with the average mass for if it's unpinned.
			float totalMass = 0.0f;
			int massiveCount = 0;
			for (const float m : particleMass)
			{
				if (m > 0.0f)
				{
					totalMass += m;
					massiveCount++;
				}
			}
			const float averageMass = massiveCount > 0 ? totalMass / (float)massiveCount : 1.0f;

			outDesc.particles.reserve(particleCount);
			for (uint32_t p = 0; p < particleCount; p++)
			{
				const float m = particleMass[p];
				outDesc.particles.push_back(ParticleDescription{ positions[p], m > 0.0f ? m : averageMass, m <= 0.0f });
			}

			if (options.edgeConstraints)
			{
				static constexpr int kEdges[6][2] = { { 0, 1 }, { 0, 2 }, { 0, 3 }, { 1, 2 }, { 1, 3 }, { 2, 3 } };

				std::vector<EdgeUse> edges;
				edges.reserve((size_t)builtCount * 6);
				for (int t = 0; t < builtCount; t++)
				{
					for (const auto& e : kEdges)
						edges.push_back({ EdgeKey(corners[t * 4 + e[0]], corners[t * 4 + e[1]]), material(t) });
				}

				std::sort(edges.begin(), edges.end(), [](const EdgeUse& x, const EdgeUse& y) { return x.key < y.key; });

				for (size_t first = 0; first < edges.size();)
				{
					size_t last = first + 1;
					int edgeMaterial = edges[first].material;
					while (last < edges.size() && edges[last].key == edges[first].key)
						edgeMaterial = std::min(edgeMaterial, edges[last++].material);

					const uint32_t a = (uint32_t)(edges[first].key >> 32);
					const uint32_t b = (uint32_t)(edges[first].key & 0xFFFFFFFFu);
					outDesc.distanceConstraints.push_back({ (int)a, (int)b, Vector3::Distance(positions[a], positions[b]), edgeMaterial });

					first = last;
				}
			}

			for (int t = 0; t < builtCount; t++)
			{
				const uint32_t* c = &corners[t * 4];

				if (options.volumeConstraints)
					outDesc.tetrahedronVolumeConstraints.push_back({ (int)c[0], (int)c[1], (int)c[2], (int)c[3], volumes[t], material(t) });

				if (options.elasticityConstraints && volumes[t] != 0.0f)
				{
					outDesc.tetrahedronElasticityConstraints.push_back(TetrahedronElasticityConstraintDescription::FromRestPositions(
						(int)c[0], (int)c[1], (int)c[2], (int)c[3], positions[c[0]], positions[c[1]], positions[c[2]], positions[c[3]], material(t)));
				}
			}

			// ---- Glue: zero-length constraints between every pair of copies of a vertex ----
			std::sort(copies.begin(), copies.end());

			std::vector<uint32_t> copyGroup;
			for (size_t first = 0; first < copies.size();)
			{
				const uint32_t vertex = copies[first].first;

				copyGroup.assign(1, particleOfVertex[vertex]);
				size_t last = first;
				while (last < copies.size() && copies[last].first == vertex)
					copyGroup.push_back(copies[last++].second);

				for (size_t a = 0; a < copyGroup.size(); a++)
				{
					for (size_t b = a + 1; b < copyGroup.size(); b++)
						outDesc.distanceConstraints.push_back({ (int)copyGroup[a], (int)copyGroup[b], 0.0f, options.glueMaterialIndex });
				}

				first = last;
			}

			// ---- Groups: one per submesh, then one per vertex set ----
			outDesc.particleGroups.resize(subMeshCount);
			for (int t = 0; t < builtCount; t++)
			{
				for (int k = 0; k < 4; k++)
					outDesc.particleGroups[tetSubMesh[t]].particles.push_back(corners[t * 4 + k]);
			}

			if (vertexSets != nullptr)
			{
				for (const Utilities::TetrahedralVertexSet& set : *vertexSets)
				{
					ParticleGroupDescription group;
					for (const uint32_t v : set.vertices)
					{
						if (v >= (uint32_t)vertexCount || particleOfVertex[v] == kNoParticle)
							continue;

						group.particles.push_back(particleOfVertex[v]);

						auto copy = std::lower_bound(copies.begin(), copies.end(), std::make_pair(v, 0u));
						for (; copy != copies.end() && copy->first == v; ++copy)
							group.particles.push_back(copy->second);
					}

					outDesc.particleGroups.push_back(std::move(group));
				}
			}

			for (ParticleGroupDescription& group : outDesc.particleGroups)
			{
				std::sort(group.particles.begin(), group.particles.end());
				group.particles.erase(std::unique(group.particles.begin(), group.particles.end()), group.particles.end());
			}

			// ---- Output ----
			if (output != nullptr)
			{
				output->shapeIndices.clear();
				output->surfaceParticles.clear();

				if (options.surfaceTriangles)
				{
					// Each face wound so its normal points away from the corner it doesn't use, for a positive volume tetrahedron.
					static constexpr int kFaces[4][3] = { { 0, 2, 1 }, { 0, 1, 3 }, { 0, 3, 2 }, { 1, 2, 3 } };

					std::vector<Face> faces;
					faces.reserve((size_t)builtCount * 4);
					for (int t = 0; t < builtCount; t++)
					{
						const uint32_t* c = &corners[t * 4];
						for (const auto& f : kFaces)
						{
							Face face;
							face.corners = { c[f[0]], c[f[1]], c[f[2]] };
							if (volumes[t] < 0.0f)
								std::swap(face.corners[1], face.corners[2]);

							face.sorted = face.corners;
							std::sort(face.sorted.begin(), face.sorted.end());
							faces.push_back(face);
						}
					}

					std::sort(faces.begin(), faces.end(), [](const Face& x, const Face& y) { return x.sorted < y.sorted; });

					// A face only one tetrahedron uses is on the surface.
					for (size_t first = 0; first < faces.size();)
					{
						size_t last = first + 1;
						while (last < faces.size() && faces[last].sorted == faces[first].sorted)
							last++;

						if (last - first == 1)
							output->shapeIndices.insert(output->shapeIndices.end(), faces[first].corners.begin(), faces[first].corners.end());

						first = last;
					}

					Utilities::ComputeTriangleParticles(output->shapeIndices, outDesc.particles.size(), output->surfaceParticles);
				}

				output->particleOfVertex = std::move(particleOfVertex);
			}

			return VolumetricBuildResult::Success;
		}
	}

	VolumetricBuildResult VolumetricSoftbodyBuilder::Build(Collections::Span<Vector3> vertices, Collections::Span<uint32_t> tetrahedra, Collections::Span<TetrahedronRange> subMeshes,
		const VolumetricBuildOptions& options, SoftbodyDescription& outDesc, SoftbodyBuildOutput* output)
	{
		return BuildBody(vertices, tetrahedra, subMeshes, nullptr, options, outDesc, output);
	}

	VolumetricBuildResult VolumetricSoftbodyBuilder::Build(const Utilities::TetrahedralMesh& mesh, const VolumetricBuildOptions& options, SoftbodyDescription& outDesc, SoftbodyBuildOutput* output)
	{
		std::vector<TetrahedronRange> ranges;
		for (const Utilities::TetrahedralSubMesh& subMesh : mesh.subMeshes)
			ranges.push_back({ subMesh.firstTetrahedron, subMesh.tetrahedronCount });

		return BuildBody(mesh.vertices, mesh.tetrahedra, ranges, &mesh.vertexSets, options, outDesc, output);
	}

	VolumetricBuildResult VolumetricSoftbodyBuilder::BuildBox(const Vector3& size, int resolutionX, int resolutionY, int resolutionZ,
		const VolumetricBuildOptions& options, SoftbodyDescription& outDesc, SoftbodyBuildOutput* output)
	{
		if (resolutionX < 1 || resolutionY < 1 || resolutionZ < 1)
			return VolumetricBuildResult::TooFewTetrahedra;

		const auto index = [&](int x, int y, int z) { return (uint32_t)((z * (resolutionY + 1) + y) * (resolutionX + 1) + x); };

		std::vector<Vector3> vertices;
		vertices.reserve((size_t)(resolutionX + 1) * (resolutionY + 1) * (resolutionZ + 1));
		for (int z = 0; z <= resolutionZ; z++)
		{
			for (int y = 0; y <= resolutionY; y++)
			{
				for (int x = 0; x <= resolutionX; x++)
				{
					vertices.push_back(Vector3(
						size.x * ((float)x / (float)resolutionX - 0.5f),
						size.y * ((float)y / (float)resolutionY - 0.5f),
						size.z * ((float)z / (float)resolutionZ - 0.5f)));
				}
			}
		}

		// A cube's corner i is at offset (i & 1, (i >> 1) & 1, (i >> 2) & 1). The 5-tetrahedron split: a middle tetrahedron on 4 alternate corners,
		// and one at each other corner. Neighbouring cubes use the mirrored split, so their shared faces are cut along the same diagonal.
		static constexpr int kEven[5][4] = { { 1, 2, 4, 7 }, { 0, 1, 2, 4 }, { 3, 1, 2, 7 }, { 5, 1, 4, 7 }, { 6, 2, 4, 7 } };
		static constexpr int kOdd[5][4] = { { 0, 3, 5, 6 }, { 1, 0, 3, 5 }, { 2, 0, 3, 6 }, { 4, 0, 5, 6 }, { 7, 3, 5, 6 } };

		std::vector<uint32_t> tetrahedra;
		tetrahedra.reserve((size_t)resolutionX * resolutionY * resolutionZ * 20);

		for (int z = 0; z < resolutionZ; z++)
		{
			for (int y = 0; y < resolutionY; y++)
			{
				for (int x = 0; x < resolutionX; x++)
				{
					uint32_t corner[8];
					for (int i = 0; i < 8; i++)
						corner[i] = index(x + (i & 1), y + ((i >> 1) & 1), z + ((i >> 2) & 1));

					const int (*split)[4] = (x + y + z) % 2 == 0 ? kEven : kOdd;
					for (int t = 0; t < 5; t++)
					{
						uint32_t c[4] = { corner[split[t][0]], corner[split[t][1]], corner[split[t][2]], corner[split[t][3]] };
						if (SignedVolume(vertices[c[0]], vertices[c[1]], vertices[c[2]], vertices[c[3]]) < 0.0f)
							std::swap(c[2], c[3]);

						tetrahedra.insert(tetrahedra.end(), c, c + 4);
					}
				}
			}
		}

		return BuildBody(vertices, tetrahedra, {}, nullptr, options, outDesc, output);
	}
}