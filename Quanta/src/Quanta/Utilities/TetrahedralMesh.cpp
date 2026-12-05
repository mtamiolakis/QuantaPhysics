#include <qtpch.h>
#include <Quanta/Diagnostics/Assert.h>
#include <Quanta/Diagnostics/Log.h>

#include "TetrahedralMesh.h"

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>

namespace Quanta::Utilities
{
	size_t TetrahedralMesh::VertexCount() const
	{
		return vertices.size();
	}

	size_t TetrahedralMesh::TetrahedraCount() const
	{
		return tetrahedra.size() / 4;
	}

	size_t TetrahedralMesh::SubMeshCount() const
	{
		return subMeshDescriptors.size();
	}

	void TetrahedralMesh::SetSubMeshCount(int count)
	{
		QT_ASSERT(count >= 0, "The submesh count can't be negative");

		subMeshDescriptors.resize(count, { 0, 0 });
	}

	void TetrahedralMesh::SetSubMesh(int index, const TetrahedralSubMeshDescriptor& desc)
	{
		QT_ASSERT(index < subMeshDescriptors.size(), "Submesh index out of range");

		subMeshDescriptors[index] = desc;
	}

	const TetrahedralSubMeshDescriptor& TetrahedralMesh::GetSubMesh(int index) const
	{
		QT_ASSERT(index < subMeshDescriptors.size(), "Submesh index out of range");

		return subMeshDescriptors[index];
	}

	bool ImportTetrahedralMeshFromMshFile(const std::string& filePath, const MshImportOptions& options, TetrahedralMesh& outMesh, std::string* outError)
	{
		// Stores the error message (if requested) and returns false
		auto fail = [&](const std::string& message) -> bool
			{
				QT_LOG_ERROR("Tetrahedral mesh import (%s): %s", filePath.c_str(), message.c_str());
				if (outError != nullptr)
					*outError = message;
				return false;
			};

		std::ifstream file(filePath);
		if (!file.is_open())
			return fail("Could not open file: " + filePath);

		// Scale applied to every vertex position.
		const double scale = (double)options.scaleFactor;

		std::vector<Math::Vector3> vertices;
		std::unordered_map<long long, int> nodeIdToIndex;   // file node ID -> index in vertices
		std::vector<TetrahedronData> tets;

		bool hasFormat = false, hasNodes = false, hasElements = false;

		std::string line;
		size_t lineNumber = 0;

		// Reads one line, without trailing whitespace (handles Windows "\r\n" files)
		auto readLine = [&]() -> bool
			{
				if (!std::getline(file, line))
					return false;
				lineNumber++;
				while (!line.empty() && std::isspace((unsigned char)line.back()))
					line.pop_back();
				return true;
			};

		auto failAtLine = [&](const std::string& message) -> bool
			{
				return fail(message + " (line " + std::to_string(lineNumber) + ")");
			};

		// Numbers always use '.' as decimal separator, whatever the global locale is
		std::istringstream tokens;
		tokens.imbue(std::locale::classic());
		auto tokenize = [&]() { tokens.clear(); tokens.str(line); };

		while (readLine())
		{
			if (line == "$MeshFormat")
			{
				double version = 0.0;
				int fileType = -1, dataSize = 0;

				if (!readLine())
					return failAtLine("Unexpected end of file in $MeshFormat");
				tokenize();
				if (!(tokens >> version >> fileType >> dataSize))
					return failAtLine("Malformed $MeshFormat section");

				// We only support v2.x for now.
				if (version < 2.0 || version >= 3.0)
					return failAtLine("Unsupported mesh format version " + std::to_string(version) + ", only 2.x is supported");
				if (fileType != 0)
					return failAtLine("Binary .msh files are not supported");

				hasFormat = true;
			}
			else if (line == "$Nodes")
			{
				long long nodeCount = -1;

				if (!readLine())
					return failAtLine("Unexpected end of file in $Nodes");
				tokenize();
				if (!(tokens >> nodeCount) || nodeCount < 0)
					return failAtLine("Malformed node count");

				vertices.reserve((size_t)nodeCount);
				nodeIdToIndex.reserve((size_t)nodeCount);

				for (long long i = 0; i < nodeCount; i++)
				{
					long long id = 0;
					double x = 0.0, y = 0.0, z = 0.0;

					if (!readLine())
						return failAtLine("Unexpected end of file in $Nodes");
					tokenize();
					if (!(tokens >> id >> x >> y >> z))
						return failAtLine("Failed to parse node");

					if (!nodeIdToIndex.emplace(id, (int)vertices.size()).second)
						return failAtLine("Duplicate node id " + std::to_string(id));

					//vertices.emplace_back((float)(x), (float)(y), (float)(z));
					vertices.emplace_back((float)(x * scale), (float)(y * scale), (float)(z * scale));
				}

				hasNodes = true;
			}
			else if (line == "$Elements")
			{
				long long elementCount = -1;

				if (!readLine())
					return failAtLine("Unexpected end of file in $Elements");
				tokenize();
				if (!(tokens >> elementCount) || elementCount < 0)
					return failAtLine("Malformed element count");

				for (long long i = 0; i < elementCount; i++)
				{
					long long id = 0;
					int elementType = 0, numberOfTags = 0;

					if (!readLine())
						return failAtLine("Unexpected end of file in $Elements");
					tokenize();
					if (!(tokens >> id >> elementType >> numberOfTags) || numberOfTags < 0)
						return failAtLine("Failed to parse element");

					// Points, lines, triangles etc. are expected in the file, just not used
					if (elementType != kMshTetrahedronType)
						continue;

					// Tags: [physical entity, elementary entity, partitions...]; there may be any number of them
					TetrahedronData tet;
					for (int t = 0; t < numberOfTags; t++)
					{
						int tag = 0;
						if (!(tokens >> tag))
							return failAtLine("Failed to parse element tags");
						if (t == 1)
							tet.elementaryEntity = tag;
					}

					if (!(tokens >> tet.nodeIds[0] >> tet.nodeIds[1] >> tet.nodeIds[2] >> tet.nodeIds[3]))
						return failAtLine("Tetrahedron with fewer than 4 nodes");

					tets.push_back(tet);
				}

				hasElements = true;
			}
			// Everything else ($PhysicalNames, $NodeData, $End... lines) is ignored
		}

		if (!hasFormat)   return fail("Missing $MeshFormat section, not a .msh file?");
		if (!hasNodes)    return fail("Could not find the $Nodes section");
		if (!hasElements) return fail("Could not find the $Elements section");
		if (tets.empty()) return fail("The file contains no tetrahedra");

		// Group tetrahedra by elementary entity (ascending). Stable, so file order is kept inside each submesh.
		if (options.importSubMeshes)
		{
			std::stable_sort(tets.begin(), tets.end(), [](const TetrahedronData& a, const TetrahedronData& b)
				{
					return a.elementaryEntity < b.elementaryEntity;
				});
		}

		std::vector<int> indices;
		indices.reserve(tets.size() * 4);

		std::vector<TetrahedralSubMeshDescriptor> subMeshes;

		for (const TetrahedronData& tet : tets)
		{
			// Node IDs in the file don't have to be 1..N, so look every one up
			int verts[4];
			for (int v = 0; v < 4; v++)
			{
				auto it = nodeIdToIndex.find(tet.nodeIds[v]);
				if (it == nodeIdToIndex.end())
					return fail("A tetrahedron references unknown node id " + std::to_string(tet.nodeIds[v]));
				verts[v] = it->second;
			}

			if (options.flipWinding)
				std::swap(verts[1], verts[2]);

			// Start a new submesh when the entity changes (or once, when submeshes are not imported)
			const bool startSubMesh = subMeshes.empty() ||
				(options.importSubMeshes && tet.elementaryEntity != (&tet - 1)->elementaryEntity);
			if (startSubMesh)
				subMeshes.push_back({ (int)indices.size(), 0 });

			indices.insert(indices.end(), verts, verts + 4);
			subMeshes.back().indexCount += 4;
		}

		// Only touch the output once everything succeeded
		TetrahedralMesh mesh;
		mesh.vertices = std::move(vertices);
		mesh.tetrahedra = std::move(indices);
		mesh.SetSubMeshCount((int)subMeshes.size());
		for (int i = 0; i < (int)subMeshes.size(); i++)
			mesh.SetSubMesh(i, subMeshes[i]);

		outMesh = std::move(mesh);
		return true;
	}

	
	bool ConvertTetrahedralMeshToSoftbody(const TetrahedralMesh& tetMesh, SoftbodyDescription& outSoftbody, const SoftbodyConversionOptions& options)
	{
		QT_ASSERT(tetMesh.SubMeshCount() == options.massPerSubmesh.size(), "massPerSubmesh needs one mass per submesh");

		using MassDistribution = SoftbodyConversionOptions::MassDistribution;
		using SubMeshConnection = SoftbodyConversionOptions::SubMeshConnection;

		const std::vector<Math::Vector3>& vertices = tetMesh.vertices;
		const std::vector<int>& indices = tetMesh.tetrahedra;

		const size_t vertexCount = vertices.size();
		const size_t indexCount = indices.size();

		if (vertexCount == 0 || indexCount == 0 || indexCount % 4 != 0)
		{
			QT_LOG_ERROR("Tetrahedral mesh conversion: needs vertices and 4 indices per tetrahedron (has %zu vertices, %zu indices)", vertexCount, indexCount);
			return false;
		}

		// Every tetrahedron index must reference an existing vertex.
		for (int index : indices)
		{
			if (index < 0 || (size_t)index >= vertexCount)
			{
				QT_LOG_ERROR("Tetrahedral mesh conversion: a tetrahedron uses vertex %d, but the mesh has %zu vertices", index, vertexCount);
				return false;
			}
		}

		// ---- Submeshes: a mesh without any is treated as one submesh covering everything ----
		std::vector<TetrahedralSubMeshDescriptor> subMeshes;
		if (tetMesh.SubMeshCount() == 0)
		{
			subMeshes.push_back({ 0, (int)indexCount });
		}
		else
		{
			for (size_t s = 0; s < tetMesh.SubMeshCount(); s++)
				subMeshes.push_back(tetMesh.GetSubMesh((int)s));
		}

		for (const TetrahedralSubMeshDescriptor& subMesh : subMeshes)
		{
			if (subMesh.indexStart < 0 || subMesh.indexCount < 0 ||
				subMesh.indexStart % 4 != 0 || subMesh.indexCount % 4 != 0 ||
				(size_t)subMesh.indexStart + (size_t)subMesh.indexCount > indexCount)
			{
				QT_LOG_ERROR("Tetrahedral mesh conversion: a submesh range (start %d, count %d) is negative, not a multiple of 4, or past the %zu indices", subMesh.indexStart, subMesh.indexCount, indexCount);
				return false;
			}
		}

		const int subMeshCount = (int)subMeshes.size();
		const bool glue = options.subMeshConnection == SubMeshConnection::Glue && subMeshCount > 1;

		// ---- Mass of every submesh ----
		std::vector<float> subMeshMass(subMeshCount);
		for (int s = 0; s < subMeshCount; s++)
		{
			if ((size_t)s < options.massPerSubmesh.size())
				subMeshMass[s] = options.massPerSubmesh[s];

			if (subMeshMass[s] <= 0.0f)
			{
				QT_LOG_ERROR("Tetrahedral mesh conversion: submesh %d has mass %f, it must be positive (set massPerSubmesh)", s, subMeshMass[s]);
				return false;
			}
		}

		// ---- Particles: which particle does every tetrahedron corner use? ----
		// Weld: one particle per vertex, particle index = vertex index.
		// Glue: a vertex used by several submeshes gets one particle per submesh.
		//       The first submesh keeps the original index, the others get copies appended at the end.
		std::vector<Math::Vector3> particlePositions = vertices;
		std::vector<int> cornerParticle = indices;

		struct VertexCopy { int vertex; int particle; };
		std::vector<VertexCopy> vertexCopies;

		if (glue)
		{
			std::vector<int> vertexOwner(vertexCount, -1);     // first submesh that uses the vertex
			std::unordered_map<uint64_t, int> copyOf;          // (vertex, submesh) -> particle

			for (int s = 0; s < subMeshCount; s++)
			{
				const int end = subMeshes[s].indexStart + subMeshes[s].indexCount;
				for (int i = subMeshes[s].indexStart; i < end; i++)
				{
					const int vertex = indices[i];

					if (vertexOwner[vertex] == -1)
						vertexOwner[vertex] = s;
					if (vertexOwner[vertex] == s)
						continue;                               // the owner uses the original particle

					const uint64_t key = ((uint64_t)vertex << 32) | (uint32_t)s;
					auto [it, inserted] = copyOf.try_emplace(key, (int)particlePositions.size());
					if (inserted)
					{
						particlePositions.push_back(vertices[vertex]);
						vertexCopies.push_back({ vertex, it->second });
					}

					cornerParticle[i] = it->second;
				}
			}
		}

		const size_t particleCount = particlePositions.size();

		// ---- Per submesh: tetrahedron volumes, total volume, number of particles it uses ----
		// Signed volume = dot(cross(p1 - p0, p2 - p0), p3 - p0) / 6
		auto signedVolume = [&](const int* p) -> float
			{
				const Math::Vector3& p0 = particlePositions[p[0]];
				const Math::Vector3& p1 = particlePositions[p[1]];
				const Math::Vector3& p2 = particlePositions[p[2]];
				const Math::Vector3& p3 = particlePositions[p[3]];

				const float e1x = p1.x - p0.x, e1y = p1.y - p0.y, e1z = p1.z - p0.z;
				const float e2x = p2.x - p0.x, e2y = p2.y - p0.y, e2z = p2.z - p0.z;
				const float e3x = p3.x - p0.x, e3y = p3.y - p0.y, e3z = p3.z - p0.z;

				const float crossX = e1y * e2z - e1z * e2y;
				const float crossY = e1z * e2x - e1x * e2z;
				const float crossZ = e1x * e2y - e1y * e2x;

				return (crossX * e3x + crossY * e3y + crossZ * e3z) / 6.0f;
			};

		std::vector<float> tetVolume(indexCount / 4, 0.0f);
		std::vector<float> subMeshVolume(subMeshCount, 0.0f);
		std::vector<int> subMeshParticleCount(subMeshCount, 0);

		// particleStamp[p] == id means particle p was already seen in the pass with that id.
		// Used to visit each particle of a submesh only once, without clearing between submeshes.
		std::vector<int> particleStamp(particleCount, -1);

		for (int s = 0; s < subMeshCount; s++)
		{
			const int end = subMeshes[s].indexStart + subMeshes[s].indexCount;
			for (int t = subMeshes[s].indexStart; t < end; t += 4)
			{
				const float volume = Math::TetrahedronVolume(
					particlePositions[cornerParticle[t]],
					particlePositions[cornerParticle[t + 1]],
					particlePositions[cornerParticle[t + 2]],
					particlePositions[cornerParticle[t + 3]]);
				tetVolume[t / 4] = volume;
				subMeshVolume[s] += std::abs(volume);

				for (int corner = 0; corner < 4; corner++)
				{
					const int particle = cornerParticle[t + corner];
					if (particleStamp[particle] != s)
					{
						particleStamp[particle] = s;
						subMeshParticleCount[s]++;
					}
				}
			}
		}

		// ---- Mass each submesh hands out ----
		// ParticleBased: the same mass to each of its particles.
		// Uniform: by volume, with a constant density inside the submesh.
		const bool uniformMass = options.massDistribution == MassDistribution::Uniform;

		std::vector<float> subMeshParticleMass(subMeshCount, 0.0f);
		std::vector<float> subMeshDensity(subMeshCount, 0.0f);

		for (int s = 0; s < subMeshCount; s++)
		{
			if (subMeshes[s].indexCount == 0)
				continue;                                       // empty submesh, nothing to distribute

			if (uniformMass)
			{
				if (subMeshVolume[s] <= 0.0f)
				{
					QT_LOG_ERROR("Tetrahedral mesh conversion: submesh %d has no volume, so its mass can't be spread by volume", s);
					return false;
				}
				subMeshDensity[s] = subMeshMass[s] / subMeshVolume[s];
			}
			else
			{
				subMeshParticleMass[s] = subMeshMass[s] / (float)subMeshParticleCount[s];
			}
		}

		// ---- Constraints ----
		outSoftbody.particles.clear();
		outSoftbody.distanceConstraints.clear();
		outSoftbody.tetrahedronVolumeConstraints.clear();
		outSoftbody.physicsMaterials.clear();

		const size_t tetCount = indexCount / 4;
		outSoftbody.distanceConstraints.reserve(tetCount * 2);
		outSoftbody.tetrahedronVolumeConstraints.reserve(tetCount);
		outSoftbody.physicsMaterials.reserve((size_t)subMeshCount + 1);

		// Edges that already have a distance constraint.
		// Key = (smaller particle index << 32) | larger particle index, so a-b and b-a are the same edge.
		std::unordered_set<uint64_t> createdEdges;
		createdEdges.reserve(tetCount * 2);

		// The 6 edges of a tetrahedron, as pairs of its 4 corners.
		static const int kTetEdges[6][2] = { {0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3} };

		std::vector<float> particleMass(particleCount, 0.0f);

		for (int s = 0; s < subMeshCount; s++)
		{
			// A new physics material for each submesh (material index = submesh index).
			const int materialIndex = (int)outSoftbody.physicsMaterials.size();
			outSoftbody.physicsMaterials.push_back(SoftPhysicsMaterialDescription::Default());

			// Stamp for "this particle already received this submesh's particle-based mass".
			// Offset so it can't be confused with the stamps of the counting pass above.
			const int massStamp = subMeshCount + s;

			const int end = subMeshes[s].indexStart + subMeshes[s].indexCount;
			for (int t = subMeshes[s].indexStart; t < end; t += 4)
			{
				const int* tet = &cornerParticle[t];

				// Distance constraints: one per unique edge.
				for (const auto& edge : kTetEdges)
				{
					const uint32_t a = (uint32_t)std::min(tet[edge[0]], tet[edge[1]]);
					const uint32_t b = (uint32_t)std::max(tet[edge[0]], tet[edge[1]]);

					const uint64_t key = ((uint64_t)a << 32) | b;
					if (!createdEdges.insert(key).second)
						continue;

					DistanceConstraintDescription distance;
					distance.particleAIndex = (int)a;
					distance.particleBIndex = (int)b;
					distance.restDistance = Math::Vector3::Distance(particlePositions[a], particlePositions[b]);
					distance.physicsMaterialIndex = materialIndex;

					outSoftbody.distanceConstraints.push_back(distance);
				}

				// Volume constraint: one per tetrahedron.
				TetrahedronVolumeConstraintDescription volume;
				volume.particleAIndex = tet[0];
				volume.particleBIndex = tet[1];
				volume.particleCIndex = tet[2];
				volume.particleDIndex = tet[3];
				volume.restVolume = tetVolume[t / 4];
				volume.physicsMaterialIndex = materialIndex;

				outSoftbody.tetrahedronVolumeConstraints.push_back(volume);

				// Mass
				if (uniformMass)
				{
					// A tetrahedron's mass is shared equally by its 4 corners.
					const float cornerMass = subMeshDensity[s] * std::abs(tetVolume[t / 4]) * 0.25f;
					particleMass[tet[0]] += cornerMass;
					particleMass[tet[1]] += cornerMass;
					particleMass[tet[2]] += cornerMass;
					particleMass[tet[3]] += cornerMass;
				}
				else
				{
					// Each particle of the submesh receives the same share, once.
					for (int corner = 0; corner < 4; corner++)
					{
						const int particle = tet[corner];
						if (particleStamp[particle] != massStamp)
						{
							particleStamp[particle] = massStamp;
							particleMass[particle] += subMeshParticleMass[s];
						}
					}
				}
			}
		}

		// ---- Glue: connect the copies of every duplicated vertex with 0-length distance constraints ----
		if (!vertexCopies.empty())
		{
			// One material shared by all glue constraints, stored after the submesh materials.
			const int glueMaterialIndex = (int)outSoftbody.physicsMaterials.size();
			outSoftbody.physicsMaterials.push_back(SoftPhysicsMaterialDescription::Default());

			// Group the copies of the same vertex together.
			std::stable_sort(vertexCopies.begin(), vertexCopies.end(), [](const VertexCopy& a, const VertexCopy& b)
				{
					return a.vertex < b.vertex;
				});

			std::vector<int> group;   // all particles created from one vertex
			for (size_t i = 0; i < vertexCopies.size();)
			{
				const int vertex = vertexCopies[i].vertex;

				group.clear();
				group.push_back(vertex);                                   // the original particle
				for (; i < vertexCopies.size() && vertexCopies[i].vertex == vertex; i++)
					group.push_back(vertexCopies[i].particle);

				// Every pair gets its own constraint, so each submesh pair can be separated independently.
				for (size_t a = 0; a < group.size(); a++)
				{
					for (size_t b = a + 1; b < group.size(); b++)
					{
						DistanceConstraintDescription glueConstraint;
						glueConstraint.particleAIndex = group[a];
						glueConstraint.particleBIndex = group[b];
						glueConstraint.restDistance = 0.0f;
						glueConstraint.physicsMaterialIndex = glueMaterialIndex;

						outSoftbody.distanceConstraints.push_back(glueConstraint);
					}
				}
			}
		}

		// ---- Create Particles ----
		outSoftbody.particles.reserve(particleCount);
		for (size_t i = 0; i < particleCount; i++)
		{
			// A particle that no tetrahedron uses has no mass: inverse mass 0 keeps it fixed.
			const float inverseMass = particleMass[i] > 0.0f ? 1.0f / particleMass[i] : 0.0f;

			outSoftbody.particles.push_back(ParticleDescription{ particlePositions[i], inverseMass });
		}

		return true;
	}
}