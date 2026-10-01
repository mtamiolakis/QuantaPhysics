#include <qtpch.h>

#include "TetrahedralMesh.h"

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
		assert(count >= 0);

		subMeshDescriptors.resize(count, { 0, 0 });
	}

	void TetrahedralMesh::SetSubMesh(int index, const TetrahedralSubMeshDescriptor& desc)
	{
		assert(index < subMeshDescriptors.size());

		subMeshDescriptors[index] = desc;
	}

	inline const TetrahedralSubMeshDescriptor& TetrahedralMesh::GetSubMesh(int index) const
	{
		assert(index < subMeshDescriptors.size());

		return subMeshDescriptors[index];
	}

	bool ImportTetrahedralMeshFromMshFile(const std::string& filePath, const MshImportOptions& options, TetrahedralMesh& outMesh, std::string* outError)
	{
		// Stores the error message (if requested) and returns false
		auto fail = [&](const std::string& message) -> bool
			{
				if (outError != nullptr)
					*outError = message;
				return false;
			};

		std::ifstream file(filePath);
		if (!file.is_open())
			return fail("Could not open file: " + filePath);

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

					vertices.emplace_back((float)(x), (float)(y), (float)(z));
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
		// Create Particles
		float particleInvMass = 1.0f / tetMesh.VertexCount();

		for (int i = 0; i < tetMesh.VertexCount(); i++)
		{
			outSoftbody.particles.push_back(ParticleDescription{ tetMesh.vertices[i], particleInvMass });
		}

		// Create Distance Constraints

		// Create Volume Constraints

		return true;
	}
}