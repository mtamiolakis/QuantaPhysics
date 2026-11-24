#pragma once

#include <raylib.h>
#include <raymath.h>
#include <vector>
#include <unordered_map>

namespace QuantaRenderer
{
	// Smooth per-vertex normals from the mesh's triangles. Unnormalised face normals weight big triangles more.
	inline void SmoothShade(Mesh& mesh)
	{
		if (mesh.indices == nullptr)
			return;

		const Vector3* positions = reinterpret_cast<const Vector3*>(mesh.vertices);
		Vector3* normals = reinterpret_cast<Vector3*>(mesh.normals);

		for (int v = 0; v < mesh.vertexCount; v++)
			normals[v] = { 0.0f, 0.0f, 0.0f };

		for (int t = 0; t < mesh.triangleCount; t++)
		{
			const unsigned short a = mesh.indices[3 * t], b = mesh.indices[3 * t + 1], c = mesh.indices[3 * t + 2];
			const Vector3 face = Vector3CrossProduct(Vector3Subtract(positions[b], positions[a]), Vector3Subtract(positions[c], positions[a]));

			normals[a] = Vector3Add(normals[a], face);
			normals[b] = Vector3Add(normals[b], face);
			normals[c] = Vector3Add(normals[c], face);
		}

		for (int v = 0; v < mesh.vertexCount; v++)
			normals[v] = Vector3Normalize(normals[v]);
	}

	// Rebuilds a raylib mesh with shared, indexed vertices: the importer's copies of the same file vertex are
	// bit-identical, so they're merged exactly. Keeps the mesh as it is if it would exceed 16-bit indices.
	inline void WeldMeshVertices(Mesh& mesh)
	{
		struct Key
		{
			float v[5];   // x, y, z, u, v
			bool operator==(const Key& other) const { return std::memcmp(v, other.v, sizeof(v)) == 0; }
		};
		struct Hash
		{
			size_t operator()(const Key& key) const
			{
				const unsigned char* bytes = reinterpret_cast<const unsigned char*>(&key);
				size_t hash = 1469598103934665603ull;
				for (size_t i = 0; i < sizeof(Key); i++)
					hash = (hash ^ bytes[i]) * 1099511628211ull;
				return hash;
			}
		};

		const int cornerCount = mesh.indices ? mesh.triangleCount * 3 : mesh.vertexCount;

		std::unordered_map<Key, unsigned short, Hash> lookup;
		std::vector<float> vertices, texcoords;
		std::vector<unsigned short> indices;
		indices.reserve(cornerCount);

		for (int corner = 0; corner < cornerCount; corner++)
		{
			const int i = mesh.indices ? mesh.indices[corner] : corner;

			Key key = {};
			key.v[0] = mesh.vertices[3 * i];
			key.v[1] = mesh.vertices[3 * i + 1];
			key.v[2] = mesh.vertices[3 * i + 2];
			key.v[3] = mesh.texcoords ? mesh.texcoords[2 * i] : 0.0f;
			key.v[4] = mesh.texcoords ? mesh.texcoords[2 * i + 1] : 0.0f;

			const size_t vertexCount = vertices.size() / 3;
			if (vertexCount > 65535)
			{
				TraceLog(LOG_WARNING, "Mesh too large for 16-bit indices: left unwelded");
				return;
			}

			const auto [it, isNew] = lookup.try_emplace(key, (unsigned short)vertexCount);
			if (isNew)
			{
				vertices.insert(vertices.end(), { key.v[0], key.v[1], key.v[2] });
				texcoords.insert(texcoords.end(), { key.v[3], key.v[4] });
			}
			indices.push_back(it->second);
		}


		// Replace the mesh: free raylib's copy (CPU and GPU), then build the welded one with MemAlloc,
		// so a later UnloadMesh / UnloadModel frees it correctly.
		UnloadMesh(mesh);
		mesh = {};

		mesh.vertexCount = (int)(vertices.size() / 3);
		mesh.triangleCount = (int)(indices.size() / 3);

		mesh.vertices = (float*)MemAlloc((unsigned int)(vertices.size() * sizeof(float)));
		mesh.texcoords = (float*)MemAlloc((unsigned int)(texcoords.size() * sizeof(float)));
		mesh.normals = (float*)MemAlloc((unsigned int)(vertices.size() * sizeof(float)));
		mesh.indices = (unsigned short*)MemAlloc((unsigned int)(indices.size() * sizeof(unsigned short)));

		std::memcpy(mesh.vertices, vertices.data(), vertices.size() * sizeof(float));
		std::memcpy(mesh.texcoords, texcoords.data(), texcoords.size() * sizeof(float));
		std::memcpy(mesh.indices, indices.data(), indices.size() * sizeof(unsigned short));

		SmoothShade(mesh);
		UploadMesh(&mesh, true);   // dynamic: positions and normals are updated every frame
	}

	// Applies a uniform scale to the mesh vertices, around the mesh origin.
	inline void ScaleMesh(Mesh& mesh, const float scale)
	{
		if (mesh.vertices == nullptr || mesh.vertexCount <= 0)
			return;

		const int componentCount = mesh.vertexCount * 3;
		for (int i = 0; i < componentCount; i++)
			mesh.vertices[i] *= scale;

		// Position buffer is index 0; only update it if the mesh was uploaded
		if (mesh.vboId != nullptr && mesh.vboId[0] != 0)
			UpdateMeshBuffer(mesh, 0, mesh.vertices, componentCount * (int)sizeof(float), 0);
	}
}