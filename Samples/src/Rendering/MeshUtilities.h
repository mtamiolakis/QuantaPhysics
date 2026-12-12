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

	// A tube of 'radius' along a centripetal Catmull-Rom curve through the points: 'sides' vertices around, 'ringsPerSegment' rings
	// per segment. A closed tube joins the last point to the first. An open one gets flat end caps.
	// Texture coordinates: u around, v along the length in metres (they wrap at the seams). Uploaded as dynamic.
	inline Mesh GenMeshTube(const Quanta::Math::Vector3* points, int pointCount, bool closed, float radius, int sides, int ringsPerSegment)
	{
		using QVector3 = Quanta::Math::Vector3;

		Mesh mesh = {};
		if (pointCount < (closed ? 3 : 2) || sides < 3 || ringsPerSegment < 1)
			return mesh;

		// The curve through the points; a closed one comes back to the first.
		std::vector<Quanta::Utilities::CatmullRomSegment> curve;
		Quanta::Utilities::BuildCatmullRomCurve([&](size_t i) -> const QVector3& { return points[i % pointCount]; },
			closed ? pointCount + 1 : pointCount, closed, curve);

		const int segmentCount = (int)curve.size();
		const int ringCount = segmentCount * ringsPerSegment + (closed ? 0 : 1);
		const int vertexCount = ringCount * sides + (closed ? 0 : 2);
		if (vertexCount > 65535)
		{
			TraceLog(LOG_WARNING, "Tube too large for 16-bit indices");
			return mesh;
		}

		const auto anyPerpendicular = [](const QVector3& t)
			{
				const QVector3 pick = std::abs(t.x) < 0.9f ? QVector3(1.0f, 0.0f, 0.0f) : QVector3(0.0f, 1.0f, 0.0f);
				return QVector3::Cross(t, pick).Normalized();
			};
		const auto perpendicularPart = [&](const QVector3& v, const QVector3& t)
			{
				const QVector3 n = (v - QVector3::Dot(v, t) * t).NormalizedSafe();
				return n.LengthSqr() > 0.0f ? n : anyPerpendicular(t);
			};

		// Ring centers, tangents and lengths along the curve.
		std::vector<QVector3> centers(ringCount), tangents(ringCount), normals(ringCount);
		std::vector<float> lengths(ringCount);
		for (int r = 0; r < ringCount; r++)
		{
			const int s = std::min(r / ringsPerSegment, segmentCount - 1);
			const float u = (float)(r - s * ringsPerSegment) / ringsPerSegment;

			centers[r] = curve[s].Point(u);
			const QVector3 tangent = curve[s].Derivative(u).NormalizedSafe();
			tangents[r] = tangent.LengthSqr() > 0.0f ? tangent : (r > 0 ? tangents[r - 1] : (points[1] - points[0]).NormalizedSafe());
			lengths[r] = r > 0 ? lengths[r - 1] + (centers[r] - centers[r - 1]).Length() : 0.0f;
		}

		// Normals carried from ring to ring: the rings are close, so projecting is enough.
		normals[0] = anyPerpendicular(tangents[0]);
		for (int r = 1; r < ringCount; r++)
			normals[r] = perpendicularPart(normals[r - 1], tangents[r]);

		// A closed tube comes back turned about the tangent: spread that turn along it by length.
		if (closed)
		{
			const QVector3 back = perpendicularPart(normals[ringCount - 1], tangents[0]);
			const float twist = std::atan2(QVector3::Dot(QVector3::Cross(back, normals[0]), tangents[0]), QVector3::Dot(back, normals[0]));
			const float total = lengths[ringCount - 1] + (centers[0] - centers[ringCount - 1]).Length();
			for (int r = 1; r < ringCount; r++)
			{
				const float angle = twist * lengths[r] / total;
				normals[r] = std::cos(angle) * normals[r] + std::sin(angle) * QVector3::Cross(tangents[r], normals[r]);
			}
		}

		// Raylib frees these with its own allocator when the mesh is unloaded.
		const int triangleCount = (closed ? ringCount : ringCount - 1) * sides * 2 + (closed ? 0 : 2 * sides);
		mesh.vertexCount = vertexCount;
		mesh.triangleCount = triangleCount;
		mesh.vertices = (float*)MemAlloc(vertexCount * 3 * sizeof(float));
		mesh.normals = (float*)MemAlloc(vertexCount * 3 * sizeof(float));
		mesh.texcoords = (float*)MemAlloc(vertexCount * 2 * sizeof(float));
		mesh.indices = (unsigned short*)MemAlloc(triangleCount * 3 * sizeof(unsigned short));

		QVector3* positions = reinterpret_cast<QVector3*>(mesh.vertices);
		for (int r = 0; r < ringCount; r++)
		{
			const QVector3 binormal = QVector3::Cross(tangents[r], normals[r]);
			for (int j = 0; j < sides; j++)
			{
				const float angle = 2.0f * PI * j / sides;
				const int v = r * sides + j;
				positions[v] = centers[r] + radius * (std::cos(angle) * normals[r] + std::sin(angle) * binormal);
				mesh.texcoords[2 * v] = (float)j / sides;
				mesh.texcoords[2 * v + 1] = lengths[r];
			}
		}

		int index = 0;
		const auto triangle = [&](int a, int b, int c)
			{
				mesh.indices[index++] = (unsigned short)a;
				mesh.indices[index++] = (unsigned short)b;
				mesh.indices[index++] = (unsigned short)c;
			};

		// The sides, wound counter-clockwise seen from outside.
		for (int r = 0; r < (closed ? ringCount : ringCount - 1); r++)
		{
			const int next = (r + 1) % ringCount;
			for (int j = 0; j < sides; j++)
			{
				const int a = r * sides + j, b = r * sides + (j + 1) % sides;
				const int c = next * sides + j, d = next * sides + (j + 1) % sides;
				triangle(a, b, c);
				triangle(b, d, c);
			}
		}

		// Flat end caps, facing away from the tube.
		if (!closed)
		{
			const int start = ringCount * sides, end = start + 1;
			positions[start] = centers[0];
			positions[end] = centers[ringCount - 1];
			mesh.texcoords[2 * start] = mesh.texcoords[2 * end] = 0.5f;
			mesh.texcoords[2 * start + 1] = 0.0f;
			mesh.texcoords[2 * end + 1] = lengths[ringCount - 1];

			const int last = (ringCount - 1) * sides;
			for (int j = 0; j < sides; j++)
			{
				triangle(start, (j + 1) % sides, j);
				triangle(end, last + j, last + (j + 1) % sides);
			}
		}

		SmoothShade(mesh);
		UploadMesh(&mesh, true);   // Dynamic: positions and normals are updated every frame
		return mesh;
	}
}