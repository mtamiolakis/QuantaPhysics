#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Shapes/ShapeType.h>

#include <vector>
#include <unordered_map>
#include <utility>
#include <cmath>
#include <cstdint>

namespace Quanta
{
	// A static mesh of triangles, for level geometry. Collides one-sided: front faces are counter-clockwise seen from outside.
	struct TriangleMeshDescription
	{
		static constexpr ShapeType Type = ShapeType::TriangleMesh;

		// The mesh vertices.
		std::vector<Math::Vector3> vertices;

		// Triangle indices, counter-clockwise winding.
		std::vector<uint32_t> indices;

		// Edges that bend more than this ANGLE between their two triangles are active, meaning that they push along their own normal.
		// Flatter or concave edges push along the face instead, so bodies slide over them without catching.
		float activeEdgeAngle = 8.0f * Math::kDegToRad;

		TriangleMeshDescription() = default;

		// Creates a mesh description with the given vertices and indices.
		// Optionally welds vertices closer than the weldDistance, if weldVertices is true.
		TriangleMeshDescription(std::vector<Math::Vector3> vertices, std::vector<uint32_t> indices,
			bool weldVertices = true, float weldDistance = 1e-5f)
			: vertices(std::move(vertices)), indices(std::move(indices))
		{
			if (weldVertices)
				Weld(weldDistance);
		}

		// Merges vertices closer than 'distance'.
		// Returns how many were merged.
		int Weld(float distance = 1e-5)
		{
			using Math::Vector3;

			if (distance <= 0.0f || vertices.empty())
				return 0;

			const float inverseCell = 1.0f / distance;
			const float distanceSqr = distance * distance;

			// 21 bits per axis. Far cells wrap onto the same key: that only costs a few more distance checks.
			auto cellKey = [](int64_t x, int64_t y, int64_t z)
				{
					return ((uint64_t)(x & 0x1FFFFF) << 42) | ((uint64_t)(y & 0x1FFFFF) << 21) | (uint64_t)(z & 0x1FFFFF);
				};

			std::unordered_map<uint64_t, std::vector<uint32_t>> cells;   // The kept vertices in each cell
			cells.reserve(vertices.size());

			std::vector<Vector3> kept;
			kept.reserve(vertices.size());

			std::vector<uint32_t> remap(vertices.size());

			for (size_t i = 0; i < vertices.size(); i++)
			{
				const Vector3& p = vertices[i];
				const int64_t cx = (int64_t)std::floor(p.x * inverseCell);
				const int64_t cy = (int64_t)std::floor(p.y * inverseCell);
				const int64_t cz = (int64_t)std::floor(p.z * inverseCell);

				uint32_t found = UINT32_MAX;
				for (int64_t dx = -1; dx <= 1 && found == UINT32_MAX; dx++)
					for (int64_t dy = -1; dy <= 1 && found == UINT32_MAX; dy++)
						for (int64_t dz = -1; dz <= 1 && found == UINT32_MAX; dz++)
						{
							const auto cell = cells.find(cellKey(cx + dx, cy + dy, cz + dz));
							if (cell == cells.end())
								continue;

							for (const uint32_t k : cell->second)
							{
								if ((kept[k] - p).LengthSqr() <= distanceSqr)
								{
									found = k;
									break;
								}
							}
						}

				if (found == UINT32_MAX)
				{
					found = (uint32_t)kept.size();
					kept.push_back(p);
					cells[cellKey(cx, cy, cz)].push_back(found);
				}

				remap[i] = found;
			}

			for (uint32_t& index : indices)
				index = remap[index];

			const int merged = (int)(vertices.size() - kept.size());
			vertices = std::move(kept);
			return merged;
		}
	};
}