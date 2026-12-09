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
	/**
	 * @brief Describes a triangle mesh shape, for level geometry.
	 *
	 * Triangles collide one-sided: the front face is counter-clockwise seen from outside.
	 * The mesh has no volume, so it adds no mass. Use it on static and kinematic bodies.
	 * @ingroup Shapes
	 */
	struct TriangleMeshDescription
	{
		static constexpr ShapeType Type = ShapeType::TriangleMesh;

		std::vector<Math::Vector3> vertices;	///< The vertices, relative to the collider.
		std::vector<uint32_t> indices;			///< Three vertex indices per triangle, counter-clockwise seen from the front.

		/**
		 * @brief The angle, in radians, above which an edge between two triangles is active.
		 *
		 * Active edges push along their own normal. Flatter or concave edges push along the face instead,
		 * so bodies slide over them without catching.
		 */
		float activeEdgeAngle = 8.0f * Math::kDegToRad;

		/** @brief Creates an empty description. */
		TriangleMeshDescription() = default;

		/**
		 * @brief Creates a description from vertices and indices.
		 * @param vertices The vertices, relative to the collider.
		 * @param indices Three vertex indices per triangle, counter-clockwise seen from the front.
		 * @param weldVertices Whether to merge vertices closer than `weldDistance`, so neighbouring triangles share edges.
		 * @param weldDistance The distance below which vertices are merged.
		 */
		TriangleMeshDescription(std::vector<Math::Vector3> vertices, std::vector<uint32_t> indices, bool weldVertices = true, float weldDistance = 1e-5f)
			: vertices(std::move(vertices)), indices(std::move(indices))
		{
			if (weldVertices)
				Weld(weldDistance);
		}

		/**
		 * @brief Merges vertices closer than a distance and updates the indices.
		 * @param distance The distance below which vertices are merged.
		 * @return The number of vertices removed.
		 */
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