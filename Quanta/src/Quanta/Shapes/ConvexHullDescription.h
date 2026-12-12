#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Shapes/ShapeType.h>

#include <vector>
#include <cstdint>

namespace Quanta
{
	/**
	 * @brief Describes a convex hull shape.
	 *
	 * The vertices must be relative to the hull's center of mass. ConvexHullBuilder builds one from a point cloud this way.
	 * @ingroup Shapes
	 */
	struct ConvexHullDescription
	{
		static constexpr ShapeType Type = ShapeType::ConvexHull;

		std::vector<Math::Vector3> vertices;		///< The vertices, relative to the hull's center of mass. 255 at most.
		std::vector<uint8_t> faceVertexCounts;		///< The number of vertices of each face.
		std::vector<uint8_t> faceIndices;			///< Each face's vertex indices in turn, counter-clockwise seen from outside.

		/** @brief Creates an empty description. */
		ConvexHullDescription() = default;

		/**
		 * @brief Creates a description from its vertices and faces.
		 * @param vertices The vertices, relative to the center of mass. 255 at most.
		 * @param faceVertexCounts The number of vertices of each face.
		 * @param faceIndices Each face's vertex indices in turn, counter-clockwise seen from outside.
		 */
		ConvexHullDescription(std::vector<Math::Vector3> vertices, std::vector<uint8_t> faceVertexCounts, std::vector<uint8_t> faceIndices)
			: vertices(std::move(vertices)), faceVertexCounts(std::move(faceVertexCounts)), faceIndices(std::move(faceIndices))
		{}
	};
}