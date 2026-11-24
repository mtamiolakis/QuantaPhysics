#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Shapes/ShapeType.h>

#include <vector>
#include <cstdint>

namespace Quanta
{
	// A convex hull, with its center of mass being the centroid of the vertices.
	struct ConvexHullDescription
	{
		static constexpr ShapeType Type = ShapeType::ConvexHull;

		std::vector<Math::Vector3> vertices;        // 255 at most
		std::vector<uint8_t> faceVertexCounts;      // How many vertices each face has
		std::vector<uint8_t> faceIndices;           // Each face's vertices, in counter-clockwise order

		ConvexHullDescription() = default;

		ConvexHullDescription(std::vector<Math::Vector3> vertices, std::vector<uint8_t> faceVertexCounts, std::vector<uint8_t> faceIndices)
			: vertices(std::move(vertices)), faceVertexCounts(std::move(faceVertexCounts)), faceIndices(std::move(faceIndices))
		{}
	};
}