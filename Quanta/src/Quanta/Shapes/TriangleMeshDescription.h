#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Shapes/ShapeType.h>

#include <vector>
#include <cstdint>

namespace Quanta
{
	// A static mesh of triangles, for level geometry. Collides one-sided: front faces are counter-clockwise seen from outside.
	struct TriangleMeshDescription
	{
		static constexpr ShapeType Type = ShapeType::TriangleMesh;

		std::vector<Math::Vector3> vertices;    // Local space
		std::vector<uint32_t> indices;          // 3 per triangle, counter clockwise seen from the front

		// An edge between two triangles is active (it can be hit by its own normal) only if it's convex and bends more than this.
		// Flatter or concave edges always push along the face normal, so bodies slide over them without bumps.
		float activeEdgeCosThreshold = 0.996195f;   // cos(5 degrees)
	};
}