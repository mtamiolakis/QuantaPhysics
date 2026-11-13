#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Shapes/ShapeType.h>

#include <vector>
#include <cstdint>

namespace Quanta
{
	// A static grid of heights.
	// Collides from one side, from above +y.
	struct HeightFieldDescription
	{
		static constexpr ShapeType Type = ShapeType::HeightField;

		uint32_t countX = 0;            // Samples along x:
		uint32_t countZ = 0;            // Samples along z
		std::vector<float> heights;     // countX * countZ, row by row along x.

		Math::Vector3 scale = Math::Vector3(1.0f, 1.0f, 1.0f);   // Scaling along x and z. y is the height multiplier.

		// Optional, one per cell ((countX - 1) * (countZ - 1), row by row): non-zero cells have no triangles.
		std::vector<uint8_t> holes;

		// Edges that bend more than this angle between their two triangles are active, meaning that they push along their own normal.
		// Flatter or concave edges push along the face instead, so bodies slide over them without catching.
		float activeEdgeAngle = 8.0f * Math::kDegToRad;
	};
}