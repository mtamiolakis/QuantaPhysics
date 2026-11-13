#pragma once

#include <Quanta/Math/Math.h>
#include <stdint.h>

namespace Quanta::TriangleFeature
{
	// Which part of a triangle a contact comes from, as a mask of its corners. Edge e runs from corner e to corner e + 1.
	constexpr uint16_t Vertex0 = 0b001;
	constexpr uint16_t Vertex1 = 0b010;
	constexpr uint16_t Vertex2 = 0b100;
	constexpr uint16_t Edge0 = 0b011;
	constexpr uint16_t Edge1 = 0b110;
	constexpr uint16_t Edge2 = 0b101;
	constexpr uint16_t Face = 0b111;
	constexpr uint16_t Mask = 0b111;

	// The feature of a point on the triangle, from its barycentric coordinates: the corners it doesn't sit away from.
	inline uint16_t FromBarycentric(const Math::Vector3& bar)
	{
		constexpr float kEpsilon = 1e-6f;
		return (uint16_t)((bar.x > kEpsilon ? 1 : 0) | (bar.y > kEpsilon ? 2 : 0) | (bar.z > kEpsilon ? 4 : 0));
	}

	// The edge index of an edge feature, or -1 for a vertex or the face.
	inline int EdgeIndex(uint16_t feature)
	{
		switch (feature & Mask)
		{
		case Edge0: return 0;
		case Edge1: return 1;
		case Edge2: return 2;
		default:    return -1;
		}
	}
}