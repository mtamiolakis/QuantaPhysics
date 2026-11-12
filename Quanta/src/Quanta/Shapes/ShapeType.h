#pragma once

#include <stdint.h>

namespace Quanta
{
	enum class ShapeType : uint16_t
	{
		// Convex Shapes
		Sphere,
		Box,
		Capsule,
		//ConvexHull,

		// Non-Convex
		TriangleMesh,

		// Softbodies
		SoftbodyParticles,
		SoftbodyTriangles,

		Count,
	};
}