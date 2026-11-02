#pragma once

#include <stdint.h>

namespace Quanta
{
	enum class ShapeType : uint16_t
	{
		// Convex Shapes
		Sphere = 0,
		Box = 1,
		Capsule = 2,
		//ConvexHull = 6,

		// Softbodies
		SoftbodyParticles,
		SoftbodyTriangles,

		Count,
	};
}