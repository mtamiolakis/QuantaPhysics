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

		//// Non - Convex
		//ParticleSet = 32, // A sphere for each particle, used for softbodies.
		//TriangleSet, // A triangle set, used for exact collisions with softbodies. 
		Count,
	};
}