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
		//Particles,
		//// Non - Convex
		//TriangleSet, // A triangle set, used for exact collisions with softbodies. 
		Count,
	};
}