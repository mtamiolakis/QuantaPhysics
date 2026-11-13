#pragma once

#include <cstdint>

namespace Quanta
{
	// What a shape is, for collision: which kind of code collides it.
	enum class ShapeCategory : uint8_t
	{
		Convex,
		NonConvex,
		Dynamic, // Deformable shape, for softbodies, etc
		Count,
	};
}