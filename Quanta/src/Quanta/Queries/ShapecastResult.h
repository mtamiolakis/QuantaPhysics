#pragma once

#include <Quanta/Queries/QueryResult.h>

namespace Quanta
{
	// Stores information about a shapecast result.
	struct ShapecastResult : QueryResult
	{
		bool startedOverlapping = false;   // Already touching at the start: distance is 0
		float depth = 0.0f;                // How deep, if it started overlapping
	};
}