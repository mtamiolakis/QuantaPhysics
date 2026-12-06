#pragma once

#include <Quanta/Math/Math.h>

#include <algorithm>

namespace Quanta
{
	inline float AngularBoundsExpansion(float turn, float maxRadius, float maxExpansion)
	{
		return std::min(turn * maxRadius, maxExpansion);
	}

	inline void ExpandBounds(Math::Bounds& bounds, float amount)
	{
		bounds.min -= amount;
		bounds.max += amount;
	}
}