#pragma once

#include <Quanta/Math/Math.h>

namespace Quanta
{
	struct RayShapeHit
	{
		float distance;			// Distance of the hit point along the ray.
		Math::Vector3 worldNormal;	// The hit face normal in world space
		Math::Vector3 worldPosition; // The hit point in world space.
	};
}