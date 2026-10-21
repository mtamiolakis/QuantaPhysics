#pragma once

#include <Quanta/Math/Math.h>

namespace Quanta
{
	struct RaySoftbodyHit
	{
		float distance;					// Distance of the hit point along the ray.
		Math::Vector3 worldNormal;		// The hit face normal in world space
		Math::Vector3 worldPosition;	// The hit point in world space.

		int particleIndex = -1;
		int triangleIndex = -1;

		Math::Vector3 barycentric;		// Barycentric coords of the triangle hit.
	};
}