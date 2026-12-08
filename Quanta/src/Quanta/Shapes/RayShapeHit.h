#pragma once

#include <Quanta/Math/Math.h>

namespace Quanta
{
	struct RayShapeHit
	{
		float distance;			// Distance of the hit point along the ray.
		Math::Vector3 worldNormal;	// The hit face normal in world space
		Math::Vector3 worldPosition; // The hit point in world space.

		int index = -1;	// Dynamic shapes: the shape's particle/segment/triangle index that was hit. -1 for rigid convex shapes.
		Math::Vector3 barycentric = Math::Vector3::FromNumber(-1.0f);	// Triangle/Segment hits. The barycentric coords for the particles' weights. Invalid otherwise.
	};
}