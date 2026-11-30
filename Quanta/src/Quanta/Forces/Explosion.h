#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Collisions/LayerMask.h>

namespace Quanta
{
	// A blast that pushes everything around it away from its centre, once.
	struct Explosion
	{
		Math::Vector3 position = Math::Vector3::Zero();   // The centre, world space
		float radius = 1.0f;                              // Full strength up to this distance from the centre (m)
		float falloff = 0.0f;                             // Beyond the radius, the strength fades to zero over this distance (m)
		float impulsePerArea = 1.0f;                      // N*s per sq meter of area facing the blast
		LayerMask layerMask = LayerMask::All();           // The layers it affects

		Explosion() = default;

		Explosion(const Math::Vector3& position, float radius, float falloff, float impulsePerArea, LayerMask layerMask = LayerMask::All())
			: position(position), radius(radius), falloff(falloff), impulsePerArea(impulsePerArea), layerMask(layerMask)
		{}
	};
}