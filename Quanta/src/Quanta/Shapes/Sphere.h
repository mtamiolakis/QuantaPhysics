#pragma once

#include <Quanta/Math/Math.h>

namespace Quanta
{
	struct SphereDescription
	{

	};

	struct Sphere
	{
		float radius;

		// Computes the bounds.
		Math::Bounds ComputeBounds()
		{
			return Math::Bounds::FromMinMax({ -radius, -radius, -radius }, { radius, radius, radius });
		}

		// Computes the inertia tensor for a mass of 1.
		Math::Vector3 ComputeUnitInertiaTensor()
		{
			return 	Math::Vector3::FromNumber(0.4f * radius * radius);
		}
	};

	struct SphereWide
	{

	};
}