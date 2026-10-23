#pragma once

#include <QUANTA_API.h>

namespace Quanta
{
	struct QUANTA_API SurfaceMaterialDescription
	{
		// Friction
		float staticFriction;
		float kineticFriction;

		// Bounciness
		float restitution;

		// Rolling resistance for round objects
		float rollingResistance;

		SurfaceMaterialDescription()
			: staticFriction(0.6f), kineticFriction(0.5f), restitution(0.0f), rollingResistance(0.0f)
		{}

		SurfaceMaterialDescription(float staticFriction, float kineticFriction, float restitution, float rollingResistance)
			: staticFriction(staticFriction), kineticFriction(kineticFriction), rollingResistance(rollingResistance), restitution(restitution)
		{}
	};
}