#pragma once

#include <stdint.h>

namespace Quanta
{
	struct SurfaceMaterial
	{
		// Friction
		float staticFriction;
		float kineticFriction;
		
		// Bounciness
		float restitution;

		// Rolling resistance for round objects
		float rollingResistance;
	};
}