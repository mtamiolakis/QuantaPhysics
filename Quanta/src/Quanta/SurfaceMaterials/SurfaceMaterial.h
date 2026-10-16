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

		static SurfaceMaterial FromDescription(const SurfaceMaterialDescription& desc)
		{
			return { desc.staticFriction, desc.kineticFriction, desc.restitution, desc.rollingResistance };
		}

		SurfaceMaterialDescription ExtractDescription() const
		{
			return SurfaceMaterialDescription(staticFriction, kineticFriction, restitution, rollingResistance);
		}
	};
}