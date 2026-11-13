#pragma once

#include <stdint.h>

namespace Quanta
{
	// How the values of two touching materials combine into the contact's value.
	// Order is priority: when the two materials ask for different modes, the later one is used.
	enum class CombineMode : uint8_t
	{
		Average,
		GeometricMean,
		Minimum,
		Multiply,
		Maximum
	};

	struct SurfaceMaterialDescription
	{
		// Friction
		float staticFriction;
		float kineticFriction;

		// Bounciness
		float restitution;

		// Rolling resistance for round objects
		float rollingResistance;

		CombineMode frictionCombine = CombineMode::Average;     // static and kinetic friction
		CombineMode restitutionCombine = CombineMode::Average;
		CombineMode rollingCombine = CombineMode::Average;		// deformation of either side resists rolling

		SurfaceMaterialDescription()
			: staticFriction(0.6f), kineticFriction(0.5f), restitution(0.0f), rollingResistance(0.01f)
		{}

		SurfaceMaterialDescription(float staticFriction, float kineticFriction, float restitution, float rollingResistance)
			: staticFriction(staticFriction), kineticFriction(kineticFriction), restitution(restitution), rollingResistance(rollingResistance)
		{}

		SurfaceMaterialDescription(float staticFriction, float kineticFriction, float restitution, float rollingResistance, 
								CombineMode frictionCombine, CombineMode restitutionCombine, CombineMode rollingCombine)
			: staticFriction(staticFriction), kineticFriction(kineticFriction), restitution(restitution), rollingResistance(rollingResistance),
			frictionCombine(frictionCombine), restitutionCombine(restitutionCombine), rollingCombine(rollingCombine)
		{}
	};
}