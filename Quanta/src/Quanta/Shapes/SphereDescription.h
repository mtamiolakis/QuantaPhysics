#pragma once

#include <Quanta/Shapes/ShapeType.h>

namespace Quanta
{
	/** @brief A sphere shape, centered on its pose.*/
	struct SphereDescription
	{
		static constexpr ShapeType Type = ShapeType::Sphere;	///< The shape type this description makes.

		float radius;	///< The radius. Must be positive.

		/** @brief Creates a sphere with a radius of 0.5, so 1 across. */
		SphereDescription()
			: radius(0.5f)
		{}

		/**
		 * @brief Creates a sphere of the given radius.
		 * @param radius The radius.
		 */
		SphereDescription(float radius)
			: radius(radius)
		{}
	};
}