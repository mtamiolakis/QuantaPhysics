#pragma once

#include <Quanta/Shapes/ShapeType.h>

namespace Quanta
{
	/**
	 * @brief A capsule shape along its local Y axis, centered on its pose.
	 *
	 * The capsule is a cylinder of `height` with a half sphere of `radius` on each end, so its total height is `height + 2 * radius`.
	 * @ingroup Shapes
	 */
	struct CapsuleDescription
	{
		static constexpr ShapeType Type = ShapeType::Capsule;

		float radius;	///< The radius of the cylinder and the end caps. Must be positive.
		float height;	///< The length of the cylinder between the two end caps' centers. Can be 0, which makes a sphere.

		/** @brief Creates a capsule with a radius of 0.5 and a cylinder 1 long, so 2 tall in total. */
		CapsuleDescription()
			: radius(0.5f), height(1.0f)
		{}

		/**
		 * @brief Creates a capsule of the given size.
		 * @param radius The radius of the cylinder and the end caps.
		 * @param height The length of the cylinder between the end caps' centers.
		 */
		CapsuleDescription(float radius, float height)
			: radius(radius), height(height)
		{}
	};
}