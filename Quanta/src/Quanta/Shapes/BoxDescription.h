#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Shapes/ShapeType.h>

namespace Quanta
{
	/** @brief A box shape, centered on its pose. Pass it to PhysicsWorld::AddBoxShape. */
	struct BoxDescription
	{
		static constexpr ShapeType Type = ShapeType::Box;

		Math::Vector3 extents;	///< The full size along the local X, Y and Z axes. Must be positive.

		/** @brief Creates a 1 x 1 x 1 cube. */
		BoxDescription()
			: extents(Math::Vector3::FromNumber(1.0f))
		{}

		/**
		 * @brief Creates a box of the given size.
		 * @param size The full size along the local X, Y and Z axes.
		 */
		BoxDescription(const Math::Vector3& size)
			: extents(size)
		{}

		/**
		 * @brief Creates a box of the given size.
		 * @param x The full size along the local X axis.
		 * @param y The full size along the local Y axis.
		 * @param z The full size along the local Z axis.
		 */
		BoxDescription(float x, float y, float z)
			: extents(x, y, z)
		{}
	};
}