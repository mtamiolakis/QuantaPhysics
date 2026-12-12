#pragma once

#include <cstdint>

namespace Quanta
{
	/**
	 * @brief Identifies a surface material in a world. PhysicsWorld::AddSurfaceMaterial returns one.
	 *
	 * A default handle is the default material, 0. Once a material is removed, a later one may reuse the handle's value.
	 * @ingroup Colliders
	 */
	class SurfaceMaterialHandle
	{
	private:
		uint16_t value; // Just an index to the collection array.
	public:
		/** @brief Creates a handle to the default material. */
		SurfaceMaterialHandle()
			: value(0u)
		{}

		/**
		 * @brief Creates a handle from a raw value.
		 * @param val The raw value. 0 is the default material.
		 */
		SurfaceMaterialHandle(int val)
			: value((uint16_t)val)
		{}

		/** @brief Converts to the raw value, for use as a key. */
		operator int() const
		{
			return (int)value;
		}

		/** @brief Returns `true` if both handles identify the same material, `false` otherwise. */
		bool operator==(const SurfaceMaterialHandle& rhs) const
		{
			return value == rhs.value;
		}

		/** @brief Returns `true` if the handles identify different materials, `false` otherwise. */
		bool operator!=(const SurfaceMaterialHandle& rhs) const
		{
			return value != rhs.value;
		}
	};
}