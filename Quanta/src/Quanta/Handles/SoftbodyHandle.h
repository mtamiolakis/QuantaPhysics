#pragma once

#include <cstdint>

namespace Quanta {

	/**
	 * @brief Identifies a softbody in a world. PhysicsWorld::AddSoftbody returns one.
	 *
	 * A default handle is invalid. Once the body is removed, a later one may reuse the handle's value.
	 * @ingroup Softbodies
	 */
	struct SoftbodyHandle
	{
	private: 
		int value;
	public:
		/** @brief Creates an invalid handle. */
		SoftbodyHandle()
			:value(-1)
		{}

		SoftbodyHandle(int val)
			: value(val)
		{}

		/** @brief Returns `true` if the handle was set, `false` if it's a default handle. It doesn't check that the body still exists. */
		bool IsValid() const
		{
			return value != -1;
		}

		/** @brief Converts to the raw value, for use as a key. */
		operator int() const
		{
			return this->value;
		}
		/** @brief Returns `true` if both handles identify the same body, `false` otherwise. */
		bool operator==(const SoftbodyHandle& other) const
		{
			return this->value == other.value;
		}
		/** @brief Returns `true` if the handles identify different bodys, `false` otherwise. */
		bool operator!=(const SoftbodyHandle& other) const
		{
			return this->value != other.value;
		}
	};
}