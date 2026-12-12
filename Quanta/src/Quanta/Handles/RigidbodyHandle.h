#pragma once

namespace Quanta {
	/**
	 * @brief Identifies a rigidbody in a world. PhysicsWorld::AddRigidbody returns one.
	 *
	 * A default handle is invalid. Once the body is removed, a later one may reuse the handle's value.
	 * @ingroup Rigidbodies
	 */
	struct RigidbodyHandle
	{
	private:
		int value;
	public:

		/** @brief Creates an invalid handle. */
		RigidbodyHandle()
			: value(-1)
		{
		}

		RigidbodyHandle(int val)
		{
			this->value = val;
		}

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
		bool operator==(const RigidbodyHandle& other) const
		{
			return this->value == other.value;
		}
		/** @brief Returns `true` if the handles identify different bodys, `false` otherwise. */
		bool operator!=(const RigidbodyHandle& other) const
		{
			return this->value != other.value;
		}
	};
}