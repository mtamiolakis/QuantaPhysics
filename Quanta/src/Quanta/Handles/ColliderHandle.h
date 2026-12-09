#pragma once

namespace Quanta {
	/**
	 * @brief Identifies a collider in a world. PhysicsWorld::AddCollider returns one.
	 *
	 * A default handle is invalid. Once the collider is removed, a later one may reuse the handle's value.
	 * @ingroup Colliders
	 */
	struct ColliderHandle
	{
	public:
		int value;

		/** @brief Creates an invalid handle. */
		ColliderHandle()
			:value(-1)
		{}

		ColliderHandle(int val)
			: value(val)
		{
		}

		/** @brief Returns `true` if the handle was set, `false` if it's a default handle. It doesn't check that the collider still exists. */
		bool IsValid() const
		{
			return value != -1;
		}

		/** @brief Converts to the raw value, for use as a key. */
		operator int() const
		{
			return this->value;
		}

		/** @brief Returns `true` if both handles identify the same collider, `false` otherwise. */
		bool operator==(const ColliderHandle& other) const
		{
			return this->value == other.value;
		}
		
		/** @brief Returns `true` if the handles identify different colliders, `false` otherwise. */
		bool operator!=(const ColliderHandle& other) const
		{
			return this->value != other.value;
		}
	};
}