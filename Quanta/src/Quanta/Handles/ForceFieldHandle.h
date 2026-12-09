#pragma once

namespace Quanta
{
	/**
	 * @brief Identifies a force field in a world. PhysicsWorld::AddForceField returns one.
	 *
	 * A default handle is invalid. Once the force field is removed, a later one may reuse the handle's value.
	 * @ingroup Forces
	 */
	struct ForceFieldHandle
	{
	public:
		int value;

		/** @brief Creates an invalid handle. */
		ForceFieldHandle()
			:value(-1)
		{}

		ForceFieldHandle(int val)
			:value(val)
		{}

		/** @brief Returns `true` if the handle was set, `false` if it's a default handle. It doesn't check that the force field still exists. */
		bool IsValid() const
		{
			return value != -1;
		}

		/** @brief Converts to the raw value, for use as a key. */
		operator int() const
		{
			return value;
		}

		/** @brief Returns `true` if both handles identify the same force field, `false` otherwise. */
		bool operator==(const ForceFieldHandle& other) const
		{
			return value == other.value;
		}

		/** @brief Returns `true` if the handles identify different force fields, `false` otherwise. */
		bool operator!=(const ForceFieldHandle& other) const
		{
			return value != other.value;
		}
	};
}