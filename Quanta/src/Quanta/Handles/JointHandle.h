#pragma once

namespace Quanta {
	/**
	 * @brief Identifies a joint in a world. The `Add...Joint` functions of PhysicsWorld return one.
	 *
	 * A default handle is invalid. Once the joint is removed, a later one may reuse the handle's value.
	 * @ingroup Joints
	 */
	struct JointHandle
	{
	public:
		int value;

		/** @brief Creates an invalid handle. */
		JointHandle()
			:value(-1)
		{}

		JointHandle(int val)
			:value(val)
		{}

		/** @brief Returns `true` if the handle was set, `false` if it's a default handle. It doesn't check that the joint still exists. */
		bool IsValid() const
		{
			return value != -1;
		}

		/** @brief Converts to the raw value, for use as a key. */
		operator int() const
		{
			return this->value;
		}
		/** @brief Returns `true` if both handles identify the same joint, `false` otherwise. */
		bool operator==(const JointHandle& other) const
		{
			return this->value == other.value;
		}
		/** @brief Returns `true` if the handles identify different joints, `false` otherwise. */
		bool operator!=(const JointHandle& other) const
		{
			return this->value != other.value;
		}
	};
}