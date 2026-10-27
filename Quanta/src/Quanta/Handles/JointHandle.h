#pragma once

namespace Quanta {
	struct JointHandle
	{
	public:
		int value;

		JointHandle()
			:value(-1)
		{}

		JointHandle(int val)
			:value(val)
		{}

		bool IsValid() const
		{
			return value != -1;
		}

		operator int() const
		{
			return this->value;
		}
		bool operator==(const JointHandle& other) const
		{
			return this->value == other.value;
		}
		bool operator!=(const JointHandle& other) const
		{
			return this->value != other.value;
		}
	};
}