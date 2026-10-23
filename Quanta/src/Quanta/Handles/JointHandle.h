#pragma once

namespace Quanta {
	struct JointHandle
	{
	public:
		int value;

		JointHandle(int val)
		{
			this->value = val;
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