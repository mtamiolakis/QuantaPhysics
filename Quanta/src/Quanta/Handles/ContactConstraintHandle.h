#pragma once

namespace Quanta {
	struct ContactConstraintHandle
	{
	public:
		int value;

		ContactConstraintHandle()
			:value(-1)
		{}

		ContactConstraintHandle(int val)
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

		bool operator==(const ContactConstraintHandle& other) const
		{
			return this->value == other.value;
		}

		bool operator!=(const ContactConstraintHandle& other) const
		{
			return this->value != other.value;
		}
	};
}