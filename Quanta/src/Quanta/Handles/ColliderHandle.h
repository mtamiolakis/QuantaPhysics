#pragma once

namespace Quanta {
	struct ColliderHandle
	{
	public:
		int value;

		ColliderHandle()
			:value(-1)
		{}

		ColliderHandle(int val)
			: value(val)
		{
		}

		bool IsValid() const
		{
			return value != -1;
		}

		operator int() const
		{
			return this->value;
		}

		bool operator==(const ColliderHandle& other) const
		{
			return this->value == other.value;
		}
		
		bool operator!=(const ColliderHandle& other) const
		{
			return this->value != other.value;
		}
	};
}