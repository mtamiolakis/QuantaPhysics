#pragma once

namespace Quanta {
	struct RigidbodyHandle
	{
	public:
		int value;

		RigidbodyHandle(int val)
		{
			this->value = val;
		}

		operator int() const
		{
			return this->value;
		}
		bool operator==(const RigidbodyHandle& other) const
		{
			return this->value == other.value;
		}
		bool operator!=(const RigidbodyHandle& other) const
		{
			return this->value != other.value;
		}
	};
}