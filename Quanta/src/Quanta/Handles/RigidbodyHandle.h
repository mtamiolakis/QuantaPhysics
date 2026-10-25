#pragma once

namespace Quanta {
	struct RigidbodyHandle
	{
	private:
		int value;
	public:

		RigidbodyHandle()
			: value(-1)
		{
		}

		RigidbodyHandle(int val)
		{
			this->value = val;
		}

		bool IsValid() const
		{
			return value != -1;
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