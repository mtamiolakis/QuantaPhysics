#pragma once

#include <stdint.h>

namespace Quanta {

	struct SoftbodyHandle
	{
	private: 
		int value;
	public:
		SoftbodyHandle()
			:value(-1)
		{}

		SoftbodyHandle(int val)
			: value(val)
		{}

		bool IsValid() const
		{
			return value != -1;
		}

		operator int() const
		{
			return this->value;
		}
		bool operator==(const SoftbodyHandle& other) const
		{
			return this->value == other.value;
		}
		bool operator!=(const SoftbodyHandle& other) const
		{
			return this->value != other.value;
		}
	};
}