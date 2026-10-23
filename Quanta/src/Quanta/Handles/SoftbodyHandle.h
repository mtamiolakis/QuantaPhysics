#pragma once

#include <stdint.h>

namespace Quanta {

	struct SoftbodyHandle
	{
	private: 
		uint32_t value;
	public:

		SoftbodyHandle(int val)
			: value(val)
		{}

		int GetIndex() const
		{
			// TODO: If needed implement generation counter
			// to identify stale handles belonging to removed bodies.
			return (int)value;
		}

		operator int() const
		{
			return this->GetIndex();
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