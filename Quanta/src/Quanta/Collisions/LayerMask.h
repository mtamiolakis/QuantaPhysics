#pragma once

#include <stdint.h>

namespace Quanta
{
	struct LayerMask
	{
		static const uint32_t kDefault = 0xFFFFFFFFu; // All
		static const uint32_t kAll = 0xFFFFFFFFu;

		uint32_t value = kDefault;

		LayerMask()
			: value(kDefault)
		{}

		LayerMask(uint32_t value)
			: value(value)
		{}

		static LayerMask All()
		{
			return LayerMask(kAll);
		}

		static LayerMask None()
		{
			return LayerMask(~kAll);
		}

		// Gets if this layer mask allows the layer or not.
		bool CheckLayer(uint8_t layer) const
		{
			return (value & (1u << layer)) != 0;
		}

		operator uint32_t() const { return value; }
		bool operator==(const LayerMask& m) const { return this->value == m.value; }
		bool operator!=(const LayerMask& m) const { return this->value != m.value; }
	};
}