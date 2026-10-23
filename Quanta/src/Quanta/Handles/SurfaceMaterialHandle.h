#pragma once

#include <stdint.h>

namespace Quanta
{
	class SurfaceMaterialHandle
	{
	private:
		uint16_t value; // Just an index to the collection array.
	public:
		SurfaceMaterialHandle()
			: value(0u)
		{}

		SurfaceMaterialHandle(int val)
			: value((uint16_t)val)
		{}

		operator int() const
		{
			return (int)value;
		}

		bool operator==(const SurfaceMaterialHandle& rhs) const
		{
			return value == rhs.value;
		}

		bool operator!=(const SurfaceMaterialHandle& rhs) const
		{
			return value != rhs.value;
		}
	};
}