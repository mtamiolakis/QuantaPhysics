#include <qtpch.h>

#include "SurfaceMaterialHandle.h"

namespace Quanta
{
	inline SurfaceMaterialHandle::SurfaceMaterialHandle()
		: value(0u)
	{}

	SurfaceMaterialHandle::SurfaceMaterialHandle(int val)
		: value((uint16_t)val)
	{}

	SurfaceMaterialHandle::operator int() const
	{
		return (int)value;
	}

	bool SurfaceMaterialHandle::operator==(const SurfaceMaterialHandle& rhs)
	{
		return value == rhs.value;
	}

	bool SurfaceMaterialHandle::operator!=(const SurfaceMaterialHandle& rhs)
	{
		return value != rhs.value;
	}
}