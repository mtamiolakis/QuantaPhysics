#pragma once

#include "QUANTA_API.h"

#include <stdint.h>

namespace Quanta
{
	class QUANTA_API SurfaceMaterialHandle
	{
	private:
		uint16_t value; // Just an index to the collection array.
	public:
		SurfaceMaterialHandle();

		SurfaceMaterialHandle(int);

		operator int() const;
		bool operator==(const SurfaceMaterialHandle&);
		bool operator!=(const SurfaceMaterialHandle&);
	};
}