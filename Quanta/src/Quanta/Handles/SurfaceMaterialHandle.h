#pragma once

#include "QUANTA_API.h"

namespace Quanta
{
	class QUANTA_API SurfaceMaterialHandle
	{
	public:
		int value; // Just an index to the collection array.

		SurfaceMaterialHandle(int);

		operator int() const;
		bool operator==(const SurfaceMaterialHandle&);
		bool operator!=(const SurfaceMaterialHandle&);
	};
}