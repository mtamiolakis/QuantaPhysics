#pragma once

#include <Base.h>
#include <QUANTA_API.h>

namespace Quanta {
	struct QUANTA_API SoftPhysicsMaterialDescription {
		
		static SoftPhysicsMaterialDescription Default()
		{
			SoftPhysicsMaterialDescription m;
			
			// TODO: set default values.

			return m;
		}
	};
}