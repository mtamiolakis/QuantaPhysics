#pragma once

#include <Quanta/Handles/ColliderHandle.h>

namespace Quanta
{
	struct BroadPhasePair
	{
		ColliderHandle colA;
		ColliderHandle colB;
	};
}