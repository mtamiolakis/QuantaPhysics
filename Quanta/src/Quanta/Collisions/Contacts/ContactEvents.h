#pragma once

#include <Quanta/Collisions/ColliderPair.h>
#include <vector>

namespace Quanta
{
	// The collisions that started/ended this step.
	struct ContactEvents
	{
		std::vector<ColliderPair> begin;
		std::vector<ColliderPair> end;
	};
}