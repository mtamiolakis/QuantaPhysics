#pragma once

#include <Base.h>

namespace Quanta {
	struct DistanceConstraintDescription
	{
		int particleAIndex = 0;
		int particleBIndex = 0;

		float restDistance = 0;

		int physicsMaterialIndex = 0;
	};
}