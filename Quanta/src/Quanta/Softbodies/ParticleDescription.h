#pragma once

#include <Quanta/Math/Math.h>

namespace Quanta {
	struct ParticleDescription
	{
		Quanta::Math::Vector3 position;
		
		float inverseMass;
	};
}