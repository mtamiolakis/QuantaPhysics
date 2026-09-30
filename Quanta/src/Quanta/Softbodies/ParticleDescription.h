#pragma once

#include <Quanta/Math/Vector3.h>

namespace Quanta {
	struct ParticleDescription
	{
		Quanta::Math::Vector3 position;
		
		float inverseMass;
	};
}