#pragma once

#include <cstdint>

namespace Quanta
{
	enum class CollisionDetectionMode : uint8_t
	{
		Discrete,
		Speculative
	};
}
