#pragma once

#include <cstdint>

namespace Quanta
{
	enum class OwnerType : uint16_t
	{
		// No owner, a static collider
		None = 0,

		// Collider belongs to a rigidbody
		Rigidbody = 1,

		// Collider belongs to a softbody
		Softbody = 2
	};
}