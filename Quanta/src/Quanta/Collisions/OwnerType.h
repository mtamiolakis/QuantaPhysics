#pragma once

#include <cstdint>

namespace Quanta
{
	/**
	 * @brief What a collider is attached to.
	 * @ingroup Colliders
	 */
	enum class OwnerType : uint16_t
	{
		None = 0,		///< Nothing: a static collider.
		Rigidbody = 1,	///< A rigidbody.
		Softbody = 2	///< A softbody.
	};
}