#pragma once

#include <cstdint>

namespace Quanta
{
	/**
	 * @brief How a rigidbody's contacts are found.
	 * @ingroup Rigidbodies
	 */
	enum class CollisionDetectionMode : uint8_t
	{
		Discrete,		///< Only at the body's current position. Cheaper, but fast bodies can pass through thin colliders.
		Speculative		///< Expands the body's bounds based on velocity and creates contacts sooner, so that fast bodies don't pass through colliders.
	};
}
