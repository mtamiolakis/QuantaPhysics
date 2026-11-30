#pragma once

#include <stdint.h>

namespace Quanta
{
	// Defines which layers will
	// collide with each other.
	struct CollisionMatrix
	{
		uint32_t masks[32];

		CollisionMatrix() { for (uint32_t& m : masks) m = 0xFFFFFFFFu; }   // everything collides by default

		// Sets collision between layer a anb b.
		void Set(int a, int b, bool collide)
		{
			if (collide) { masks[a] |= 1u << b; masks[b] |= 1u << a; }
			else { masks[a] &= ~(1u << b); masks[b] &= ~(1u << a); }
		}

		bool ShouldCollide(int a, int b) const { return (masks[a] >> b) & 1u; }
	};

	inline bool operator==(const CollisionMatrix& lhs, const CollisionMatrix& rhs)
	{
		for (int i = 0; i < 32; i++)
		{
			if (lhs.masks[i] != rhs.masks[i])
				return false;
		}

		return true;
	}

	inline bool operator!=(const CollisionMatrix& lhs, const CollisionMatrix& rhs)
	{
		return !(lhs == rhs);
	}
}