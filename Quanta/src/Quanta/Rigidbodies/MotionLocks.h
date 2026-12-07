#pragma once

#include <cstdint>

namespace Quanta
{
	// Lock axis for the rigidbody.
	// Based on its center of mass.
	struct MotionLocks
	{
		// Bit masks for groups
		static constexpr uint32_t kLinearBits = 0x07u;
		static constexpr uint32_t kAngularBits = 0x38u;

		bool linearX = false;
		bool linearY = false;
		bool linearZ = false;

		bool angularX = false;
		bool angularY = false;
		bool angularZ = false;

		// Moves in the XY plane and turns about Z only.
		static MotionLocks Plane2D()
		{
			MotionLocks locks;
			locks.linearZ = true;
			locks.angularX = true;
			locks.angularY = true;
			return locks;
		}

		// Bits 3-5: angular x, y, z. Bits 0-2: linear x, y, z. 
		uint32_t ToBits() const
		{
			return (uint32_t)linearX | (uint32_t)linearY << 1 | (uint32_t)linearZ << 2 |
				(uint32_t)angularX << 3 | (uint32_t)angularY << 4 | (uint32_t)angularZ << 5;
		}

		static MotionLocks FromBits(const uint32_t bits)
		{
			MotionLocks locks;
			locks.linearX = (bits & 1u) != 0;
			locks.linearY = (bits & 2u) != 0;
			locks.linearZ = (bits & 4u) != 0;
			locks.angularX = (bits & 8u) != 0;
			locks.angularY = (bits & 16u) != 0;
			locks.angularZ = (bits & 32u) != 0;
			return locks;
		}
	};
}