#pragma once

#include <Quanta/Rigidbodies/MotionLocks.h>

#include <cstdint>

namespace Quanta::MotionLockBits
{
	// The packed form of MotionLocks the solver stores in RigidbodyState::motionLocks.
	// Bits 0-2: linear x, y, z. Bits 3-5: angular x, y, z.

	constexpr uint32_t kLinear = 0x07u;
	constexpr uint32_t kAngular = 0x38u;

	inline uint32_t Pack(const MotionLocks& locks)
	{
		return (uint32_t)locks.linearX | (uint32_t)locks.linearY << 1 | (uint32_t)locks.linearZ << 2 |
			(uint32_t)locks.angularX << 3 | (uint32_t)locks.angularY << 4 | (uint32_t)locks.angularZ << 5;
	}

	inline MotionLocks Unpack(const uint32_t bits)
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
}
