#pragma once

#include <stdint.h>

namespace Quanta
{
	struct ContactConstraintMemoryLocation
	{
	private:
		int32_t setIndex;        // -1 when invalid
		uint32_t typeAndIndex;   // Contact type in the top 4 bits, index in the type set in the low 28

	public:
		ContactConstraintMemoryLocation()
			: setIndex(-1), typeAndIndex(0u)
		{}

		ContactConstraintMemoryLocation(int setIndex, int typeIndex, int index)
			: setIndex(setIndex), typeAndIndex(((uint32_t)typeIndex << 28) | (uint32_t)index)
		{}

		inline int GetType() const { return (int)(typeAndIndex >> 28); }

		inline int GetSetIndex() const { return setIndex; }

		inline void SetSetIndex(int newSetIndex)
		{
			setIndex = newSetIndex;
		}

		inline int GetIndex() const { return (int)(typeAndIndex & 0x0FFFFFFFu); }

		inline void SetIndex(int index)
		{
			typeAndIndex = (typeAndIndex & 0xF0000000u) | ((uint32_t)index & 0x0FFFFFFFu);
		}

		inline bool IsActive() const { return setIndex == 0; }

		inline bool IsValid() const { return setIndex >= 0; }

		inline void Invalidate() { setIndex = -1; typeAndIndex = 0u; }
	};
}