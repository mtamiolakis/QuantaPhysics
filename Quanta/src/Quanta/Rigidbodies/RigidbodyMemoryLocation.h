#pragma once

#include <stdint.h>

namespace Quanta {
	struct RigidbodyMemoryLocation
	{
	private:
		int32_t setIndex;
		int32_t index;

	public:
		RigidbodyMemoryLocation()
			: setIndex(-1), index(-1)
		{}

		RigidbodyMemoryLocation(int setIndex, int index)
			: setIndex(setIndex), index(index)
		{}

		inline int GetSetIndex() const { return setIndex; }

		inline int GetIndex() const { return index; }

		inline void SetSetIndex(int newSetIndex) { setIndex = newSetIndex; }

		inline void SetIndex(int newIndex) { index = newIndex; }

		inline bool IsValid() const { return setIndex >= 0; }

		inline void Invalidate() { setIndex = -1; index = -1; }
	};
}