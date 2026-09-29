#pragma once

#include "Base.h"

namespace Quanta {
	struct SoftbodyMemoryLocation
	{
	private:
		unsigned int packedValue;

	public:
		/// <summary>
		/// Creates a new memory location indexer.
		/// </summary>
		/// <param name="setIndex">The set this body belongs to.</param>
		/// <param name="index">The index of this body in the specified body set.</param>
		SoftbodyMemoryLocation(int setIndex, int index);

		unsigned int GetRawValue();

		int GetSetIndex();

		int GetIndex();

		bool IsValid();
	};
}