#pragma once

#include "QUANTA_API.h"

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Softbodies/SoftbodyMemoryLocation.h>
#include <Quanta/Softbodies/SoftbodySet.h>
#include <Quanta/Softbodies/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>

namespace Quanta {

	class QUANTA_API SoftbodyCollection
	{
	private:
		Quanta::Collections::IdPool idPool;

	public:
		// Softbody Handle (id) to memory location (set & index in the set)
		std::vector<SoftbodyMemoryLocation> handleToMemoryLocation;

		std::vector<SoftbodySet> bodySets;

		SoftbodyCollection(int expectedBodyCount);

		const SoftbodySet& GetActiveSet() const;

		SoftbodyHandle Add(const SoftbodyDescription& desc);
	
		void Remove(const SoftbodyHandle& handle);

		bool SoftbodyExists(const SoftbodyHandle& handle) const {
			return handle.value < handleToMemoryLocation.size() && handleToMemoryLocation[handle.value].IsValid();
		}
	};


}