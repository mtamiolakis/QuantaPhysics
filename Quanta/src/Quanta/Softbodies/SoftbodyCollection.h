#pragma once

#include "QUANTA_API.h"

#include <Quanta/Math/Math.h>
#include <Quanta/Collections/IdPool.h>
#include <Quanta/Softbodies/SoftbodyMemoryLocation.h>
#include <Quanta/Softbodies/SoftbodySet.h>
#include <Quanta/Softbodies/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Softbodies/SoftbodyRef.h>

#include <assert.h>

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

		SoftbodySet& GetActiveSet();

		SoftbodyHandle Add(const SoftbodyDescription& desc, const Math::Pose& spawnPose);
	
		void Remove(const SoftbodyHandle& handle);

		SoftbodyRef GetSoftbodyReference(const SoftbodyHandle& handle);

		bool SoftbodyExists(const SoftbodyHandle& handle) const;

		void ApplyPendingChanges();
	};


}