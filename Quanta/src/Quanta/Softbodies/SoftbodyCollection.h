#pragma once

#include "QUANTA_API.h"

#include <Quanta/Math/Math.h>
#include <Quanta/Collections/IdPool.h>
#include <Quanta/Softbodies/SoftbodyMemoryLocation.h>
#include <Quanta/Softbodies/SoftbodySet.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Softbodies/SoftbodyRef.h>

#include <assert.h>

namespace Quanta {

	struct SoftbodyHandle;
	struct JointHandle;

	class QUANTA_API SoftbodyCollection
	{
	private:
		Quanta::Collections::IdPool idPool;

		void SaveHandleToMemoryLocationMapping(SoftbodyHandle handle, SoftbodyMemoryLocation memLoc);

	public:
		// Softbody Handle (id) to memory location (set & index in the set)
		std::vector<SoftbodyMemoryLocation> handleToMemoryLocation;

		std::vector<SoftbodySet> bodySets;

		SoftbodyCollection(int expectedBodyCount);

		SoftbodySet& GetActiveSet();

		const SoftbodySet& GetActiveSetReadOnly() const;

		SoftbodyHandle Add(const SoftbodyDescription& desc, const Math::Pose& spawnPose);
	
		// Adds the joint to the internal bookeeping arrays for the specified body.
		void AddAttachedJoint(const SoftbodyHandle sbHandle, const JointHandle jointHandle);

		// Removes the joint from the internal bookeeping arrays for the specified body.
		void RemoveAttachedJoint(const SoftbodyHandle sbHandle, const JointHandle jointHandle);

		const std::vector<Quanta::JointHandle>& Quanta::SoftbodyCollection::GetAttachedJoints(const SoftbodyHandle sbHandle) const;
		
		void AddAttachedCollider(const SoftbodyHandle sbHandle, const ColliderHandle collider);

		void RemoveAttachedCollider(const SoftbodyHandle sbHandle, const ColliderHandle collider);

		const std::vector<ColliderHandle>& GetAttachedColliders(const SoftbodyHandle sbHandle);

		void Quanta::SoftbodyCollection::Remove(const SoftbodyHandle handle);

		SoftbodyRef GetSoftbodyReference(const SoftbodyHandle handle);

		bool SoftbodyExists(const SoftbodyHandle handle) const;

		void ApplyPendingChanges();

		void Clear();
	};


}