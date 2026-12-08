#pragma once

#include "QUANTA_API.h"

#include <Quanta/Math/Math.h>
#include <Quanta/Collections/IdPool.h>
#include <Quanta/Softbodies/SoftbodyMemoryLocation.h>
#include <Quanta/Softbodies/SoftbodySet.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>

#include <Quanta/Handles/SoftbodyHandle.h>

#include <cassert>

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

		const SoftbodySet& GetActiveSet() const;

		SoftbodySet& GetOrCreateSet(int setIndex, int expectedBodyCount);

		void ReleaseSet(int setIndex);

		SoftbodyHandle Add(const SoftbodyDescription& desc, const Math::Pose& spawnPose);
	
		void Remove(const SoftbodyHandle handle);

		// Moves a body to another set, keeping its handle. The body that takes its old index (swap-back) gets its location fixed.
		// The target set must already exist.
		void MoveToSet(const SoftbodyHandle handle, const int toSetIndex);

		// Adds the joint to the internal bookeeping arrays for the specified body.
		void AddAttachedJoint(const SoftbodyHandle sbHandle, const JointHandle jointHandle);
		
		void AddAttachedCollider(const SoftbodyHandle sbHandle, const ColliderHandle colHandle);

		// Removes the joint from the internal bookeeping arrays for the specified body.
		void RemoveAttachedJoint(const SoftbodyHandle sbHandle, const JointHandle jointHandle);

		void RemoveAttachedCollider(const SoftbodyHandle sbHandle, const ColliderHandle colHandle);

		const std::vector<Quanta::JointHandle>& GetAttachedJoints(const SoftbodyHandle sbHandle) const;

		const std::vector<Quanta::ColliderHandle>& GetAttachedColliders(const SoftbodyHandle sbHandle) const;

		bool SoftbodyExists(const SoftbodyHandle handle) const;

		bool IsSoftbodySleeping(const SoftbodyHandle handle) const;

		bool IsSoftbodySleepCandidate(const SoftbodyHandle handle) const;

		// Applies pending material changes to the awake bodies, and calls onChanged(handle) for each body changed.
		// Sleeping bodies get theirs when they wake.
		template <typename OnChanged>
		void ApplyPendingChanges(OnChanged&& onChanged)
		{
			SoftbodySet& activeSet = GetActiveSet();
			for (uint32_t i = 0; i < activeSet.Size(); i++)
			{
				Softbody& body = activeSet.bodies[i];
				if (!body.materialsChanged)
					continue;

				body.materialsChanged = false;
				body.ApplyMaterialProperties();
				onChanged(activeSet.indexToHandle[i]);
			}
		}

		int Size() const
		{
			int cnt = 0;
			for (auto& set : bodySets)
				cnt += set.Size();
			return cnt;
		}

		// Gets all the active body handles
		const std::vector<SoftbodyHandle>& GetActiveBodyHandles() const
		{
			return GetActiveSet().indexToHandle;
		}

		// Calls f(SoftbodyHandle) for every softbody.
		// Don't modify the softbody collection inside the callback.
		template <typename F>
		void ForEach(F&& f) const
		{
			for (const SoftbodySet& set : bodySets)
			{
				for(const SoftbodyHandle handle : set.indexToHandle)
					f(handle);
			}
		}

		void Clear();

		Softbody& GetInternalSoftbody(const SoftbodyHandle handle)
		{
			const SoftbodyMemoryLocation& memLoc = handleToMemoryLocation[handle];

			return bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()];
		}

		BodyActivity& GetInternalActivity(const SoftbodyHandle handle)
		{
			const SoftbodyMemoryLocation& memLoc = handleToMemoryLocation[handle];
			return bodySets[memLoc.GetSetIndex()].activity[memLoc.GetIndex()];
		}

		const Softbody& GetInternalSoftbody(const SoftbodyHandle handle) const
		{
			const SoftbodyMemoryLocation& memLoc = handleToMemoryLocation[handle];

			return bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()];
		}

		const BodyActivity& GetInternalActivity(const SoftbodyHandle handle) const
		{
			const SoftbodyMemoryLocation& memLoc = handleToMemoryLocation[handle];
			return bodySets[memLoc.GetSetIndex()].activity[memLoc.GetIndex()];
		}
	};
}