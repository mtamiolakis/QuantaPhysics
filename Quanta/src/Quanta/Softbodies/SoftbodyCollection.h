#pragma once

#include "QUANTA_API.h"

#include <Quanta/Math/Math.h>
#include <Quanta/Collections/IdPool.h>
#include <Quanta/Softbodies/SoftbodyMemoryLocation.h>
#include <Quanta/Softbodies/SoftbodySet.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/ColliderHandle.h>

namespace Quanta {

	struct JointHandle;

	// A collection for holding all the softbodies in the scene.
	class QUANTA_API SoftbodyCollection
	{
	private:
		Quanta::Collections::IdPool idPool;

		void SaveHandleToMemoryLocationMapping(SoftbodyHandle handle, SoftbodyMemoryLocation memLoc);

	public:
		// Softbody Handle (id) to memory location (set & index in the set)
		std::vector<SoftbodyMemoryLocation> handleToMemoryLocation;

		std::vector<SoftbodySet> bodySets;

		// Bodies whose colliders need refreshing before the next query or step
		std::vector<SoftbodyHandle> dirtyColliders;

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
		void AddAttachedJoint(const SoftbodyHandle handle, const JointHandle joint);

		// Removes the joint from the internal bookeeping arrays for the specified body.
		void RemoveAttachedJoint(const SoftbodyHandle handle, const JointHandle joint);

		void AddAttachedCollider(const SoftbodyHandle handle, const ColliderHandle collider);

		void RemoveAttachedCollider(const SoftbodyHandle handle, const ColliderHandle collider);

		// Gets a readonly list of the attached joints of this body.
		const std::vector<Quanta::JointHandle>& GetAttachedJoints(const SoftbodyHandle handle) const;

		const std::vector<Quanta::ColliderHandle>& GetAttachedColliders(const SoftbodyHandle handle) const;

		bool SoftbodyExists(const SoftbodyHandle handle) const;

		bool IsSoftbodySleeping(const SoftbodyHandle handle) const;

		bool IsSoftbodySleepCandidate(const SoftbodyHandle handle) const;

		// Marks the body's colliders dirty so that their bounds are recomputed before the next query or step
		void MarkCollidersDirty(const SoftbodyHandle handle)
		{
			Softbody& body = GetInternalSoftbody(handle);
			if (body.collidersDirty)
				return;

			body.collidersDirty = true;
			dirtyColliders.push_back(handle);
		}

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
				for (const SoftbodyHandle handle : set.indexToHandle)
					f(handle);
			}
		}

		void Clear();

		// ----- Getters for internal data -----
		SoftbodyMemoryLocation& GetMemoryLocation(const SoftbodyHandle handle)
		{
			return handleToMemoryLocation[handle];
		}

		const SoftbodyMemoryLocation& GetMemoryLocation(const SoftbodyHandle handle) const
		{
			return handleToMemoryLocation[handle];
		}

		Softbody& GetInternalSoftbody(const SoftbodyHandle handle)
		{
			const SoftbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()];
		}

		BodyActivity& GetInternalActivity(const SoftbodyHandle handle)
		{
			const SoftbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].activity[memLoc.GetIndex()];
		}

		const Softbody& GetInternalSoftbody(const SoftbodyHandle handle) const
		{
			const SoftbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()];
		}

		const BodyActivity& GetInternalActivity(const SoftbodyHandle handle) const
		{
			const SoftbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
			return bodySets[memLoc.GetSetIndex()].activity[memLoc.GetIndex()];
		}
	};
}