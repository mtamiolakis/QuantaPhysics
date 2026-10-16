#pragma once

#include "QUANTA_API.h"

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Rigidbodies/RigidbodyMemoryLocation.h>
#include <Quanta/Rigidbodies/RigidbodyDescription.h>
#include <Quanta/Rigidbodies/RigidbodySet.h>
#include <Quanta/Rigidbodies/RigidbodyRef.h>

namespace Quanta {

	// A collection for holding all the rigidbodies in the scene.
	class QUANTA_API RigidbodyCollection
	{
	private:
		Quanta::Collections::IdPool idPool;

		void SaveHandleToMemoryLocationMapping(RigidbodyHandle handle, RigidbodyMemoryLocation memLoc)
		{
			const size_t index = (size_t)(int)handle;

			// Ensure size
			if (index >= handleToMemoryLocation.size())
			{
				handleToMemoryLocation.resize(index + 1);
			}

			handleToMemoryLocation[index] = memLoc;
		}

	public:
		std::vector<RigidbodyMemoryLocation> handleToMemoryLocation;
		
		std::vector<RigidbodySet> bodySets;

		RigidbodyCollection(int expectedBodyCount)
		{
			idPool = {};
			handleToMemoryLocation = {};
			handleToMemoryLocation.reserve(expectedBodyCount);
			bodySets = {};

			// For now we only have 1 set. When sleeping is added we will use more.
			bodySets.push_back(RigidbodySet(expectedBodyCount));
		}

		RigidbodySet& GetActiveSet()
		{
			return bodySets[0];
		}

		const RigidbodySet& GetActiveSetReadOnly() const
		{
			return bodySets[0];
		}

		RigidbodyHandle Add(const RigidbodyDescription& desc, const Math::Pose& spawnPose)
		{
			RigidbodyHandle handle(idPool.Get());

			// Add to active bodies for now.
			// TODO: Add option to add sleeping body
			int index = GetActiveSet().Add(desc, spawnPose, handle);

			RigidbodyMemoryLocation memLoc(0, index);
			SaveHandleToMemoryLocationMapping(handle, memLoc);

			return handle;
		}

		// Adds the joint to the internal bookeeping arrays for the specified body.
		void AddAttachedJoint(const RigidbodyHandle rbHandle, const JointHandle jointHandle)
		{
			const RigidbodyMemoryLocation memLoc = handleToMemoryLocation[rbHandle];

			bodySets[memLoc.GetSetIndex()].attachedJoints[memLoc.GetIndex()].push_back(jointHandle);
		}

		// Removes the joint from the internal bookeeping arrays for the specified body.
		void RemoveAttachedJoint(const RigidbodyHandle rbHandle, const JointHandle jointHandle)
		{
			const RigidbodyMemoryLocation memLoc = handleToMemoryLocation[rbHandle];

			std::vector<JointHandle>& attachedJoints = bodySets[memLoc.GetSetIndex()].attachedJoints[memLoc.GetIndex()];

			// Remove swap back from attached joints vector.
			for (size_t i = 0; i < attachedJoints.size(); i++)
			{
				if (attachedJoints[i] == jointHandle)
				{
					attachedJoints[i] = std::move(attachedJoints.back());
					attachedJoints.pop_back();
					break;
				}
			}
		}

		void AddAttachedCollider(const RigidbodyHandle rbHandle, const ColliderHandle collider)
		{
			const RigidbodyMemoryLocation memLoc = handleToMemoryLocation[rbHandle];
			bodySets[memLoc.GetSetIndex()].attachedColliders[memLoc.GetIndex()].push_back(collider);
		}

		void RemoveAttachedCollider(const RigidbodyHandle rbHandle, const ColliderHandle collider)
		{
			const RigidbodyMemoryLocation memLoc = handleToMemoryLocation[rbHandle];

			std::vector<ColliderHandle>& attachedColliders = bodySets[memLoc.GetSetIndex()].attachedColliders[memLoc.GetIndex()];

			// Remove swap back from attached joints vector.
			for (size_t i = 0; i < attachedColliders.size(); i++)
			{
				if (attachedColliders[i] == collider)
				{
					attachedColliders[i] = std::move(attachedColliders.back());
					attachedColliders.pop_back();
					break;
				}
			}
		}

		// Gets a readonly list of the attached joints of this body.
		const std::vector<Quanta::JointHandle>& GetAttachedJoints(const RigidbodyHandle rbHandle) const
		{
			const RigidbodyMemoryLocation memLoc = handleToMemoryLocation[rbHandle];

			return bodySets[memLoc.GetSetIndex()].attachedJoints[memLoc.GetIndex()];
		}

		const std::vector<Quanta::ColliderHandle>& GetAttachedColliders(const RigidbodyHandle rbHandle) const
		{
			const RigidbodyMemoryLocation memLoc = handleToMemoryLocation[rbHandle];

			return bodySets[memLoc.GetSetIndex()].attachedColliders[memLoc.GetIndex()];
		}

		void Remove(const RigidbodyHandle handle)
		{
			// Remove Swap Back
			RigidbodyMemoryLocation memLoc = handleToMemoryLocation[handle];

			RigidbodySet& set = bodySets[memLoc.GetSetIndex()];

			const int index = memLoc.GetIndex();
			const int lastIndex = (int)set.Size() - 1;

			// If not the last one, we swap the last element to the removed element pos.
			if (index != lastIndex)
			{
				const RigidbodyHandle movedHandle = set.indexToHandle[lastIndex];

				set.currState[index] = std::move(set.currState[lastIndex]);
				set.vel[index] = std::move(set.vel[lastIndex]);
				set.prevVel[index] = std::move(set.vel[lastIndex]);
				set.collisionDetectionMode[index] = std::move(set.collisionDetectionMode[lastIndex]);
				set.localMassPose[index] = std::move(set.localMassPose[lastIndex]);
				set.prevPose[index] = std::move(set.prevPose[lastIndex]);
				set.attachedJoints[index] = std::move(set.attachedJoints[lastIndex]);
				set.attachedColliders[index] = std::move(set.attachedColliders[lastIndex]);
				set.indexToHandle[index] = movedHandle;

				handleToMemoryLocation[movedHandle] = memLoc;
			}

			set.currState.pop_back();
			set.vel.pop_back();
			set.prevVel.pop_back();
			set.prevPose.pop_back();

			set.collisionDetectionMode.pop_back();
			set.localMassPose.pop_back();
			set.attachedJoints.pop_back();
			set.attachedColliders.pop_back();
			set.indexToHandle.pop_back();

			// Invalidate the removed joint's handle.
			handleToMemoryLocation[handle].Invalidate();
			idPool.Release(handle);
		}

		RigidbodyRef GetRigidbodyReference(const RigidbodyHandle handle)
		{
			return RigidbodyRef(handle, *this);
		}

		bool RigidbodyExists(const RigidbodyHandle handle) const
		{
			return handle < handleToMemoryLocation.size() && handleToMemoryLocation[handle].IsValid();
		}

		void Clear()
		{
			for (int i = 0; i < bodySets.size(); i++)
			{
				RigidbodySet& set = bodySets[i];
				set.Clear();
			}

			bodySets.clear();
			bodySets.push_back(Quanta::RigidbodySet(1)); // TODO: Check later if correct.

			idPool.Clear();
		}
	};
}