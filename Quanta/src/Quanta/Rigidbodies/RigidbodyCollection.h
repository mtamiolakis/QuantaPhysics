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

		RigidbodyHandle Add(const RigidbodyDescription& desc, const Math::Pose& spawnPose)
		{
			RigidbodyHandle handle(idPool.Get());

			// Add to active bodies for now.
			// TODO: Add option to add sleeping body
			int index = GetActiveSet().Add(desc, spawnPose, handle);

			RigidbodyMemoryLocation memLoc(0, index);
			handleToMemoryLocation.push_back(memLoc);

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

		void Remove(const RigidbodyHandle& handle)
		{

		}

		RigidbodyRef GetRigidbodyReference(const RigidbodyHandle& handle)
		{
			return RigidbodyRef(handle, *this);
		}

		bool RigidbodyExists(const RigidbodyHandle& handle) const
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