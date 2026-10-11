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
	
		// Adds the joint to the internal bookeeping arrays for the specified body.
		void AddAttachedJoint(const SoftbodyHandle sbHandle, const JointHandle jointHandle)
		{
			const SoftbodyMemoryLocation memLoc = handleToMemoryLocation[sbHandle];

			bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].attachedJoints.push_back(jointHandle);
		}

		// Removes the joint from the internal bookeeping arrays for the specified body.
		void RemoveAttachedJoint(const SoftbodyHandle sbHandle, const JointHandle jointHandle)
		{
			const SoftbodyMemoryLocation memLoc = handleToMemoryLocation[sbHandle];

			std::vector<JointHandle>& attachedJoints = bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].attachedJoints;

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

		void Remove(const SoftbodyHandle& handle);

		SoftbodyRef GetSoftbodyReference(const SoftbodyHandle& handle);

		bool SoftbodyExists(const SoftbodyHandle& handle) const;

		void ApplyPendingChanges();

		void Clear();
	};


}