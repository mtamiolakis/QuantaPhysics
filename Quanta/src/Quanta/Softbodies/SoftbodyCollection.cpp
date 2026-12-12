#include "qtpch.h"
#include <Quanta/Diagnostics/Assert.h>
#include <Quanta/Diagnostics/Log.h>

#include "SoftbodyCollection.h"

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Math/Math.h>
#include <Quanta/Handles/JointHandle.h>

#include <Quanta/Profiler/Profiler.h>

namespace Quanta
{

	void SoftbodyCollection::SaveHandleToMemoryLocationMapping(SoftbodyHandle handle, SoftbodyMemoryLocation memLoc)
	{
		const size_t index = (size_t)(int)handle;

		// Ensure size
		if (index >= handleToMemoryLocation.size())
		{
			handleToMemoryLocation.resize(index + 1);
		}

		handleToMemoryLocation[index] = memLoc;
	}

	SoftbodyCollection::SoftbodyCollection(int expectedBodyCount)
	{
		idPool = {};
		handleToMemoryLocation = {};
		handleToMemoryLocation.reserve(expectedBodyCount);

		// For now use 1 set. In the future we will create another one for sleeping bodies.
		bodySets = {};
		bodySets.push_back(SoftbodySet(expectedBodyCount));
		
	}

	SoftbodySet& SoftbodyCollection::GetActiveSet()
	{
		return bodySets[0];
	}

	const SoftbodySet& SoftbodyCollection::GetActiveSet() const
	{
		return bodySets[0];
	}

	SoftbodySet& SoftbodyCollection::GetOrCreateSet(int setIndex, int expectedBodyCount)
	{
		while ((int)bodySets.size() <= setIndex)
			bodySets.emplace_back(0);

		SoftbodySet& set = bodySets[setIndex];
		set.ReserveCapacity(expectedBodyCount);
		return set;
	}

	void SoftbodyCollection::ReleaseSet(int setIndex)
	{
		bodySets[setIndex].Clear();

		// TODO: If needed, also shrink memory of the set.
	}

	SoftbodyHandle SoftbodyCollection::Add(const SoftbodyDescription& desc, const Math::Pose& spawnPose)
	{
		SoftbodyHandle handle(idPool.Get());

		// Add to active bodies for now.
		// TODO: Add option to add sleeping body
		int index = GetActiveSet().Add(desc, spawnPose, handle);

		SoftbodyMemoryLocation memLoc(0, index);
		SaveHandleToMemoryLocationMapping(handle, memLoc);

#ifdef QT_ENABLE_DIAGNOSTICS
		// A body with constraints but some particles outside all of them: those fall away on their own, usually an import mistake.
		if (!desc.distanceConstraints.empty() || !desc.tetrahedronVolumeConstraints.empty() || !desc.dihedralBendConstraints.empty()
			|| !desc.segmentBendConstraints.empty() || !desc.tetrahedronElasticityConstraints.empty())
		{
			std::vector<uint8_t> used(desc.particles.size(), 0);
			auto mark = [&](int i) { if (i >= 0 && (size_t)i < used.size()) used[i] = 1; };

			for (const DistanceConstraintDescription& c : desc.distanceConstraints)
			{
				mark(c.particleAIndex);
				mark(c.particleBIndex);
			}
			for (const TetrahedronVolumeConstraintDescription& c : desc.tetrahedronVolumeConstraints)
			{
				mark(c.particleAIndex);
				mark(c.particleBIndex);
				mark(c.particleCIndex);
				mark(c.particleDIndex);
			}
			for (const DihedralBendConstraintDescription& c : desc.dihedralBendConstraints)
			{
				mark(c.particleAIndex);
				mark(c.particleBIndex);
				mark(c.particleCIndex);
				mark(c.particleDIndex);
			}
			for (const SegmentBendConstraintDescription& c : desc.segmentBendConstraints)
			{
				mark(c.particleAIndex);
				mark(c.particleBIndex);
				mark(c.particleCIndex);
			}
			for (const TetrahedronElasticityConstraintDescription& c : desc.tetrahedronElasticityConstraints)
			{
				mark(c.particleAIndex);
				mark(c.particleBIndex);
				mark(c.particleCIndex);
				mark(c.particleDIndex);
			}

			const size_t loose = (size_t)std::count(used.begin(), used.end(), (uint8_t)0);
			if (loose > 0)
				QT_LOG_WARNING("Softbody %d: %zu of %zu particles aren't part of any constraint, so they move on their own", (int)handle, loose, desc.particles.size());
		}
#endif

		return handle;
	}

	void SoftbodyCollection::Remove(const SoftbodyHandle handle)
	{
		// Remove Swap Back
		SoftbodyMemoryLocation& memLoc = GetMemoryLocation(handle);
		SoftbodySet& set = bodySets[memLoc.GetSetIndex()];

		SoftbodyHandle swappedBodyHandle;
		if (set.RemoveAtSwapBack(memLoc.GetIndex(), swappedBodyHandle))
		{
			// Fix the swapped body handle (index -> removed body index)
			if (swappedBodyHandle.IsValid())
				handleToMemoryLocation[swappedBodyHandle].SetIndex(memLoc.GetIndex());

			// Invalidate the removed body's memory location.
			handleToMemoryLocation[handle].Invalidate();

			idPool.Release(handle);
		}
	}

	void SoftbodyCollection::MoveToSet(const SoftbodyHandle handle, const int toSetIndex)
	{
		SoftbodyMemoryLocation& location = handleToMemoryLocation[handle];
		const int fromSetIndex = location.GetSetIndex();
		const int index = location.GetIndex();

		if (fromSetIndex == toSetIndex)
			return;

		QT_ASSERT(toSetIndex < (int)bodySets.size(), "Moving a softbody to a set that doesn't exist");

		SoftbodySet& from = bodySets[fromSetIndex];
		SoftbodySet& to = bodySets[toSetIndex];

		const uint32_t newIndex = to.AddFrom(from, index);

		SoftbodyHandle swapped;
		from.RemoveAtSwapBack(index, swapped);

		if (swapped.IsValid())
			handleToMemoryLocation[swapped].SetIndex(index);

		location = SoftbodyMemoryLocation(toSetIndex, (int)newIndex);
	}

	// Adds the joint to the internal bookeeping arrays for the specified body.
	void SoftbodyCollection::AddAttachedJoint(const SoftbodyHandle handle, const JointHandle joint)
	{
		GetInternalSoftbody(handle).attachedJoints.push_back(joint);
	}

	// Removes the joint from the internal bookeeping arrays for the specified body.
	void SoftbodyCollection::RemoveAttachedJoint(const SoftbodyHandle handle, const JointHandle joint)
	{
		std::vector<JointHandle>& attachedJoints = GetInternalSoftbody(handle).attachedJoints;

		// Remove swap back from attached joints vector.
		for (size_t i = 0; i < attachedJoints.size(); i++)
		{
			if (attachedJoints[i] == joint)
			{
				attachedJoints[i] = std::move(attachedJoints.back());
				attachedJoints.pop_back();
				break;
			}
		}
	}

	void SoftbodyCollection::AddAttachedCollider(const SoftbodyHandle handle, const ColliderHandle collider)
	{
		GetInternalSoftbody(handle).attachedColliders.push_back(collider);
	}

	void SoftbodyCollection::RemoveAttachedCollider(const SoftbodyHandle handle, const ColliderHandle collider)
	{
		std::vector<ColliderHandle>& attachedColliders = GetInternalSoftbody(handle).attachedColliders;

		// Remove swap back from attached colliders vector.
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
	const std::vector<JointHandle>& SoftbodyCollection::GetAttachedJoints(const SoftbodyHandle handle) const
	{
		return GetInternalSoftbody(handle).attachedJoints;
	}

	const std::vector<ColliderHandle>& SoftbodyCollection::GetAttachedColliders(const SoftbodyHandle handle) const
	{
		return GetInternalSoftbody(handle).attachedColliders;
	}

	bool SoftbodyCollection::SoftbodyExists(const SoftbodyHandle handle) const
	{
		return handle >= 0 && handle < handleToMemoryLocation.size() && handleToMemoryLocation[handle].IsValid();
	}

	bool SoftbodyCollection::IsSoftbodySleeping(const SoftbodyHandle handle) const
	{
		return GetMemoryLocation(handle).GetSetIndex() != 0;
	}

	bool SoftbodyCollection::IsSoftbodySleepCandidate(const SoftbodyHandle handle) const
	{
		return GetInternalActivity(handle).sleepCandidate;
	}

	void SoftbodyCollection::Clear()
	{
		for (int i = 0; i < bodySets.size(); i++)
		{
			SoftbodySet& set = bodySets[i];
			set.Clear();
		}

		bodySets.clear();
		bodySets.push_back(SoftbodySet(1)); // TODO: Check later if correct.
		dirtyColliders.clear();

		idPool.Clear();
	}
}