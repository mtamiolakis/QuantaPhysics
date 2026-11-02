#include "qtpch.h"

#include "SoftbodyCollection.h"

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Math/Math.h>
#include <Quanta/Handles/JointHandle.h>

#include <Quanta/Profiler/Profiler.h>

namespace Quanta
{

	void Quanta::SoftbodyCollection::SaveHandleToMemoryLocationMapping(SoftbodyHandle handle, SoftbodyMemoryLocation memLoc)
	{
		const size_t index = (size_t)(int)handle;

		// Ensure size
		if (index >= handleToMemoryLocation.size())
		{
			handleToMemoryLocation.resize(index + 1);
		}

		handleToMemoryLocation[index] = memLoc;
	}

	Quanta::SoftbodyCollection::SoftbodyCollection(int expectedBodyCount)
	{
		idPool = {};
		handleToMemoryLocation = {};
		handleToMemoryLocation.reserve(expectedBodyCount);

		// For now use 1 set. In the future we will create another one for sleeping bodies.
		bodySets = {};
		bodySets.push_back(Quanta::SoftbodySet(expectedBodyCount));
	}

	Quanta::SoftbodySet& Quanta::SoftbodyCollection::GetActiveSet()
	{
		return bodySets[0];
	}

	const SoftbodySet& SoftbodyCollection::GetActiveSetReadOnly() const
	{
		return bodySets[0];
	}

	Quanta::SoftbodyHandle Quanta::SoftbodyCollection::Add(const SoftbodyDescription& desc, const Math::Pose& spawnPose)
	{
		Quanta::SoftbodyHandle handle(idPool.Get());

		// Add to active bodies for now.
		// TODO: Add option to add sleeping body
		int index = GetActiveSet().Add(desc, spawnPose, handle);

		Quanta::SoftbodyMemoryLocation memLoc(0, index);
		SaveHandleToMemoryLocationMapping(handle, memLoc);

		return handle;
	}

	// Adds the joint to the internal bookeeping arrays for the specified body.
	void Quanta::SoftbodyCollection::AddAttachedJoint(const SoftbodyHandle sbHandle, const JointHandle jointHandle)
	{
		const Quanta::SoftbodyMemoryLocation memLoc = handleToMemoryLocation[sbHandle];

		bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].attachedJoints.push_back(jointHandle);
	}

	void SoftbodyCollection::AddAttachedCollider(const SoftbodyHandle sbHandle, const ColliderHandle colHandle)
	{
		const SoftbodyMemoryLocation memLoc = handleToMemoryLocation[sbHandle];

		bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].attachedColliders.push_back(colHandle);
	}


	// Removes the joint from the internal bookeeping arrays for the specified body.
	void Quanta::SoftbodyCollection::RemoveAttachedJoint(const SoftbodyHandle sbHandle, const JointHandle jointHandle)
	{
		const Quanta::SoftbodyMemoryLocation memLoc = handleToMemoryLocation[sbHandle];

		std::vector<Quanta::JointHandle>& attachedJoints = bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].attachedJoints;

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

	void SoftbodyCollection::RemoveAttachedCollider(const SoftbodyHandle sbHandle, const ColliderHandle colHandle)
	{
		const SoftbodyMemoryLocation memLoc = handleToMemoryLocation[sbHandle];

		std::vector<ColliderHandle>& attachedColliders = bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].attachedColliders;

		// Remove swap back from attached joints vector.
		for (size_t i = 0; i < attachedColliders.size(); i++)
		{
			if (attachedColliders[i] == colHandle)
			{
				attachedColliders[i] = std::move(attachedColliders.back());
				attachedColliders.pop_back();
				break;
			}
		}
	}

	const std::vector<Quanta::ColliderHandle>& SoftbodyCollection::GetAttachedColliders(const SoftbodyHandle sbHandle) const
	{
		const SoftbodyMemoryLocation memLoc = handleToMemoryLocation[sbHandle];

		return bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].attachedColliders;
	}


	// Gets a readonly list of the attached joints of this body.
	const std::vector<Quanta::JointHandle>& Quanta::SoftbodyCollection::GetAttachedJoints(const SoftbodyHandle sbHandle) const
	{
		const Quanta::SoftbodyMemoryLocation memLoc = handleToMemoryLocation[sbHandle];

		return bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].attachedJoints;
	}

	// Removes the body. (Does not remove any attached joints)
	void Quanta::SoftbodyCollection::Remove(const SoftbodyHandle handle)
	{
		// Remove Swap Back
		SoftbodyMemoryLocation memLoc = handleToMemoryLocation[handle];

		SoftbodySet& set = bodySets[memLoc.GetSetIndex()];

		const int index = memLoc.GetIndex();
		const int lastIndex = (int)set.Size() - 1;

		// If not the last one, we swap the last element to the removed element pos.
		if (index != lastIndex)
		{
			const SoftbodyHandle movedHandle = set.indexToHandle[lastIndex];

			set.bodies[index] = std::move(set.bodies[lastIndex]);
			set.indexToHandle[index] = movedHandle;

			handleToMemoryLocation[movedHandle] = memLoc;
		}

		set.bodies.pop_back();
		set.indexToHandle.pop_back();

		// Invalidate the removed joint's handle.
		handleToMemoryLocation[handle].Invalidate();
		idPool.Release(handle);
	}

	bool Quanta::SoftbodyCollection::SoftbodyExists(const SoftbodyHandle handle) const {
		return handle < handleToMemoryLocation.size() && handleToMemoryLocation[handle].IsValid();
	}

	void Quanta::SoftbodyCollection::ApplyPendingChanges()
	{
		// Apply material changes to bodies in active set.
		// The material changes in bodies of other sets will be applied
		// when they get active.
		SoftbodySet& activeSet = GetActiveSet();
		for (int sbi = 0; sbi < activeSet.Size(); sbi++)
		{
			if (activeSet.bodies[sbi].materialsChanged)
			{
				activeSet.bodies[sbi].materialsChanged = false;
				activeSet.bodies[sbi].ApplyMaterialProperties();
			}
		}
	}

	void Quanta::SoftbodyCollection::Clear()
	{
		for (int i = 0; i < bodySets.size(); i++)
		{
			SoftbodySet& set = bodySets[i];
			set.Clear();
		}
	
		bodySets.clear();
		bodySets.push_back(Quanta::SoftbodySet(1)); // TODO: Check later if correct.

		idPool.Clear();
	}

	Softbody& SoftbodyCollection::GetInternalSoftbody(const SoftbodyHandle handle)
	{
		const SoftbodyMemoryLocation& memLoc = handleToMemoryLocation[handle];

		return bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()];
	}

	const Softbody& SoftbodyCollection::GetInternalSoftbody(const SoftbodyHandle handle) const
	{
		const SoftbodyMemoryLocation& memLoc = handleToMemoryLocation[handle];

		return bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()];
	}
}