#include "qtpch.h"

#include "SoftbodyCollection.h"

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyRef.h>
#include <Quanta/Math/Math.h>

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

Quanta::SoftbodyHandle Quanta::SoftbodyCollection::Add(const SoftbodyDescription& desc, const Math::Pose& spawnPose)
{
	SoftbodyHandle handle(idPool.Get());

	// Add to active bodies for now.
	// TODO: Add option to add sleeping body
	int index = GetActiveSet().Add(desc, spawnPose, handle);

	SoftbodyMemoryLocation memLoc(0, index);
	handleToMemoryLocation.push_back(memLoc);

	return handle;
}

void Quanta::SoftbodyCollection::Remove(const SoftbodyHandle& handle)
{

}

Quanta::SoftbodyRef Quanta::SoftbodyCollection::GetSoftbodyReference(const SoftbodyHandle& handle)
{
	assert(SoftbodyExists(handle));

	return SoftbodyRef(handle, *this);
}

bool Quanta::SoftbodyCollection::SoftbodyExists(const SoftbodyHandle& handle) const {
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
