#include "qtpch.h"

#include "SoftbodyCollection.h"

#include <Quanta/Softbodies/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyRef.h>
#include <Quanta/Math/Pose.h>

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
