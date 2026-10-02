#include "qtpch.h"

#include "SoftbodyRef.h"

#include <Quanta/Softbodies/SoftbodyCollection.h>

namespace Quanta
{

	SoftbodyRef::SoftbodyRef(SoftbodyHandle handle, SoftbodyCollection& collection)
		: handle(handle), collection(&collection)
	{
	}

	const SoftbodyHandle& Quanta::SoftbodyRef::GetHandle() const
	{
		return handle;
	}

	const SoftbodyMemoryLocation& SoftbodyRef::GetMemoryLocation() const
	{
		return collection->handleToMemoryLocation[handle.value];
	}

	DistanceConstraintRef SoftbodyRef::GetDistanceConstraintRef(int index) const
	{
		return DistanceConstraintRef(handle, index, *collection);
	}

	VolumeConstraintRef SoftbodyRef::GetVolumeConstraintRef(int index) const
	{
		return VolumeConstraintRef(handle, index, *collection);
	}


	DistanceConstraintRef::DistanceConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, SoftbodyCollection& collection)
		: handle(bodyHandle), collection(&collection), index(constraintIndex)
	{
	}

	VolumeConstraintRef::VolumeConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, SoftbodyCollection& collection)
		: handle(bodyHandle), collection(&collection), index(constraintIndex)
	{}

}