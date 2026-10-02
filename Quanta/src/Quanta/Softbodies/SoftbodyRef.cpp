#include "qtpch.h"

#include "SoftbodyRef.h"

#include <Quanta/Softbodies/SoftbodyCollection.h>

namespace Quanta
{
	SoftbodyRef::SoftbodyRef()
		: handle(0), collection()
	{}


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
		return collection->handleToMemoryLocation[handle];
	}

	bool SoftbodyRef::IsValid() const
	{
		return collection!= nullptr && collection->SoftbodyExists(handle);
	}

	int SoftbodyRef::ParticleCount() const
	{
		SoftbodyMemoryLocation memLoc = GetMemoryLocation();
		return collection->bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].ParticleCount();
	}

	int SoftbodyRef::DistanceConstraintCount() const
	{
		SoftbodyMemoryLocation memLoc = GetMemoryLocation();
		return collection->bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].DistanceConstraintCount();
	}

	int SoftbodyRef::VolumeConstraintCount() const
	{
		SoftbodyMemoryLocation memLoc = GetMemoryLocation();
		return collection->bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].VolumeConstraintCount();
	}

	Math::Vector3* SoftbodyRef::GetInternalParticlePositions() const
	{
		SoftbodyMemoryLocation memLoc = GetMemoryLocation();
		return collection->bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].pos.data();
	}

	DistanceConstraint* SoftbodyRef::GetInternalDistanceConstraints() const
	{
		SoftbodyMemoryLocation memLoc = GetMemoryLocation();
		return collection->bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].distanceConstraints.data();
	}

	VolumeConstraint* SoftbodyRef::GetInternalVolumeConstraints() const
	{
		SoftbodyMemoryLocation memLoc = GetMemoryLocation();
		return collection->bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()].volumeConstraints.data();
	}

	ParticleRef SoftbodyRef::GetParticleRef(int index) const
	{
		return ParticleRef(handle, index, *collection);
	}

	DistanceConstraintRef SoftbodyRef::GetDistanceConstraintRef(int index) const
	{
		return DistanceConstraintRef(handle, index, *collection);
	}

	VolumeConstraintRef SoftbodyRef::GetVolumeConstraintRef(int index) const
	{
		return VolumeConstraintRef(handle, index, *collection);
	}

	ParticleRef::ParticleRef(SoftbodyHandle bodyHandle, int constraintIndex, SoftbodyCollection& collection)
		: handle(bodyHandle), collection(&collection), index(constraintIndex)
	{
	}

	DistanceConstraintRef::DistanceConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, SoftbodyCollection& collection)
		: handle(bodyHandle), collection(&collection), index(constraintIndex)
	{
	}

	VolumeConstraintRef::VolumeConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, SoftbodyCollection& collection)
		: handle(bodyHandle), collection(&collection), index(constraintIndex)
	{
	}
}