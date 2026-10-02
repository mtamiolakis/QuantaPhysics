#pragma once

#include <QUANTA_API.h>

#include <Quanta/Softbodies/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyMemoryLocation.h>

namespace Quanta
{
	struct SoftbodyCollection; // We declare only it to avoid include order problems.

	class QUANTA_API DistanceConstraintRef
	{
	private:
		SoftbodyHandle handle;
		SoftbodyCollection* collection;
		int index;
	public:
		DistanceConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, SoftbodyCollection& collection);
	};

	class QUANTA_API VolumeConstraintRef
	{
	private:
		SoftbodyHandle handle;
		SoftbodyCollection* collection;
		int index;

	public:
		VolumeConstraintRef(SoftbodyHandle bodyHandle, int constraintIndex, SoftbodyCollection& collection);
	};

	class QUANTA_API SoftbodyRef
	{
	private:
		SoftbodyHandle handle;
		SoftbodyCollection* collection;
	public:
		SoftbodyRef(SoftbodyHandle handle, SoftbodyCollection& collection);

		const SoftbodyHandle& GetHandle() const;

		const SoftbodyMemoryLocation& GetMemoryLocation() const;

		DistanceConstraintRef GetDistanceConstraintRef(int index) const;

		VolumeConstraintRef GetVolumeConstraintRef(int index) const;
	};
}