#pragma once

#include <QUANTA_API.h>

#include <Quanta/Softbodies/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyMemoryLocation.h>
#include <Quanta/Math/Vector3.h>

namespace Quanta
{
	class SoftbodyCollection;
	struct DistanceConstraint;
	struct VolumeConstraint;

	class QUANTA_API ParticleRef
	{
	private:
		SoftbodyHandle handle;
		SoftbodyCollection* collection;
		int index;
	public:
		ParticleRef(SoftbodyHandle bodyHandle, int constraintIndex, SoftbodyCollection& collection);
	};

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
		SoftbodyRef();

		SoftbodyRef(SoftbodyHandle handle, SoftbodyCollection& collection);

		const SoftbodyHandle& GetHandle() const;

		const SoftbodyMemoryLocation& GetMemoryLocation() const;

		bool IsValid() const;

		int SoftbodyRef::ParticleCount() const;

		int SoftbodyRef::DistanceConstraintCount() const;

		int SoftbodyRef::VolumeConstraintCount() const;

		// Used to get the internal particle positions array.
		// Particles here may be reordered to increase performance.
		// Use the GetParticleRef(int) function to get a particle
		// based on the initial index of it.
		Math::Vector3* GetInternalParticlePositions() const;

		// Used to get the internal distance constraint array.
		// Distance Constraints here may be reordered to increase performance.
		// Use the GetDistanceConstraintRef(int) function to get a distance constraint
		// based on the initial index of it.
		DistanceConstraint* GetInternalDistanceConstraints() const;

		// Used to get the internal volume constraint array.
		// Volume Constraints here may be reordered to increase performance.
		// Use the GetVolumeConstraintRef(int) function to get a volume constraint
		// based on the initial index of it.
		VolumeConstraint* GetInternalVolumeConstraints() const;

		ParticleRef SoftbodyRef::GetParticleRef(int index) const;

		DistanceConstraintRef GetDistanceConstraintRef(int index) const;

		VolumeConstraintRef GetVolumeConstraintRef(int index) const;
	};
}