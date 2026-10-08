#pragma once

#include "QUANTA_API.h"

namespace Quanta {

	struct QUANTA_API SoftbodyHandle
	{
	private: 
		uint32_t value;
	public:

		SoftbodyHandle(int);

		int GetIndex() const;

		operator int() const;
		bool operator==(const SoftbodyHandle&) const;
		bool operator!=(const SoftbodyHandle&) const;
	};

	struct QUANTA_API ParticleHandle
	{
		int value;

		ParticleHandle(int);

		operator int() const;
		bool operator==(const ParticleHandle&) const;
		bool operator!=(const ParticleHandle&) const;
	};

	struct QUANTA_API DistanceConstraintHandle
	{
		int value;

		DistanceConstraintHandle(int);

		operator int() const;
		bool operator==(const DistanceConstraintHandle&) const;
		bool operator!=(const DistanceConstraintHandle&) const;
	};

	struct QUANTA_API VolumeConstraintHandle
	{
		int value;

		VolumeConstraintHandle(int);

		operator int() const;
		bool operator==(const VolumeConstraintHandle&) const;
		bool operator!=(const VolumeConstraintHandle&) const;
	};
}