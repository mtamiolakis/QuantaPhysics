#pragma once

#include<qtpch.h>

#include <Base.h>

#include "ParticleDescription.h"
#include "DistanceConstraintDescription.h"
#include "VolumeConstraintDescription.h"

#include "SoftPhysicsMaterialDescription.h"

namespace Quanta {

	struct SoftbodyDescription
	{
	public:
		std::vector<ParticleDescription> particles;

		std::vector<DistanceConstraintDescription> distanceConstraints;
		
		std::vector<VolumeConstraintDescription> volumeConstraints;

		std::vector<SoftPhysicsMaterialDescription> physicsMaterials;

		SoftbodyDescription();
	};
}