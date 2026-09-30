#pragma once

#include <Quanta/Softbodies/ParticleDescription.h>
#include <Quanta/Softbodies/DistanceConstraintDescription.h>
#include <Quanta/Softbodies/VolumeConstraintDescription.h>

#include <Quanta/Softbodies/SoftPhysicsMaterialDescription.h>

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