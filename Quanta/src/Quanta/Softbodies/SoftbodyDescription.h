#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>

#include <Quanta/Softbodies/ParticleDescription.h>
#include <Quanta/Softbodies/DistanceConstraintDescription.h>
#include <Quanta/Softbodies/VolumeConstraintDescription.h>

#include <Quanta/Softbodies/SoftPhysicsMaterialDescription.h>

namespace Quanta {

	struct QUANTA_API SoftbodyDescription
	{
	public:
		std::vector<ParticleDescription> particles;

		std::vector<DistanceConstraintDescription> distanceConstraints;
		
		std::vector<VolumeConstraintDescription> volumeConstraints;

		std::vector<SoftPhysicsMaterialDescription> physicsMaterials;

		SoftbodyDescription();
	};
}