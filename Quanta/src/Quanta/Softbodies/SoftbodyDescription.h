#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Pose.h>

#include <Quanta/Softbodies/ParticleDescription.h>
#include <Quanta/Softbodies/DistanceConstraintDescription.h>
#include <Quanta/Softbodies/VolumeConstraintDescription.h>

#include <Quanta/Softbodies/SoftPhysicsMaterialDescription.h>

namespace Quanta {

	struct QUANTA_API SoftbodyDescription
	{
	public:
		//Math::Pose spawnPose;
		//Quanta::Math::Vector3 position;
		//Quanta::Math::quater

		std::vector<ParticleDescription> particles;

		std::vector<DistanceConstraintDescription> distanceConstraints;
		
		std::vector<VolumeConstraintDescription> volumeConstraints;

		std::vector<SoftPhysicsMaterialDescription> physicsMaterials;

		SoftbodyDescription();
	};
}