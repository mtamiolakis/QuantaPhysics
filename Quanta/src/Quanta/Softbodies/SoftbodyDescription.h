#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>

namespace Quanta {

	struct ParticleDescription
	{
		Math::Vector3 position;

		float inverseMass;
	};

	struct DistanceConstraintDescription
	{
		int particleAIndex = 0;
		int particleBIndex = 0;

		float restDistance = 0;

		int physicsMaterialIndex = 0;
	};

	struct VolumeConstraintDescription
	{
		int particleAIndex = 0;
		int particleBIndex = 0;
		int particleCIndex = 0;
		int particleDIndex = 0;

		float restVolume = 0;

		int physicsMaterialIndex = 0;
	};

	struct QUANTA_API SoftPhysicsMaterialDescription {

		float volumeConstraintCompliance;
		float distanceConstraintCompliance;

		static SoftPhysicsMaterialDescription Default()
		{
			SoftPhysicsMaterialDescription m;

			m.volumeConstraintCompliance = 0.001f;
			m.distanceConstraintCompliance = 0.001f;

			return m;
		}
	};

	struct QUANTA_API SoftbodyDescription
	{
	public:
		std::vector<ParticleDescription> particles;

		std::vector<DistanceConstraintDescription> distanceConstraints;
		
		std::vector<VolumeConstraintDescription> volumeConstraints;

		std::vector<SoftPhysicsMaterialDescription> physicsMaterials;

		float particleDamping = 0.05f;
		float gravityScale = 1.0f;

		float sleepVelocityThreshold = 0.2f;  // The velocity under which a body can sleep.
		uint8_t sleepTimestepsThreshold = 20; // How many timesteps a body should be under the sleep velocity threshold in order to sleep.

		SoftbodyDescription() {
			this->particles = {};
			this->distanceConstraints = {};
			this->volumeConstraints = {};

			this->physicsMaterials = {};
			this->physicsMaterials.push_back(SoftPhysicsMaterialDescription::Default());
		}

		Math::Bounds ComputeBounds() const
		{
			Math::Bounds b = {};

			for(int i=0; i<particles.size(); i++)
			{
				b.Encapsulate(particles[i].position);
			}

			return b;
		}
	};
}