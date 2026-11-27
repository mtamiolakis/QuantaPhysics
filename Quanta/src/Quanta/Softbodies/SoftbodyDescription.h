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

	struct DihedralBendConstraintDescription
	{
		int particleAIndex = 0;
		int particleBIndex = 0;
		int particleCIndex = 0;
		int particleDIndex = 0;

		float restAngle = 0; // Dihedral bend angle, in radians

		int physicsMaterialIndex = 0;
	};

	struct QUANTA_API SoftPhysicsMaterialDescription {

		float volumeConstraintCompliance;
		float distanceConstraintCompliance;
		float dihedralBendConstraintCompliance;

		static SoftPhysicsMaterialDescription Default()
		{
			SoftPhysicsMaterialDescription m;

			m.volumeConstraintCompliance = 0.001f;
			m.distanceConstraintCompliance = 0.001f;
			m.dihedralBendConstraintCompliance = 0.001f;

			return m;
		}
	};

	struct QUANTA_API SoftbodyDescription
	{
	public:
		std::vector<ParticleDescription> particles;

		std::vector<DistanceConstraintDescription> distanceConstraints;
		
		std::vector<VolumeConstraintDescription> volumeConstraints;

		std::vector<DihedralBendConstraintDescription> dihedralBendConstraints;

		std::vector<SoftPhysicsMaterialDescription> physicsMaterials;

		float particleDamping = 0.1f;
		float gravityScale = 1.0f;

		float sleepVelocityThreshold = 0.1f;	// m/s: when no particle moves faster than this on average over sleepTime, the body may sleep.
		float sleepTime = 0.5f;					// s: how long it must stay that slow.

		SoftbodyDescription() {
			this->particles = {};
			this->distanceConstraints = {};
			this->volumeConstraints = {};
			this->dihedralBendConstraints = {};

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