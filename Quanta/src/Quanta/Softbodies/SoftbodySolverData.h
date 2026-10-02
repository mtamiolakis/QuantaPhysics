#pragma once

#include <Quanta/Softbodies/SoftbodyDescription.h>

#include <Quanta/Math/Vector3.h>

namespace Quanta
{
	struct alignas(16) Particle
	{
		// Predicted Position
		Quanta::Math::Vector3 predPos;

		// Inverse mass
		float invMass;
	};

	struct DistanceConstraint
	{
		uint32_t a, b; // Particle indices

		float restDistance;
		float compliance;
	};

	struct VolumeConstraint
	{
		uint32_t a, b, c, d; // Particle indices

		float restVolume;
		float compliance;
	};

	struct Softbody
	{
		// Particle positions
		std::vector<Quanta::Math::Vector3> pos;
		std::vector<Particle> predictedPos;

		// Velocity
		std::vector<Quanta::Math::Vector3> vel;

		// Constraints
		std::vector<DistanceConstraint> distanceConstraints;
		std::vector<VolumeConstraint> volumeConstraints;

		Softbody(const SoftbodyDescription& desc)
		{
			// Reserve memory
			pos.reserve(desc.particles.size());
			predictedPos.reserve(desc.particles.size());
			vel.reserve(desc.particles.size());
			distanceConstraints.reserve(desc.distanceConstraints.size());
			volumeConstraints.reserve(desc.volumeConstraints.size());

			// Add data from description
			
			// Particles
			for (int i = 0; i < desc.particles.size(); i++)
			{
				const ParticleDescription& pDesc = desc.particles[i];

				// TODO: Apply spawnPose
				pos.push_back(pDesc.position);
				predictedPos.push_back({ pDesc.position, pDesc.inverseMass });
				vel.push_back(Math::Vector3::Zero());
			}

			// TODO: Distance & Volume Constraints
		}

		inline int ParticleCount() const
		{
			return pos.size();
		}

		inline int DistanceConstraintCount() const
		{
			return distanceConstraints.size();
		}

		inline int VolumeConstraintCount() const
		{
			return volumeConstraints.size();
		}
	};
}