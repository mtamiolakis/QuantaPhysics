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

	struct TetrahedronVolumeConstraintDescription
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

	// Resists bending between two segments that share a particle.
	// Keeps the middle particle at 'restHeight' from the three particles' centroid.
	struct SegmentBendConstraintDescription
	{
		// Segments are (A-B) and (B-C)
		int particleAIndex = 0;
		int particleBIndex = 0;
		int particleCIndex = 0;

		float restHeight = 0;       // The middle particle's distance from the centroid at rest, in metres

		int physicsMaterialIndex = 0;
	};

	struct QUANTA_API SoftPhysicsMaterialDescription {

		float tetrahedronVolumeConstraintCompliance;
		float distanceConstraintCompliance;
		float dihedralBendConstraintCompliance;
		float segmentBendConstraintCompliance;

		static SoftPhysicsMaterialDescription Default()
		{
			SoftPhysicsMaterialDescription m;

			m.tetrahedronVolumeConstraintCompliance = 0.0001f;
			m.distanceConstraintCompliance = 0.1f;
			m.dihedralBendConstraintCompliance = 100.0f;
			m.segmentBendConstraintCompliance = 0.01f;

			return m;
		}
	};

	struct QUANTA_API SoftbodyDescription
	{
	public:
		std::vector<ParticleDescription> particles;

		std::vector<DistanceConstraintDescription> distanceConstraints;
		
		std::vector<TetrahedronVolumeConstraintDescription> tetrahedronVolumeConstraints;

		std::vector<DihedralBendConstraintDescription> dihedralBendConstraints;

		std::vector<SegmentBendConstraintDescription> segmentBendConstraints;

		std::vector<SoftPhysicsMaterialDescription> physicsMaterials;

		float particleDamping = 0.1f;
		float gravityScale = 1.0f;

		float sleepVelocityThreshold = 0.1f;	// m/s: when no particle moves faster than this on average over sleepTime, the body may sleep.
		float sleepTime = 0.5f;					// s: how long it must stay that slow.

		SoftbodyDescription() {
			this->particles = {};
			this->distanceConstraints = {};
			this->tetrahedronVolumeConstraints = {};
			this->dihedralBendConstraints = {};
			this->segmentBendConstraints = {};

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