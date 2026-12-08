#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Diagnostics/Assert.h>
#include <Quanta/Collections/Span.h>

namespace Quanta {

	struct ParticleDescription
	{
		Math::Vector3 position;

		float mass = 1.0f;
		bool pinned = false;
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

	// Stable Neo-Hookean elasticity of a tetrahedron (Macklin & Müller 2021).
	struct TetrahedronElasticityConstraintDescription
	{
		int particleAIndex = 0;
		int particleBIndex = 0;
		int particleCIndex = 0;
		int particleDIndex = 0;

		Math::Matrix3x3 invRestEdges = Math::Matrix3x3::Identity();   // Inverse of the rest edge matrix [b - a, c - a, d - a]
		float restVolume = 0;

		int physicsMaterialIndex = 0;

		// The rest shape from the corners' rest positions, in the body's local space.
		// The rest shape from the corners' rest positions, in the body's local space.
		static TetrahedronElasticityConstraintDescription FromRestPositions(int a, int b, int c, int d,
			const Math::Vector3& pa, const Math::Vector3& pb, const Math::Vector3& pc, const Math::Vector3& pd, int physicsMaterialIndex = 0)
		{
			TetrahedronElasticityConstraintDescription desc;
			desc.particleAIndex = a;
			desc.particleBIndex = b;
			desc.particleCIndex = c;
			desc.particleDIndex = d;
			desc.physicsMaterialIndex = physicsMaterialIndex;

			const Math::Vector3 e0 = pb - pa;
			const Math::Vector3 e1 = pc - pa;
			const Math::Vector3 e2 = pd - pa;

			// A flat tetrahedron keeps the defaults (no volume), which validation rejects.
			const float determinant = Math::Vector3::Dot(e0, Math::Vector3::Cross(e1, e2));
			if (determinant == 0.0f)
				return desc;

			desc.invRestEdges = Math::Matrix3x3(e0, e1, e2).Inversed();
			desc.restVolume = std::abs(determinant) / 6.0f;
			return desc;
		}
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
		float tetrahedronElasticityYoungModulus;          // Pa: resistance to stretching and shearing
		float tetrahedronElasticityPoissonRatio;          // In (0, 0.5): how much it keeps its volume, closer to 0.5 is less compressible
		float tetrahedronElasticityHydrostaticDamping;    // s: resistance to fast volume change, 0 for none
		float tetrahedronElasticityDeviatoricDamping;     // s: resistance to fast shape change, 0 for none

		static SoftPhysicsMaterialDescription Default()
		{
			SoftPhysicsMaterialDescription m;

			m.tetrahedronVolumeConstraintCompliance = 0.0001f;
			m.distanceConstraintCompliance = 0.1f;
			m.dihedralBendConstraintCompliance = 100.0f;
			m.segmentBendConstraintCompliance = 0.01f;
			m.tetrahedronElasticityYoungModulus = 50000.0f;
			m.tetrahedronElasticityPoissonRatio = 0.45f;
			m.tetrahedronElasticityHydrostaticDamping = 0.0f;
			m.tetrahedronElasticityDeviatoricDamping = 0.0f;

			return m;
		}
	};

	// A set of particles: for selecting and pinning. 
	// Groups may overlap.
	struct ParticleGroupDescription
	{
		std::vector<uint32_t> particles;
	};

	struct QUANTA_API SoftbodyDescription
	{
	public:
		std::vector<ParticleDescription> particles;

		std::vector<DistanceConstraintDescription> distanceConstraints;
		
		std::vector<TetrahedronVolumeConstraintDescription> tetrahedronVolumeConstraints;

		std::vector<DihedralBendConstraintDescription> dihedralBendConstraints;

		std::vector<SegmentBendConstraintDescription> segmentBendConstraints;

		std::vector<TetrahedronElasticityConstraintDescription> tetrahedronElasticityConstraints;

		std::vector<ParticleGroupDescription> particleGroups;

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
			this->tetrahedronElasticityConstraints = {};

			this->particleGroups = {};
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

		// Pins the particles, so they stay at their spawn position.
		void PinParticles(Collections::Span<uint32_t> indices)
		{
			for (const uint32_t particle : indices)
			{
				QT_ASSERT(particle < particles.size(), "Pinning a particle that doesn't exist");
				particles[particle].pinned = true;
			}
		}

		// Removes the particles, constraints and groups, keeping the materials and settings.
		void ClearGeometry()
		{
			particles.clear();
			distanceConstraints.clear();
			tetrahedronVolumeConstraints.clear();
			dihedralBendConstraints.clear();
			segmentBendConstraints.clear();
			tetrahedronElasticityConstraints.clear();
			particleGroups.clear();
		}
	};
}