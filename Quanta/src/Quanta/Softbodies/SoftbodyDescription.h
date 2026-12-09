#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Diagnostics/Assert.h>
#include <Quanta/Collections/Span.h>

namespace Quanta {

	/**
	 * @brief Describes one particle of a softbody.
	 * @ingroup Softbodies
	 */
	struct ParticleDescription
	{
		Math::Vector3 position;	///< The position, relative to the body's spawn pose.

		float mass = 1.0f;		///< The mass. Must be positive, even for a pinned particle: it's used when the particle is unpinned.
		bool pinned = false;	///< Whether the particle stays where it spawns, ignoring forces and constraints.
	};

	/**
	 * @brief Describes a constraint that keeps two particles at a rest distance.
	 * @ingroup Softbodies
	 */
	struct DistanceConstraintDescription
	{
		int particleAIndex = 0;		///< The first particle.
		int particleBIndex = 0;		///< The second particle.

		float restDistance = 0;		///< The distance to keep. Can't be negative.

		int physicsMaterialIndex = 0;	///< The material, an index into SoftbodyDescription::physicsMaterials.
	};

	/**
	 * @brief Describes a constraint that keeps a tetrahedron of four particles at its rest volume.
	 * @ingroup Softbodies
	 */
	struct TetrahedronVolumeConstraintDescription
	{
		int particleAIndex = 0;		///< The first corner.
		int particleBIndex = 0;		///< The second corner.
		int particleCIndex = 0;		///< The third corner.
		int particleDIndex = 0;		///< The fourth corner.

		float restVolume = 0;		///< The volume to keep.

		int physicsMaterialIndex = 0;	///< The material, an index into SoftbodyDescription::physicsMaterials.
	};

	/**
	 * @brief Describes a constraint that makes a tetrahedron resist stretching, shearing and compression from its rest shape.
	 *
	 * Uses the stable Neo-Hookean model (Macklin & Müller 2021), tuned by the material's Young's modulus and Poisson ratio.
	 * Create one with FromRestPositions.
	 * @ingroup Softbodies
	 */
	struct TetrahedronElasticityConstraintDescription
	{
		int particleAIndex = 0;		///< The first corner.
		int particleBIndex = 0;		///< The second corner.
		int particleCIndex = 0;		///< The third corner.
		int particleDIndex = 0;		///< The fourth corner.

		Math::Matrix3x3 invRestEdges = Math::Matrix3x3::Identity();	///< The inverse of the rest edge matrix `[b - a, c - a, d - a]`.
		float restVolume = 0;		///< The volume at rest. Must be positive.

		int physicsMaterialIndex = 0;	///< The material, an index into SoftbodyDescription::physicsMaterials.

		/**
		 * @brief Describes the constraint with the rest shape of four corner positions.
		 *
		 * A flat tetrahedron gets no rest volume, which adding the body rejects.
		 *
		 * @param a The first corner's particle.
		 * @param b The second corner's particle.
		 * @param c The third corner's particle.
		 * @param d The fourth corner's particle.
		 * @param pa The first corner's rest position.
		 * @param pb The second corner's rest position.
		 * @param pc The third corner's rest position.
		 * @param pd The fourth corner's rest position.
		 * @param physicsMaterialIndex The material, an index into SoftbodyDescription::physicsMaterials.
		 * @return The description.
		 */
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

	/**
	 * @brief Describes a constraint that keeps two triangles sharing an edge at a rest angle. Cloth uses it to resist folding.
	 *
	 * The triangles are (A, B, C) and (A, B, D), with A-B the shared edge.
	 * @ingroup Softbodies
	 */
	struct DihedralBendConstraintDescription
	{
		int particleAIndex = 0;		///< The first particle on the shared edge.
		int particleBIndex = 0;		///< The second particle on the shared edge.
		int particleCIndex = 0;		///< The first triangle's opposite corner.
		int particleDIndex = 0;		///< The second triangle's opposite corner.

		float restAngle = 0;		///< The signed angle between the triangles at rest, in radians, in [-pi, pi]. 0 is flat.

		int physicsMaterialIndex = 0;	///< The material, an index into SoftbodyDescription::physicsMaterials.
	};

	/**
	 * @brief Describes a constraint that keeps two segments sharing a particle at a rest bend. Ropes use it to resist bending.
	 *
	 * The segments are A-B and B-C.
	 * @ingroup Softbodies
	 */
	struct SegmentBendConstraintDescription
	{
		int particleAIndex = 0;		///< The first end particle.
		int particleBIndex = 0;		///< The middle particle, shared by the two segments.
		int particleCIndex = 0;		///< The second end particle.

		float restHeight = 0;		///< The middle particle's distance from the three particles' center at rest. Can't be negative. 0 is straight.

		int physicsMaterialIndex = 0;	///< The material, an index into SoftbodyDescription::physicsMaterials.
	};

	/**
	 * @brief Describes how stiff a softbody's constraints are. Each constraint picks one of the body's materials.
	 *
	 * A compliance is the inverse of stiffness: 0 is rigid, higher values give more.
	 * @ingroup Softbodies
	 */
	struct QUANTA_API SoftPhysicsMaterialDescription {

		float tetrahedronVolumeConstraintCompliance;		///< The volume constraints' compliance. Can't be negative.
		float distanceConstraintCompliance;					///< The distance constraints' compliance. Can't be negative.
		float dihedralBendConstraintCompliance;				///< The dihedral bend constraints' compliance. Can't be negative.
		float segmentBendConstraintCompliance;				///< The segment bend constraints' compliance. Can't be negative.
		float tetrahedronElasticityYoungModulus;			///< The elasticity constraints' resistance to stretching and shearing, in pascals. Must be positive.
		float tetrahedronElasticityPoissonRatio;			///< How well the elasticity constraints keep their volume, in (0, 0.5). Closer to 0.5 is less compressible.
		float tetrahedronElasticityHydrostaticDamping;		///< The elasticity constraints' resistance to fast volume change, in seconds. 0 for none.
		float tetrahedronElasticityDeviatoricDamping;		///< The elasticity constraints' resistance to fast shape change, in seconds. 0 for none.

		/** @brief Returns a material with medium stiffness, used by a new SoftbodyDescription. */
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

	/**
	 * @brief Describes a set of particles, for selecting them later. Groups may overlap.
	 *
	 * VolumetricSoftbodyBuilder makes one group per submesh.
	 * @ingroup Softbodies
	 */
	struct ParticleGroupDescription
	{
		std::vector<uint32_t> particles;	///< The particles' indices.
	};

	/**
	 * @brief Describes a softbody: particles held together by constraints.
	 *
	 * Fill it with RopeBuilder, ClothBuilder or VolumetricSoftbodyBuilder, or by hand, then add it with PhysicsWorld::AddSoftbody.
	 * Give it a collision shape and a collider to make it collide.
	 * @ingroup Softbodies
	 */
	struct QUANTA_API SoftbodyDescription
	{
	public:
		std::vector<ParticleDescription> particles;		///< The particles. At least one.

		std::vector<DistanceConstraintDescription> distanceConstraints;		///< The distance constraints.
		
		std::vector<TetrahedronVolumeConstraintDescription> tetrahedronVolumeConstraints;	///< The tetrahedron volume constraints.

		std::vector<DihedralBendConstraintDescription> dihedralBendConstraints;		///< The dihedral bend constraints.

		std::vector<SegmentBendConstraintDescription> segmentBendConstraints;		///< The segment bend constraints.

		std::vector<TetrahedronElasticityConstraintDescription> tetrahedronElasticityConstraints;	///< The tetrahedron elasticity constraints.

		std::vector<ParticleGroupDescription> particleGroups;	///< Sets of particles, for selecting them later.

		std::vector<SoftPhysicsMaterialDescription> physicsMaterials;	///< The materials the constraints pick from. At least one.

		float particleDamping = 0.1f;	///< Damps the particles' velocity. Can't be negative.
		float gravityScale = 1.0f;		///< The multiplier on the world's gravity. 0 turns gravity off.

		float sleepVelocityThreshold = 0.1f;	///< The particles' average speed below which the body may fall asleep. Can't be negative.
		float sleepTime = 0.5f;					///< How long the body must stay below that speed to fall asleep, in seconds. Can't be negative.

		/** @brief Creates an empty description with the default material. */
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

		/** @brief Computes the bounding box containing the particles' positions, relative to the body's spawn pose. */
		Math::Bounds ComputeBounds() const
		{
			if (particles.empty())
				return Math::Bounds::Zero();

			Math::Bounds b = Math::Bounds::FromMinMax(particles[0].position, particles[0].position);
			for (size_t i = 1; i < particles.size(); i++)
				b.Encapsulate(particles[i].position);

			return b;
		}

		/**
		 * @brief Pins particles, so they stay where they spawn.
		 * @param indices The particles' indices.
		 * @pre The particles exist.
		 */
		void PinParticles(Collections::Span<uint32_t> indices)
		{
			for (const uint32_t particle : indices)
			{
				QT_ASSERT(particle < particles.size(), "Pinning a particle that doesn't exist");
				particles[particle].pinned = true;
			}
		}

		/** @brief Removes the particles, constraints and groups, keeping the materials and settings. */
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
