#pragma once

#include <Quanta/Softbodies/SoftbodyDescription.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Softbodies/SoftbodyView.h>

#include <cassert>

namespace Quanta
{
	struct alignas(16) Particle
	{
		// Predicted Position
		Quanta::Math::Vector3 pos;

		// Inverse mass
		float invMass;
	};

	struct DistanceConstraint
	{
		uint32_t a, b; // Particle indices

		float restDistance;
		float compliance;

	};

	struct TetrahedronVolumeConstraint
	{
		uint32_t a, b, c, d; // Particle indices

		float restVolume6; // 6 * restVolume
		float compliance; // Compliance here is divided by 36 (That's because we use the volume constraint as C = 6(V-Vrest) to avoid extra divisions in the solving loop)
	};

	struct DihedralBendConstraint
	{
		uint32_t a, b, c, d; // a,b the shared edge and c, d the opposite corners

		float restAngle; // signed dihedral angle (radians)
		float compliance;
	};

	struct SegmentBendConstraint
	{
		uint32_t a, b, c; // b the shared (middle) particle, a and c the ends

		float restHeight; // The middle particle's distance from the centroid at rest
		float compliance;
	};

	struct TetrahedronElasticityConstraint
	{
		uint32_t a, b, c, d;               // Particle indices

		Math::Matrix3x3 invRestEdges;      // Inverse of the rest edge matrix [b - a, c - a, d - a]
		float restVolume;

		float hydrostaticCompliance;       // 1 / (λ * restVolume)
		float deviatoricCompliance;        // 1 / (μ * restVolume)
		float hydrostaticDamping;          // β (s)
		float deviatoricDamping;           // β (s)
	};

	// For selecting unique faces, during surface extraction for collision.
	struct Face
	{
		uint64_t key;       // The three particles, sorted and packed: the same for every winding of the face
		uint32_t a, b, c;   // Wound outwards, as seen from the tetrahedron it came from
	};

	struct NeighborData 
	{
		std::vector<uint32_t> neighbourStart;
		std::vector<uint32_t> neighbours;

		// Build neighboring data from distance constraints.
		void Build(const std::vector<DistanceConstraint>& distanceConstraints, const uint32_t particleCount)
		{
			// Every edge in both directions, as one number: (from << 32) | to. Sorting groups them by particle,
			// with each particle's neighbours in increasing order; unique() drops edges listed twice.
			std::vector<uint64_t> pairs;
			pairs.reserve(distanceConstraints.size() * 2);
			for (const DistanceConstraint& edge : distanceConstraints)
			{
				pairs.push_back(((uint64_t)edge.a << 32) | edge.b);
				pairs.push_back(((uint64_t)edge.b << 32) | edge.a);
			}

			std::sort(pairs.begin(), pairs.end());
			pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());

			// Count each particle's neighbours, then turn the counts into start offsets.
			neighbourStart.assign(particleCount + 1, 0);
			for (const uint64_t pair : pairs)
				neighbourStart[(uint32_t)(pair >> 32) + 1]++;

			for (uint32_t p = 0; p < particleCount; p++)
				neighbourStart[p + 1] += neighbourStart[p];

			// The pairs are already in order, so their 'to' parts are the lists, one after another.
			neighbours.resize(pairs.size());
			for (size_t i = 0; i < pairs.size(); i++)
				neighbours[i] = (uint32_t)(pairs[i] & 0xFFFFFFFFu);
		}

		// Gets if 2 particles are neighbors
		bool AreNeighbors(const uint32_t pA, const uint32_t pB) const
		{
			const uint32_t* begin = neighbours.data() + neighbourStart[pA];
			const uint32_t* end = neighbours.data() + neighbourStart[pA + 1];

			return std::binary_search(begin, end, pB);
		}

		void Clear()
		{
			neighbourStart.clear();
			neighbours.clear();
		}

		void Dispose()
		{
			Clear();
			neighbourStart.shrink_to_fit();
			neighbours.shrink_to_fit();
		}
	};

	struct Softbody
	{
		// General
		float particleDamping;
		float gravityScale;

		// Forces applied by the user this step, cleared after each step.
		Math::Vector3 appliedForce = Math::Vector3::Zero();          // On the whole body, for read-back
		Math::Vector3 appliedAcceleration = Math::Vector3::Zero();   // appliedForce spread by mass: the same for every free particle
		std::vector<Math::Vector3> particleForces;                   // Per particle. Empty when none were applied

		// Particles
		std::vector<Quanta::Math::Vector3> prevPos; // Curr position
		std::vector<Particle> particles; // Predicted position with invMass
		std::vector<Quanta::Math::Vector3> vel; // Velocity
		std::vector<Quanta::Math::Vector3> sleepReference; // Where each particle was when the body went still (sleep check)
		std::vector<uint32_t> particleMaterialIndex; // The physics material for each particle.

		// Distance Constraints
		std::vector<uint32_t> distanceConstraintHandleToIndex;
		std::vector<uint32_t> distanceConstraintHandleToMaterialIndex; // The physics material for each distance constraint.
		std::vector<DistanceConstraint> distanceConstraints;

		// Volume Constraints
		std::vector<uint32_t> tetrahedronVolumeConstraintHandleToIndex;
		std::vector<uint32_t> tetrahedronVolumeConstraintHandleToMaterialIndex;  // The physics material for each volume constraint.
		std::vector<TetrahedronVolumeConstraint> tetrahedronVolumeConstraints;

		// Dihedral Bend Constraints
		std::vector<uint32_t> dihedralConstraintHandleToIndex;
		std::vector<uint32_t> dihedralConstraintHandleToMaterialIndex;  // The physics material for each dihedral bend constraint.
		std::vector<DihedralBendConstraint> dihedralConstraints;

		// Segment Bend Constraints
		std::vector<uint32_t> segmentBendConstraintHandleToIndex;
		std::vector<uint32_t> segmentBendConstraintHandleToMaterialIndex;  // The physics material for each segment bend constraint.
		std::vector<SegmentBendConstraint> segmentBendConstraints;

		// Tetrahedron Elasticity Constraints
		std::vector<uint32_t> tetrahedronElasticityConstraintHandleToIndex;
		std::vector<uint32_t> tetrahedronElasticityConstraintHandleToMaterialIndex;  // The physics material for each tetrahedron elasticity constraint.
		std::vector<TetrahedronElasticityConstraint> tetrahedronElasticityConstraints;

		// Cold data
		bool materialsChanged = false;
		bool collidersDirty = false; // Set while the body is in SoftbodyCollection::dirtyColliders, after the user moved its particles or changed their velocity.
		std::vector<SoftPhysicsMaterialDescription> physicsMaterials;

		std::vector<float> particleMass; // Particles' mass. Kept while the particle is pinned so that we can reset it when unpinned.
		std::vector<JointHandle> attachedJoints; // All joints that use this body.
		std::vector<ColliderHandle> attachedColliders;

		// Particle Neighbors
		NeighborData neighbors;

		uint8_t topologyVersion = 0; // Increased when the topology changes (particles/constraints added or removed)

		Softbody(const SoftbodyDescription& desc, const Quanta::Math::Pose& pose)
		{
			// Reserve memory
			prevPos.reserve(desc.particles.size());
			particles.reserve(desc.particles.size());
			particleMass.reserve(desc.particles.size());
			vel.reserve(desc.particles.size());
			distanceConstraints.reserve(desc.distanceConstraints.size());
			tetrahedronVolumeConstraints.reserve(desc.tetrahedronVolumeConstraints.size());
			dihedralConstraints.reserve(desc.dihedralBendConstraints.size());
			segmentBendConstraints.reserve(desc.segmentBendConstraints.size());
			tetrahedronElasticityConstraints.reserve(desc.tetrahedronElasticityConstraints.size());

			// Add data from description
			particleDamping = desc.particleDamping;
			gravityScale = desc.gravityScale;

			// The rotation must be unit length to rotate without scaling the body.
			const Quanta::Math::Pose spawnPose(pose.position, pose.rotation.Normalized());

			// Physics Materials
			physicsMaterials.reserve(desc.physicsMaterials.size());
			for (int i = 0; i < desc.physicsMaterials.size(); i++)
			{
				physicsMaterials.push_back(desc.physicsMaterials[i]);
			}

			// Attached joints.
			attachedJoints = {};

			// Particles
			for (int i = 0; i < desc.particles.size(); i++)
			{
				const ParticleDescription& pDesc = desc.particles[i];

				// Description positions are in the body's local space: move them to where the body spawns.
				const Math::Vector3 worldPosition = spawnPose.LocalToWorld(pDesc.position);

				prevPos.push_back(worldPosition);
				particles.push_back({ worldPosition, pDesc.pinned ? 0.0f : 1.0f / pDesc.mass });
				particleMass.push_back(pDesc.mass);
				vel.push_back(Math::Vector3::Zero());
			}

			// Distance Constraints
			{
				int index = 0;
				const DistanceConstraintDescription* distDesc = nullptr;

				// Add constraints into one big set.
				for (int i = 0; i < desc.distanceConstraints.size(); i++)
				{
					index = (int)distanceConstraints.size();
					distDesc = &desc.distanceConstraints[i];
					distanceConstraintHandleToIndex.push_back(index);

					distanceConstraints.push_back(DistanceConstraint{ (uint32_t)distDesc->particleAIndex, (uint32_t)distDesc->particleBIndex, distDesc->restDistance, physicsMaterials[distDesc->physicsMaterialIndex].distanceConstraintCompliance});
					distanceConstraintHandleToMaterialIndex.push_back(distDesc->physicsMaterialIndex);
				}
			}

			// Volume Constraints
			{
				int index = 0;
				const TetrahedronVolumeConstraintDescription* volDesc = nullptr;

				// Add constraints into one big set.
				for (int i = 0; i < desc.tetrahedronVolumeConstraints.size(); i++)
				{
					index = (int)tetrahedronVolumeConstraints.size();
					volDesc = &desc.tetrahedronVolumeConstraints[i];
					tetrahedronVolumeConstraintHandleToIndex.push_back(index);

					tetrahedronVolumeConstraints.push_back(TetrahedronVolumeConstraint{ (uint32_t)volDesc->particleAIndex, (uint32_t)volDesc->particleBIndex, (uint32_t)volDesc->particleCIndex, (uint32_t)volDesc->particleDIndex, 6.0f * volDesc->restVolume, physicsMaterials[volDesc->physicsMaterialIndex].tetrahedronVolumeConstraintCompliance * 36.0f });
					tetrahedronVolumeConstraintHandleToMaterialIndex.push_back(volDesc->physicsMaterialIndex);
				}
			}

			// Dihedral Bending Constraints
			{
				int index = 0;
				const DihedralBendConstraintDescription* cdesc = nullptr;

				// Add constraints into one big set.
				for (int i = 0; i < desc.dihedralBendConstraints.size(); i++)
				{
					index = (int)dihedralConstraints.size();
					cdesc = &desc.dihedralBendConstraints[i];
					dihedralConstraintHandleToIndex.push_back(index);

					dihedralConstraints.push_back(DihedralBendConstraint{ (uint32_t)cdesc->particleAIndex, (uint32_t)cdesc->particleBIndex, (uint32_t)cdesc->particleCIndex, (uint32_t)cdesc->particleDIndex, cdesc->restAngle, physicsMaterials[cdesc->physicsMaterialIndex].dihedralBendConstraintCompliance });
					dihedralConstraintHandleToMaterialIndex.push_back(cdesc->physicsMaterialIndex);
				}
			}

			// Segment Bend Constraints
			{
				int index = 0;
				const SegmentBendConstraintDescription* cdesc = nullptr;

				for (int i = 0; i < desc.segmentBendConstraints.size(); i++)
				{
					index = (int)segmentBendConstraints.size();
					cdesc = &desc.segmentBendConstraints[i];
					segmentBendConstraintHandleToIndex.push_back(index);

					segmentBendConstraints.push_back(SegmentBendConstraint{ (uint32_t)cdesc->particleAIndex, (uint32_t)cdesc->particleBIndex, (uint32_t)cdesc->particleCIndex, cdesc->restHeight, physicsMaterials[cdesc->physicsMaterialIndex].segmentBendConstraintCompliance });
					segmentBendConstraintHandleToMaterialIndex.push_back((uint32_t)cdesc->physicsMaterialIndex);
				}
			}

			// Tetrahedron Elasticity Constraints
			{
				for (int i = 0; i < desc.tetrahedronElasticityConstraints.size(); i++)
				{
					const TetrahedronElasticityConstraintDescription& cdesc = desc.tetrahedronElasticityConstraints[i];

					tetrahedronElasticityConstraintHandleToIndex.push_back((uint32_t)tetrahedronElasticityConstraints.size());
					tetrahedronElasticityConstraintHandleToMaterialIndex.push_back((uint32_t)cdesc.physicsMaterialIndex);

					TetrahedronElasticityConstraint c;
					c.a = (uint32_t)cdesc.particleAIndex;
					c.b = (uint32_t)cdesc.particleBIndex;
					c.c = (uint32_t)cdesc.particleCIndex;
					c.d = (uint32_t)cdesc.particleDIndex;
					c.invRestEdges = cdesc.invRestEdges;
					c.restVolume = cdesc.restVolume;
					ApplyTetrahedronElasticityMaterial(c, physicsMaterials[cdesc.physicsMaterialIndex]);

					tetrahedronElasticityConstraints.push_back(c);
				}
			}

			// Generate neighbor data
			neighbors.Build(distanceConstraints, (uint32_t)particles.size());
		}

		inline int ParticleCount() const
		{
			return (int)particles.size();
		}

		inline int DistanceConstraintCount() const
		{
			return (int)distanceConstraints.size();
		}

		inline int TetrahedronVolumeConstraintCount() const
		{
			return (int)tetrahedronVolumeConstraints.size();
		}

		inline int DihedralBendConstraintCount() const
		{
			return (int)dihedralConstraints.size();
		}

		inline int SegmentBendConstraintCount() const
		{
			return (int)segmentBendConstraints.size();
		}

		inline int TetrahedronElasticityConstraintCount() const
		{
			return (int)tetrahedronElasticityConstraints.size();
		}

		// Converts the material's Young's modulus and Poisson ratio into the constraint's compliances.
		static void ApplyTetrahedronElasticityMaterial(TetrahedronElasticityConstraint& c, const SoftPhysicsMaterialDescription& material)
		{
			const float E = material.tetrahedronElasticityYoungModulus;
			const float nu = material.tetrahedronElasticityPoissonRatio;

			const float mu = E / (2.0f * (1.0f + nu));
			const float lambda = E * nu / ((1.0f + nu) * (1.0f - 2.0f * nu));

			c.hydrostaticCompliance = 1.0f / (lambda * c.restVolume);
			c.deviatoricCompliance = 1.0f / (mu * c.restVolume);
			c.hydrostaticDamping = material.tetrahedronElasticityHydrostaticDamping;
			c.deviatoricDamping = material.tetrahedronElasticityDeviatoricDamping;
		}

		/// <summary>
		/// Applies the material properties on each particle and constraint that is associated with them.
		/// </summary>
		void ApplyMaterialProperties()
		{
			const SoftPhysicsMaterialDescription* mat = nullptr;

			// TODO: Apply materials in particles

			// Apply materials in distance constraints
			for (int distHandle = 0; distHandle < DistanceConstraintCount(); distHandle++)
			{
				int index = distanceConstraintHandleToIndex[distHandle];
				mat = &physicsMaterials[distanceConstraintHandleToMaterialIndex[distHandle]];

				distanceConstraints[index].compliance = mat->distanceConstraintCompliance;
			}

			// Apply materials in volume constraints
			for (int volHandle = 0; volHandle < TetrahedronVolumeConstraintCount(); volHandle++)
			{
				int index = tetrahedronVolumeConstraintHandleToIndex[volHandle];
				mat = &physicsMaterials[tetrahedronVolumeConstraintHandleToMaterialIndex[volHandle]];

				tetrahedronVolumeConstraints[index].compliance = mat->tetrahedronVolumeConstraintCompliance * 36.0f; // Compliance is multiplied by 36 here to avoid hot method divisions later.
			}

			// Apply materials in dihedral bend constraints
			for (int constraintHandle = 0; constraintHandle < DihedralBendConstraintCount(); constraintHandle++)
			{
				int index = dihedralConstraintHandleToIndex[constraintHandle];
				mat = &physicsMaterials[dihedralConstraintHandleToMaterialIndex[constraintHandle]];

				dihedralConstraints[index].compliance = mat->dihedralBendConstraintCompliance;
			}

			// Apply materials in segment bend constraints
			for (int constraintHandle = 0; constraintHandle < SegmentBendConstraintCount(); constraintHandle++)
			{
				const int index = segmentBendConstraintHandleToIndex[constraintHandle];
				mat = &physicsMaterials[segmentBendConstraintHandleToMaterialIndex[constraintHandle]];

				segmentBendConstraints[index].compliance = mat->segmentBendConstraintCompliance;
			}

			// Apply materials in tetrahedron elasticity constraints
			for (int constraintHandle = 0; constraintHandle < TetrahedronElasticityConstraintCount(); constraintHandle++)
			{
				const int index = tetrahedronElasticityConstraintHandleToIndex[constraintHandle];
				mat = &physicsMaterials[tetrahedronElasticityConstraintHandleToMaterialIndex[constraintHandle]];

				ApplyTetrahedronElasticityMaterial(tetrahedronElasticityConstraints[index], *mat);
			}
		}

		// Gets a readonly view in the softbody data.
		SoftbodyView GetView() const
		{
			const int particleCount = (int)particles.size();

			// Tetrahedra from the volume constraints, or the elasticity constraints for bodies without them.
			const uint32_t* tets = nullptr;
			int tetStride = sizeof(TetrahedronVolumeConstraint);
			int tetCount = (int)tetrahedronVolumeConstraints.size();

			if (tetCount > 0)
				tets = &tetrahedronVolumeConstraints[0].a;
			else if (!tetrahedronElasticityConstraints.empty())
			{
				tets = &tetrahedronElasticityConstraints[0].a;
				tetStride = sizeof(TetrahedronElasticityConstraint);
				tetCount = (int)tetrahedronElasticityConstraints.size();
			}

			return SoftbodyView{
				Collections::StridedSpan<Math::Vector3>(particleCount ? &particles[0].pos : nullptr, sizeof(Particle), particleCount),
				Collections::StridedSpan<Math::Vector3>(prevPos.data(), sizeof(Math::Vector3), particleCount),
				Collections::StridedSpan<Math::Vector3>(vel.data(), sizeof(Math::Vector3), particleCount),
				Collections::StridedSpan<uint32_t>(tets, tetStride, tetCount)
			};
		}

		Math::Bounds ComputeBounds() const
		{
			if (particles.size() == 0)
			{
				return Math::Bounds();
			}

			Math::Bounds b = Math::Bounds(particles[0].pos, Math::Vector3::Zero());
			for (int i = 1; i < particles.size(); i++)
			{
				b.Encapsulate(particles[i].pos);
			}

			return b;
		}

		// Stops the velocity of all particles.
		void StopMotion()
		{
			for (size_t p = 0; p < particles.size(); p++)
			{
				vel[p] = Math::Vector3::Zero();
				prevPos[p] = particles[p].pos;
			}
		}
	
		// Adds 'force' to particle 'p' for the next step (Kinematic particles ignore this)
		void AddParticleForce(uint32_t p, const Math::Vector3& force)
		{
			if (particles[p].invMass == 0.0f)
				return;

			if (particleForces.empty())
				particleForces.assign(particles.size(), Math::Vector3::Zero());

			particleForces[p] += force;
		}

		// The mass of the particles that can move (pinned particles have none).
		float ComputeFreeMass() const
		{
			float mass = 0.0f;
			for (const Particle& p : particles)
				if (p.invMass > 0.0f)
					mass += 1.0f / p.invMass;
			return mass;
		}

		void ClearForces()
		{
			appliedForce = Math::Vector3::Zero();
			appliedAcceleration = Math::Vector3::Zero();
			particleForces.clear();
		}
	};
}