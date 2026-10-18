#pragma once

#include <Quanta/Softbodies/SoftbodyDescription.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Collisions/SoftColliders/SoftbodyCollisionShape.h>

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

	struct VolumeConstraint
	{
		uint32_t a, b, c, d; // Particle indices

		float restVolume6; // 6 * restVolume
		float compliance; // Compliance here is divided by 36 (That's because we use the volume constraint as C = 6(V-Vrest) to avoid extra divisions in the solving loop)
	};

	struct ConstraintSet
	{
		int solveMethod; // 0: cocnurrent solve possible, 1: sequential solve or jacobbi.
		int startIndex;
		int count;
	};

	struct ConstraintMemoryLocation
	{
		int index;

		ConstraintMemoryLocation(int index)
			: index(index)
		{
		}

		int GetIndex() const 
		{
			return index;
		}

	};

	struct Softbody
	{
		// General
		float particleDamping;

		// Particles
		std::vector<Quanta::Math::Vector3> prevPos; // Curr position
		std::vector<Particle> particles; // Predicted position with invMass
		std::vector<Quanta::Math::Vector3> vel; // Velocity
		std::vector<uint32_t> particleMaterialIndex; // The physics material for each particle.

		// Distance Constraints
		std::vector<ConstraintMemoryLocation> distanceConstraintHandleToMemoryLocation;
		std::vector<uint32_t> distanceConstraintHandleToMaterialIndex; // The physics material for each distance constraint.

		std::vector<ConstraintSet> distanceConstraintSets;
		std::vector<DistanceConstraint> distanceConstraints;

		// Volume Constraints
		std::vector<ConstraintMemoryLocation> volumeConstraintHandleToMemoryLocation;
		std::vector<uint32_t> volumeConstraintHandleToMaterialIndex;  // The physics material for each volume constraint.

		std::vector<ConstraintSet> volumeConstraintSets;
		std::vector<VolumeConstraint> volumeConstraints;

		// Cold data
		bool materialsChanged = false;
		std::vector<SoftPhysicsMaterialDescription> physicsMaterials;

		std::vector<JointHandle> attachedJoints; // All joints that use this body.

		// Collision data
		bool hasCollision = false;
		SoftbodyCollisionShape collision;

		Softbody(const SoftbodyDescription& desc, Quanta::Math::Pose pose)
			: Softbody(desc, pose, true, 64)
		{
		}

		Softbody(const SoftbodyDescription& desc, const Quanta::Math::Pose& pose, bool optimize, int minConstraintsPerSet)
		{
			// Reserve memory
			prevPos.reserve(desc.particles.size());
			particles.reserve(desc.particles.size());
			vel.reserve(desc.particles.size());
			distanceConstraints.reserve(desc.distanceConstraints.size());
			volumeConstraints.reserve(desc.volumeConstraints.size());

			// Add data from description
			particleDamping = desc.particleDamping;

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

			hasCollision = false;
			collision = {};

			// Particles
			for (int i = 0; i < desc.particles.size(); i++)
			{
				const ParticleDescription& pDesc = desc.particles[i];

				// Description positions are in the body's local space: move them to where the body spawns.
				const Math::Vector3 worldPosition = spawnPose.LocalToWorld(pDesc.position);

				prevPos.push_back(worldPosition);
				particles.push_back({ worldPosition, pDesc.inverseMass });
				vel.push_back(Math::Vector3::Zero());
			}


			// Distance Constraints
			{
				int index = 0;
				const DistanceConstraintDescription* distDesc = nullptr;

				// Add constraints into one big set.
				for (int i = 0; i < desc.distanceConstraints.size(); i++)
				{
					index = distanceConstraints.size();
					distDesc = &desc.distanceConstraints[i];
					distanceConstraintHandleToMemoryLocation.push_back(index);

					distanceConstraints.push_back(DistanceConstraint{ (uint32_t)distDesc->particleAIndex, (uint32_t)distDesc->particleBIndex, distDesc->restDistance, physicsMaterials[distDesc->physicsMaterialIndex].distanceConstraintCompliance});
					distanceConstraintHandleToMaterialIndex.push_back(distDesc->physicsMaterialIndex);
				}

				// Optimize if option is selected.
				OptimizeDistanceConstraints(minConstraintsPerSet);
			}

			// Volume Constraints
			{
				int index = 0;
				const VolumeConstraintDescription* volDesc = nullptr;

				// Add constraints into one big set.
				for (int i = 0; i < desc.volumeConstraints.size(); i++)
				{
					index = volumeConstraints.size();
					volDesc = &desc.volumeConstraints[i];
					volumeConstraintHandleToMemoryLocation.push_back(index);

					volumeConstraints.push_back(VolumeConstraint{ (uint32_t)volDesc->particleAIndex, (uint32_t)volDesc->particleBIndex, (uint32_t)volDesc->particleCIndex, (uint32_t)volDesc->particleDIndex, 6.0f * volDesc->restVolume, physicsMaterials[volDesc->physicsMaterialIndex].volumeConstraintCompliance * 36.0f });
					volumeConstraintHandleToMaterialIndex.push_back(volDesc->physicsMaterialIndex);
				}

				// Optimize if option is selected.
				OptimizeVolumeConstraints(minConstraintsPerSet);
			}
		}

		inline int ParticleCount() const
		{
			return prevPos.size();
		}

		inline int DistanceConstraintCount() const
		{
			return distanceConstraints.size();
		}

		inline int VolumeConstraintCount() const
		{
			return volumeConstraints.size();
		}

		/// <summary>
		/// Applies the material properties on each particle and constraint that is associated with them.
		/// </summary>
		void ApplyMaterialProperties()
		{
			const SoftPhysicsMaterialDescription* mat = nullptr;
			const ConstraintMemoryLocation* memLoc = nullptr;

			// TODO: Apply materials in particles

			// Apply materials in distance constraints
			for (int distHandle = 0; distHandle < DistanceConstraintCount(); distHandle++)
			{
				memLoc = &distanceConstraintHandleToMemoryLocation[distHandle];
				mat = &physicsMaterials[distanceConstraintHandleToMaterialIndex[distHandle]];

				distanceConstraints[memLoc->GetIndex()].compliance = mat->distanceConstraintCompliance;
			}

			// Apply materials in volume constraints
			for (int volHandle = 0; volHandle < VolumeConstraintCount(); volHandle++)
			{
				memLoc = &volumeConstraintHandleToMemoryLocation[volHandle];
				mat = &physicsMaterials[volumeConstraintHandleToMaterialIndex[volHandle]];

				volumeConstraints[memLoc->GetIndex()].compliance = mat->volumeConstraintCompliance * 36.0f; // Compliance is multiplied by 36 here to avoid hot method divisions later.
			}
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
		}

		// Computes the bounds for the collision shape
		// Expands the bounds based on particle predicted positions after dt time.
		Math::Bounds ComputeCollisionBounds(float dt) const
		{
			assert(hasCollision);

			// Particles mode collides with every particle. The surface modes only with the surface ones.
			

			const bool allParticles = collision.collisionType == SoftbodyCollisionType::Particles;
			const size_t count = allParticles ? particles.size() : collision.surfaceParticles.size();
			assert(count > 0);

			auto particleAt = [&](size_t i) -> uint32_t
				{
					return allParticles ? (uint32_t)i : collision.surfaceParticles[i];
				};

			const uint32_t first = particleAt(0);
			Math::Bounds bounds(particles[first].pos, Math::Vector3::Zero());

			for (size_t i = 0; i < count; i++)
			{
				const uint32_t p = particleAt(i);
				bounds.Encapsulate(particles[p].pos);

				// Where it will be after this frame: the bounds cover its whole path.
				if (dt > 0.0f)
					bounds.Encapsulate(particles[p].pos + dt * vel[p]);
			}

			// Particles are spheres, and the surface is a sheet, of this half thickness.
			bounds.min -= collision.thickness;
			bounds.max += collision.thickness;

			return bounds;

		}

	private:
		void OptimizeDistanceConstraints(int minSetSize)
		{
			// Use graph coloring to sort constraints:
			// constraints in the same set never share a particle, so a set can be solved in parallel.

			const uint32_t constraintCount = (uint32_t)distanceConstraints.size();

			distanceConstraintSets.clear();
			if (constraintCount == 0)
				return;

			// particleMark[p] == s means particle p is already used by a constraint of set s.
			// Comparing against the set number means the marks never have to be cleared.
			std::vector<uint32_t> particleMark(prevPos.size(), UINT32_MAX);

			std::vector<uint32_t> remaining(constraintCount);
			for (uint32_t i = 0; i < constraintCount; i++)
				remaining[i] = i;

			std::vector<uint32_t> newOrder;
			newOrder.reserve(constraintCount);

			uint32_t remainingCount = constraintCount;
			uint32_t setIndex = 0;                    
			uint32_t lastSetStart = constraintCount;  

			while (remainingCount > 0)
			{
				const uint32_t setStart = (uint32_t)newOrder.size();
				uint32_t stillUnmarked = 0;

				for (uint32_t i = 0; i < remainingCount; i++)
				{
					const uint32_t c = remaining[i];
					const DistanceConstraint& constraint = distanceConstraints[c];

					if (particleMark[constraint.a] != setIndex && particleMark[constraint.b] != setIndex)
					{
						newOrder.push_back(c);                    
						particleMark[constraint.a] = setIndex;    
						particleMark[constraint.b] = setIndex;
					}
					else
					{
						remaining[stillUnmarked++] = c;
					}
				}

				const uint32_t setCount = (uint32_t)newOrder.size() - setStart;
				remainingCount = stillUnmarked;
				setIndex++;

				// Too small: stop coloring.
				if (setCount < minSetSize)
				{
					lastSetStart = setStart;
					break;
				}

				distanceConstraintSets.push_back(ConstraintSet{ 0, (int)setStart, (int)setCount });
			}

			// Last set: the small set plus everything that was never colored.
			if (lastSetStart < constraintCount)
			{
				const int solveMethod = (remainingCount > 0) ? 1 : 0;

				newOrder.insert(newOrder.end(), remaining.begin(), remaining.begin() + remainingCount);
				distanceConstraintSets.push_back(ConstraintSet{ solveMethod, (int)lastSetStart, (int)(constraintCount - lastSetStart) });
			}

			// Reorder the storage so that every set is contiguous.
			std::vector<DistanceConstraint> sorted(constraintCount);
			std::vector<uint32_t> oldToNew(constraintCount);
			for (uint32_t i = 0; i < constraintCount; i++)
			{
				sorted[i] = distanceConstraints[newOrder[i]];
				oldToNew[newOrder[i]] = i;
			}
			distanceConstraints.swap(sorted);

			// Fix constraint indices.
			for (ConstraintMemoryLocation& location : distanceConstraintHandleToMemoryLocation)
				location.index = (int)oldToNew[location.index];
		}

		void OptimizeVolumeConstraints(float minSetSize)
		{
			// Use graph coloring to sort constraints:
			// constraints in the same set never share a particle, so a set can be solved in parallel.

			const uint32_t constraintCount = (uint32_t)volumeConstraints.size();
			const uint32_t minimumSetSize = minSetSize > 0 ? (uint32_t)minSetSize : 0;

			volumeConstraintSets.clear();
			if (constraintCount == 0)
				return;

			// particleMark[p] == s means particle p is already used by a constraint of set s.
			// Comparing against the set number means the marks never have to be cleared.
			std::vector<uint32_t> particleMark(prevPos.size(), UINT32_MAX);

			std::vector<uint32_t> remaining(constraintCount);
			for (uint32_t i = 0; i < constraintCount; i++)
				remaining[i] = i;

			std::vector<uint32_t> newOrder;
			newOrder.reserve(constraintCount);

			uint32_t remainingCount = constraintCount;
			uint32_t setIndex = 0;
			uint32_t lastSetStart = constraintCount;

			while (remainingCount > 0)
			{
				const uint32_t setStart = (uint32_t)newOrder.size();
				uint32_t stillUnmarked = 0;

				for (uint32_t i = 0; i < remainingCount; i++)
				{
					const uint32_t c = remaining[i];
					const VolumeConstraint& constraint = volumeConstraints[c];

					// A tetrahedron fits in the set only if none of its 4 particles is used yet.
					if (particleMark[constraint.a] != setIndex && particleMark[constraint.b] != setIndex &&
						particleMark[constraint.c] != setIndex && particleMark[constraint.d] != setIndex)
					{
						newOrder.push_back(c);
						particleMark[constraint.a] = setIndex;
						particleMark[constraint.b] = setIndex;
						particleMark[constraint.c] = setIndex;
						particleMark[constraint.d] = setIndex;
					}
					else
					{
						remaining[stillUnmarked++] = c;
					}
				}

				const uint32_t setCount = (uint32_t)newOrder.size() - setStart;
				remainingCount = stillUnmarked;
				setIndex++;

				if (setCount < minimumSetSize)
				{
					lastSetStart = setStart;
					break;
				}

				volumeConstraintSets.push_back(ConstraintSet{ 0, (int)setStart, (int)setCount });
			}

			// Last set: the small set plus everything that was never colored.
			if (lastSetStart < constraintCount)
			{
				const int solveMethod = (remainingCount > 0) ? 1 : 0;

				newOrder.insert(newOrder.end(), remaining.begin(), remaining.begin() + remainingCount);
				volumeConstraintSets.push_back(ConstraintSet{ solveMethod, (int)lastSetStart, (int)(constraintCount - lastSetStart) });
			}

			// Reorder the storage so that every set is contiguous.
			std::vector<VolumeConstraint> sorted(constraintCount);
			std::vector<uint32_t> oldToNew(constraintCount);
			for (uint32_t i = 0; i < constraintCount; i++)
			{
				sorted[i] = volumeConstraints[newOrder[i]];
				oldToNew[newOrder[i]] = i;
			}
			volumeConstraints.swap(sorted);

			// Fix constraint indices.
			for (ConstraintMemoryLocation& location : volumeConstraintHandleToMemoryLocation)
				location.index = (int)oldToNew[location.index];
		}
	};
}