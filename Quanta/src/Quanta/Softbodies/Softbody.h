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
		float gravityScale;

		// Particles
		std::vector<Quanta::Math::Vector3> prevPos; // Curr position
		std::vector<Particle> particles; // Predicted position with invMass
		std::vector<Quanta::Math::Vector3> vel; // Velocity
		std::vector<Quanta::Math::Vector3> sleepReference; // Where each particle was when the body went still (sleep check)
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
		std::vector<ColliderHandle> attachedColliders;

		// Particle Neighbors
		NeighborData neighbors;

		uint8_t topologyVersion = 0; // Increased when the topology changes (particles/constraints added or removed)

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

			// Generate neighbor data
			neighbors.Build(distanceConstraints, particles.size());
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

		// Gets a readonly view in the softbody data.
		SoftbodyView GetView() const
		{
			const size_t particleCount = particles.size();
			const size_t tetCount = volumeConstraints.size();

			return SoftbodyView{
				SoftbodyView::StridedArrayView(particleCount ? &particles[0].pos : nullptr, sizeof(Particle), particleCount),
				SoftbodyView::StridedArrayView(prevPos.data(), sizeof(Math::Vector3), particleCount),
				SoftbodyView::StridedArrayView(vel.data(), sizeof(Math::Vector3), particleCount),
				SoftbodyView::StridedArrayView(tetCount ? &volumeConstraints[0].a : nullptr, sizeof(VolumeConstraint), tetCount)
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

		void OptimizeVolumeConstraints(int minSetSize)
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