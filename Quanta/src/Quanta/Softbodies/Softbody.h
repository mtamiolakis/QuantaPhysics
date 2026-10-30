#pragma once

#include <Quanta/Softbodies/SoftbodyDescription.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Collisions/SoftColliders/SoftbodyCollisionShape.h>

#include <Quanta/Softbodies/RaySoftbodyHit.h>
#include <Quanta/Collisions/Overlap/Overlap.h>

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
		
		float largestParticleVelocity = 0;

		// Particle Neighbors
		NeighborData neighbors;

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

		// Computes the bounds for the collision shape
		// Expands the bounds based on particle predicted positions after dt time.
		Math::Bounds ComputeCollisionBounds(float dt) const
		{
			assert(hasCollision);

			Math::Bounds bounds;

			switch (collision.collisionType)
			{
			case SoftbodyCollisionType::SurfaceParticles:
			{
				uint32_t particleIndex = collision.surfaceParticles[0];

				bounds = Math::Bounds(particles[particleIndex].pos, Math::Vector3::Zero());

				if (dt > 0.0f)
					bounds.Encapsulate(particles[particleIndex].pos + dt * vel[particleIndex]);

				for (int i = 1; i < collision.surfaceParticles.size(); i++)
				{
					particleIndex = collision.surfaceParticles[i];

					bounds.Encapsulate(particles[particleIndex].pos);

					// Where it will be after this frame: the bounds cover its whole path.
					if (dt > 0.0f)
						bounds.Encapsulate(particles[particleIndex].pos + dt * vel[particleIndex]);
				}
				break;
			}
			default:
			{
				bounds = Math::Bounds(particles[0].pos, Math::Vector3::Zero());

				if (dt > 0.0f)
					bounds.Encapsulate(particles[0].pos + dt * vel[0]);

				for (int i = 1; i < particles.size(); i++)
				{
					bounds.Encapsulate(particles[i].pos);

					// Where it will be after this frame: the bounds cover its whole path.
					if (dt > 0.0f)
						bounds.Encapsulate(particles[i].pos + dt * vel[i]);
				}

				break;
			}
			}

			// Particles are spheres, and the surface is a sheet, of this half thickness.
			bounds.min -= collision.contactRadius;
			bounds.max += collision.contactRadius;

			return bounds;
		}

		// Generates the surface triangles based on the volume constraints of the body.
		// The normal: (b - a) x (c - a) points outwards.
		// Outputs triangles to the given list, without clearing the list first.
		void ComputeSurfaceTriangles(std::vector<uint32_t>& outTriangles)
		{
			using Math::Vector3;

			struct Face
			{
				uint64_t key;       // The three particles, sorted and packed: the same for every winding of the face
				uint32_t a, b, c;   // Wound outwards, as seen from the tetrahedron it came from
			};

			// A face is identified by its three particles in any order: sorted, and packed into one number (up to 2 million particles).
			auto makeKey = [](uint32_t a, uint32_t b, uint32_t c) -> uint64_t
				{
					if (a > b) std::swap(a, b);
					if (b > c) std::swap(b, c);
					if (a > b) std::swap(a, b);
					return ((uint64_t)a << 42) | ((uint64_t)b << 21) | (uint64_t)c;
				};

			// Every face of every tetrahedron. A face inside the mesh appears twice (once from each side), a surface face once.
			std::vector<Face> faces;
			faces.reserve(volumeConstraints.size() * 4);

			for (const VolumeConstraint& tet : volumeConstraints)
			{
				// TODO: skip removed tetrahedra here, once cautery removes them.

				// Each face, and the particle it leaves out.
				const uint32_t sides[4][4] =
				{
					{ tet.a, tet.b, tet.c, tet.d },
					{ tet.a, tet.b, tet.d, tet.c },
					{ tet.a, tet.c, tet.d, tet.b },
					{ tet.b, tet.c, tet.d, tet.a },
				};

				for (const auto& side : sides)
				{
					uint32_t a = side[0], b = side[1], c = side[2];

					// Wound so its normal points away from the particle it leaves out: out of the tetrahedron.
					const Vector3& pa = particles[a].pos;
					const Vector3 normal = Vector3::Cross(particles[b].pos - pa, particles[c].pos - pa);
					if (Vector3::Dot(normal, particles[side[3]].pos - pa) > 0.0f)
						std::swap(b, c);

					faces.push_back(Face{ makeKey(a, b, c), a, b, c });
				}
			}

			// Sorted by key, the two copies of an inner face sit next to each other. A key that appears once is a surface face.
			// Sorting also gives the same triangle order on every platform.
			std::sort(faces.begin(), faces.end(), [](const Face& l, const Face& r) { return l.key < r.key; });

			std::vector<bool> onSurface(particles.size(), false);

			for (size_t i = 0; i < faces.size(); )
			{
				size_t j = i + 1;
				while (j < faces.size() && faces[j].key == faces[i].key)
					j++;

				assert(j - i <= 2 && "A face shared by more than two tetrahedra: the mesh is broken");

				if (j - i == 1)
				{
					const Face& face = faces[i];
					outTriangles.push_back(face.a);
					outTriangles.push_back(face.b);
					outTriangles.push_back(face.c);

					onSurface[face.a] = onSurface[face.b] = onSurface[face.c] = true;
				}

				i = j;
			}
		}

		/// <summary>
		/// Computes the surface particles based on the given surface triangles list.
		/// </summary>
		/// <param name="inSurfaceTriangles">The surface triangles.</param>
		/// <param name="outParticles">The array to output the particle indices. No clearing of the list happens before appending indices.</param>
		void ComputeSurfaceParticles(const std::vector<uint32_t>& inSurfaceTriangles, std::vector<uint32_t>& outParticles)
		{
			std::vector<bool> onSurface(particles.size(), false);
			for (const uint32_t index : inSurfaceTriangles)
				onSurface[index] = true;

			for (uint32_t i = 0; i < (uint32_t)particles.size(); i++)
			{
				if (onSurface[i])
					outParticles.push_back(i);
			}
		}

		// The average length of the surface triangles' edges, at the current positions.
		float ComputeAverageEdgeLength(const std::vector<uint32_t>& triangles) const
		{
			if (triangles.empty())
				return 0.0f;

			float sum = 0.0f;
			for (size_t t = 0; t < triangles.size(); t += 3)
			{
				const Math::Vector3& a = particles[triangles[t]].pos;
				const Math::Vector3& b = particles[triangles[t + 1]].pos;
				const Math::Vector3& c = particles[triangles[t + 2]].pos;
				sum += Math::Vector3::Distance(a, b) + Math::Vector3::Distance(b, c) + Math::Vector3::Distance(c, a);
			}

			return sum / (float)triangles.size();     // 3 edges per triangle, 3 indices per triangle
		}

		// Gets on which particle the hashed index i belongs to.
		// If all particles are used the i is the same otherwise we must go through surface particles.
		uint32_t HashedParticle(uint32_t i) const
		{
			return collision.collisionType == SoftbodyCollisionType::Particles ? i : collision.surfaceParticles[i];
		}

		// Gets the number of particles that are able to collide.
		uint32_t CollisionParticleCount(const Softbody& body) const
		{
			return collision.collisionType == SoftbodyCollisionType::Particles ? (uint32_t)body.particles.size() : (uint32_t)collision.surfaceParticles.size();
		}

		void BuildCollisionHash()
		{
			if (collision.hasHashGridBuilt)
				return;

			// Build hash grid, either from surface particles or include internal too.
			// Pack position data.
			if (collision.collisionType == SoftbodyCollisionType::SurfaceParticles || collision.collisionType == SoftbodyCollisionType::SurfaceTriangles)
			{
				collision.hashGridPositionsPacked.resize(collision.surfaceParticles.size());
				for (size_t i = 0; i < collision.surfaceParticles.size(); i++)
					collision.hashGridPositionsPacked[i] = particles[collision.surfaceParticles[i]].pos;
			}
			else if (collision.collisionType == SoftbodyCollisionType::Particles)
			{
				collision.hashGridPositionsPacked.resize(particles.size());
				for (size_t i = 0; i < particles.size(); i++)
					collision.hashGridPositionsPacked[i] = particles[i].pos;
			}

			collision.hashGrid.Build(collision.hashGridPositionsPacked.data(), (uint32_t)collision.hashGridPositionsPacked.size(), collision.averageSurfaceEdge + 2.0f * collision.contactRadius);

			collision.hasHashGridBuilt = true;
		}

		void InvalidateCollisionHash()
		{
			collision.hasHashGridBuilt = false;
		}

		// Queries
		bool Raycast(const Math::Ray& r, RaySoftbodyHit& outHit) const
		{
			// TODO: Now we don't need to build acceleration structure, since raycast does not make use of it
			//		 If raycasting is slow, against triangles especially, we should consider an acceleration structure for triangles.

			using namespace Quanta::Math;

			if (!hasCollision)
				return false;

			float best = r.distance;   // shortened at every hit, so only nearer ones count
			bool found = false;

			// One particle as a sphere (Ericson, 5.3.2).
			const float radius = collision.contactRadius;
			auto testParticle = [&](uint32_t p)
				{
					const Vector3& center = particles[p].pos;
					const Vector3 m = r.origin - center;
					const float b = Vector3::Dot(m, r.direction);
					const float c = m.LengthSqr() - radius * radius;

					// Starting inside (c <= 0), or outside and pointing away (b > 0): no hit on this one.
					if (c <= 0.0f || b > 0.0f)
						return;

					const float discr = b * b - c;
					if (discr < 0.0f)
						return;

					const float t = -b - std::sqrt(discr);
					if (t > best)
						return;

					best = t;
					found = true;

					outHit.distance = t;
					outHit.worldPosition = r.origin + t * r.direction;
					outHit.worldNormal = (outHit.worldPosition - center) * (1.0f / radius);
					outHit.particleIndex = (int)p;   // the softbody's own particle index
					outHit.triangleIndex = -1;
				};

			switch (collision.collisionType)
			{
			case SoftbodyCollisionType::Particles:
			{
				for (uint32_t p = 0; p < (uint32_t)particles.size(); p++)
					testParticle(p);
				break;
			}
			case SoftbodyCollisionType::SurfaceParticles:
			{
				// Indices into particles, so the hit reports the particle's own index directly.
				for (const uint32_t p : collision.surfaceParticles)
					testParticle(p);
				break;
			}
			case SoftbodyCollisionType::SurfaceTriangles:
			{
				// Möller-Trumbore, two-sided: rays may hit the surface from inside a cavity too.
				const std::vector<uint32_t>& triangles = collision.surfaceTriangles;

				for (size_t i = 0; i + 2 < triangles.size(); i += 3)
				{
					const Vector3& a = particles[triangles[i]].pos;
					const Vector3& b = particles[triangles[i + 1]].pos;
					const Vector3& c = particles[triangles[i + 2]].pos;

					const Vector3 e1 = b - a;
					const Vector3 e2 = c - a;

					const Vector3 p = Vector3::Cross(r.direction, e2);
					const float det = Vector3::Dot(e1, p);
					if (std::abs(det) < 1e-12f)
						continue;   // the ray runs along the triangle's plane

					const float invDet = 1.0f / det;
					const Vector3 s = r.origin - a;

					const float u = Vector3::Dot(s, p) * invDet;
					if (u < 0.0f || u > 1.0f)
						continue;

					const Vector3 q = Vector3::Cross(s, e1);
					const float v = Vector3::Dot(r.direction, q) * invDet;
					if (v < 0.0f || u + v > 1.0f)
						continue;

					const float t = Vector3::Dot(e2, q) * invDet;
					if (t < 0.0f || t > best)
						continue;

					best = t;
					found = true;

					// The geometric normal points outwards ((b - a) x (c - a)); flipped to face the ray.
					Vector3 n = Vector3::Cross(e1, e2).Normalized();
					if (Vector3::Dot(n, r.direction) > 0.0f)
						n = -1.0f * n;

					outHit.distance = t;
					outHit.worldPosition = r.origin + t * r.direction;
					outHit.worldNormal = n;
					outHit.particleIndex = -1;
					outHit.triangleIndex = (int)(i / 3);
					outHit.barycentric = Vector3(1.0f - u - v, u, v);   // weights of a, b, c at the hit point
				}
				break;
			}
			}

			return found;
		}

		// Does the shape at the pose touch this body? Uses the same representation as collisions:
		// particles as spheres, or the surface triangles.
		template <typename Shape>
		bool Overlap(const Shape& shape, const Math::Pose& pose)
		{
			if (!hasCollision)
				return false;

			// Make sure acceleration structure is up to date.
			BuildCollisionHash();

			Math::Bounds shapeBounds = shape.ComputeBounds(pose);

			switch (collision.collisionType)
			{
			case SoftbodyCollisionType::Particles:
			{
				bool found = false;
				collision.hashGrid.Query(shapeBounds, [&](uint32_t hashed)
					{
						if (found)
							return;

						const uint32_t pIndex = hashed;

						const Particle& particle = particles[pIndex];

						// TODO: Optimize with early exit
						if (TestOverlap(shape, pose, particle.pos, collision.contactRadius))
						{
							found = true;
						}
					});
				return found;
			}
			case SoftbodyCollisionType::SurfaceParticles:
			{
				bool found = false;
				collision.hashGrid.Query(shapeBounds, [&](uint32_t hashed)
					{
						if (found)
							return;

						const uint32_t pIndex = collision.surfaceParticles[hashed];

						const Particle& particle = particles[pIndex];

						// TODO: Optimize with early exit
						if (TestOverlap(shape, pose, particle.pos, collision.contactRadius))
						{
							found = true;
						}
					});
				return found;
			}
			case SoftbodyCollisionType::SurfaceTriangles:
			{

				// Add the triangle thickness to the bounds.
				shapeBounds.min -= Math::Vector3::FromNumber(collision.contactRadius);
				shapeBounds.max += Math::Vector3::FromNumber(collision.contactRadius);

				for (int tri = 0; tri < collision.surfaceTriangles.size(); tri += 3)
				{
					const Particle& pA = particles[collision.surfaceTriangles[tri]];
					const Particle& pB = particles[collision.surfaceTriangles[tri+1]];
					const Particle& pC = particles[collision.surfaceTriangles[tri+2]];

					Math::Bounds triBounds(pA.pos, Math::Vector3::Zero());
					triBounds.Encapsulate(pB.pos);
					triBounds.Encapsulate(pC.pos);

					if (!shapeBounds.Contains(triBounds)) // Cheap early-dismiss by checking AABBs first.
						continue;

					if (TestOverlap(shape, pose, pA.pos, pB.pos, pC.pos, collision.contactRadius))
					{
						return true;
					}

				}
				return false;
			}
			}

			return false;
		}

		// Returns how many particles (and their indices), are inside the given shape. The given list is not cleared, the indices are appended to it.
		// 'particleRadius': 0 tests the particle centres only, otherwise treats the particles as spheres with the given radius.
		// 'surfaceOnly': Should only the surface particles be tested, or all?
		// 
		// Warning: The softbody must have a collider.
		template <typename Shape>
		int OverlapParticles(const Shape& shape, const Math::Pose& pose, float particleRadius, bool surfaceOnly, std::vector<uint32_t>& out)
		{
			if (!hasCollision)
				return 0;

			// Make sure the acceleration structure is up to date.
			BuildCollisionHash();

			Math::Bounds shapeBounds = shape.ComputeBounds(pose);

			// The hash grid is built with particle extents of 'collision.thickness'.
			// If the query radius is larger, expand the query bounds so we don't miss particles.
			if (collision.contactRadius < particleRadius)
			{
				const float expansion = particleRadius - collision.contactRadius;
				shapeBounds.min -= Math::Vector3::FromNumber(expansion);
				shapeBounds.max += Math::Vector3::FromNumber(expansion);
			}

			const size_t startSize = out.size();

			auto test = [&](uint32_t pIndex)
				{
					if (TestOverlap(shape, pose, particles[pIndex].pos, particleRadius))
						out.push_back(pIndex);
				};

			const bool gridIsSurface = collision.collisionType != SoftbodyCollisionType::Particles;

			if (gridIsSurface == surfaceOnly)
			{
				// Grid matches the request.
				collision.hashGrid.Query(shapeBounds, [&](uint32_t hashed)
					{
						test(gridIsSurface ? collision.surfaceParticles[hashed] : hashed);
					});
			}
			else if (surfaceOnly)
			{
				// The grid has every particle, but request only surface scan. Do scan manually.
				for (uint32_t pIndex : collision.surfaceParticles)
					if (shapeBounds.Contains(particles[pIndex].pos))
						test(pIndex);
			}
			else
			{
				// Grid has only surface particles; interior ones aren't indexed. Fall back to a linear scan.

				// Expand shape bounds so that we account for particle radius
				shapeBounds.min -= Math::Vector3::FromNumber(particleRadius);
				shapeBounds.max += Math::Vector3::FromNumber(particleRadius);

				for (uint32_t i = 0; i < (uint32_t)particles.size(); ++i)
					if (shapeBounds.Contains(particles[i].pos)) // cheap AABB reject
						test(i);
			}

			return static_cast<int>(out.size() - startSize);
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