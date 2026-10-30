#pragma once

#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/NarrowPhase/Collide.h>
#include <Quanta/Collisions/CollisionFilter.h>
#include <Quanta/Collisions/CollisionMatrix.h>

#include <Quanta/Collisions/BroadPhase/BroadPhase.h>
#include <Quanta/Collisions/ColliderCollection.h>
#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterialCollection.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterial.h>

#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/SurfaceMaterialHandle.h>

#include <Quanta/PhysicsWorldOptions.h>

#include <vector>

#include <Quanta/Profiler/Profiler.h>

#include <Quanta/Collections/ThreadPool.h>
#include <Quanta/Utilities/ParallelFor.h>

namespace Quanta
{
	class NarrowPhase
	{
	private:

		struct alignas(64) BlockContacts
		{
			std::vector<RigidContactManifold> rigidContacts;
			std::vector<RigidParticleContact> rigidParticleContacts;
			std::vector<RigidTriangleContact> rigidTriangleContacts;
			std::vector<ParticleTriangleContact> particleTriangleContacts;
			std::vector<ParticleParticleContact> particleParticleContacts;

			void Clear()
			{
				rigidContacts.clear();
				rigidParticleContacts.clear();
				rigidTriangleContacts.clear();
				particleTriangleContacts.clear();
				particleParticleContacts.clear();
			}
		};

		std::vector<BlockContacts> blockScratchContacts;

		std::vector<RigidContactManifold>		rigidContacts;
		std::vector<RigidParticleContact>		rigidParticleContacts;
		std::vector<RigidTriangleContact>		rigidTriangleContacts;
		std::vector<ParticleTriangleContact>	particleTriangleContacts;
		std::vector<ParticleParticleContact>	particleParticleContacts;

		// Softbodies that their spatial hash grid needs rebuild this frame
		std::vector<SoftbodyHandle> softbodiesToPrepare;

		// A world point in the owner's mass frame. A static collider has no body, so its points stay in world space.
		Math::Vector3 ToBodyLocal(const RigidbodyCollection& rigidbodies, OwnerHandle owner, const Math::Vector3& worldPoint)
		{
			if (owner.GetOwnerType() == OwnerType::None)
				return worldPoint;

			const RigidbodyMemoryLocation& memLoc = rigidbodies.handleToMemoryLocation[owner.GetOwnerHandle()];
			const RigidbodyState& state = rigidbodies.bodySets[memLoc.GetSetIndex()].currState[memLoc.GetIndex()];

			return state.rotation.Inverse().Rotate(worldPoint - state.position);
		}

		// How far a collider's body moves in the next step, in speculative mode. 0 for static colliders and discrete bodies.
		Math::Vector3 NarrowPhase::GetDisplacement(const RigidbodyCollection& rigidbodies, OwnerHandle owner, float dt) const
		{
			if (owner.GetOwnerType() != OwnerType::Rigidbody)
				return Math::Vector3::Zero();

			const RigidbodyMemoryLocation& memLoc = rigidbodies.GetMemoryLocation(owner.GetOwnerHandle());
			const RigidbodySet& set = rigidbodies.bodySets[memLoc.GetSetIndex()];

			if (set.collisionDetectionMode[memLoc.GetIndex()] != CollisionDetectionMode::Speculative)
				return Math::Vector3::Zero();

			return dt * set.vel[memLoc.GetIndex()].linearVel;
		}

		// Contacts between the surface particles of 'particleBody' and the surface triangles of 'triangleBody'.
		// The same body twice means self collision: then mesh neighbours are skipped.
		void GenerateParticleTriangleContacts(Softbody& particleBody, SoftbodyHandle particleHandle,
			const Softbody& triangleBody, SoftbodyHandle triangleHandle, float staticFriction, float kineticFriction, float margin, std::vector<ParticleTriangleContact>& out)
		{
			using Math::Vector3;

			const bool self = particleHandle == triangleHandle;
			SoftbodyCollisionShape& particleShape = particleBody.collision;
			const SoftbodyCollisionShape& triangleShape = triangleBody.collision;

			const float thickness = particleShape.thickness + triangleShape.thickness;

			// The hash is rebuilt every substep, after the particles moved: the queries only need the surfaces' thickness and the margin.
			const float grow = thickness + margin;

			const std::vector<uint32_t>& tris = triangleShape.surfaceTriangles;
			for (size_t t = 0; t < tris.size(); t += 3)
			{
				const uint32_t i0 = tris[t], i1 = tris[t + 1], i2 = tris[t + 2];
				const Vector3& a = triangleBody.particles[i0].pos;
				const Vector3& b = triangleBody.particles[i1].pos;
				const Vector3& c = triangleBody.particles[i2].pos;

				const Vector3 cross = Vector3::Cross(b - a, c - a);
				const float length = cross.Length();
				if (length < 1e-12f)
					continue;   // Collapsed triangle
				const Vector3 outward = cross / length;

				Math::Bounds query(a, Vector3::Zero());
				query.Encapsulate(b);
				query.Encapsulate(c);
				query.min -= grow;
				query.max += grow;

				particleShape.hashGrid.Query(query, [&](uint32_t hashed)
					{
						const uint32_t particle = particleShape.surfaceParticles[hashed];

						if (self)
						{
							// Its own corners, and particles next to them in the mesh, touch it all the time: not a collision.
							if (particle == i0 || particle == i1 || particle == i2)
								return;
							if (particleBody.neighbors.AreNeighbors(particle, i0) || particleBody.neighbors.AreNeighbors(particle, i1) || particleBody.neighbors.AreNeighbors(particle, i2))
								return;
						}

						Vector3 bar, normal;
						if (!Collide(particleBody.particles[particle].pos, a, b, c, outward, thickness, margin, bar, normal))
							return;

						out.push_back(ParticleTriangleContact{
							particleHandle, particle, triangleHandle, { i0, i1, i2 }, bar, normal, thickness,
							staticFriction, kineticFriction, 0.0f });
					});
			}
		}

		// Contacts between the collision particles of A and those of B, as spheres. The same body twice means self collision.
		void GenerateParticleParticleContacts(Softbody& bodyA, SoftbodyHandle handleA, Softbody& bodyB, SoftbodyHandle handleB,
			float staticFriction, float kineticFriction, float margin, std::vector<ParticleParticleContact>& out)
		{
			using Math::Vector3;

			const bool self = handleA == handleB;
			SoftbodyCollisionShape& shapeA = bodyA.collision;
			const SoftbodyCollisionShape& shapeB = bodyB.collision;

			const float distance = shapeA.thickness + shapeB.thickness;
			const float reach = distance + margin;

			// Each of B's particles looks for A's particles around it, in A's hash.
			const uint32_t countB = bodyB.CollisionParticleCount(bodyB);
			for (uint32_t k = 0; k < countB; k++)
			{
				const uint32_t particleB = bodyB.HashedParticle(k);
				const Vector3& pB = bodyB.particles[particleB].pos;

				shapeA.hashGrid.Query(pB, reach, [&](uint32_t hashed)
					{
						const uint32_t particleA = bodyA.HashedParticle(hashed);

						if (self)
						{
							// Each pair once (the hash finds it from both particles), never a particle with itself,
							// and never particles next to each other in the mesh: they touch all the time.
							if (particleA <= particleB)
								return;
							if (bodyA.neighbors.AreNeighbors(particleA, particleB))
								return;
						}

						if ((bodyA.particles[particleA].pos - pB).LengthSqr() > reach * reach)
							return;

						out.push_back(ParticleParticleContact{
							handleA, particleA, handleB, particleB, distance, staticFriction, kineticFriction, 0.0f });
					});
			}
		}

		void PrepareGenerateContactWorkers(int workerCount)
		{
			// Ensure Scratch copies are enough

			while (blockScratchContacts.size() < workerCount)
			{
				blockScratchContacts.push_back({});
			}

			// Clear all scratch copies
			for (int i = 0; i < blockScratchContacts.size(); i++)
			{
				blockScratchContacts[i].Clear();
			}
		}

		template<typename T>
		static void Gather(std::vector<T>& destination, std::vector<BlockContacts>& workers, std::vector<T> BlockContacts::* list)
		{
			size_t total = destination.size();
			for (const BlockContacts& w : workers)
				total += (w.*list).size();

			destination.reserve(total);
			for (const BlockContacts& w : workers)
				destination.insert(destination.end(), (w.*list).begin(), (w.*list).end());
		}

		void GatherContacts()
		{
			// TODO: We may improve this by copying the data in parallel.

			// Gather all contacts, in one contiguous array.
			Gather(rigidContacts, blockScratchContacts, &BlockContacts::rigidContacts);
			Gather(rigidParticleContacts, blockScratchContacts, &BlockContacts::rigidParticleContacts);
			Gather(rigidTriangleContacts, blockScratchContacts, &BlockContacts::rigidTriangleContacts);
			Gather(particleTriangleContacts, blockScratchContacts, &BlockContacts::particleTriangleContacts);
			Gather(particleParticleContacts, blockScratchContacts, &BlockContacts::particleParticleContacts);
		}

	public:
		// Builds internal acceleration structures for soft contacts
		// After the broad phase: hashes the surface particles of every softbody that is in a softbody - softbody pair
		// or has self collision. The others keep their old hash, unused.
		void PrepareSoftContacts(const PhysicsWorldOptions& worldOptions, const BroadPhase& broadPhase, const ColliderCollection& colliders, SoftbodyCollection& softbodies, Collections::ThreadPool& threadPool)
		{
			// Clear last step's flag on the active softbodies, then build for pairs and self collision.
			for (Softbody& body : softbodies.GetActiveSet().bodies)
				body.InvalidateCollisionHash();

			// Clear data
			softbodiesToPrepare.clear();

			// Mark for prepare softbodies that have possible collisions (are in the broad phase pairs)
			for (const BroadPhasePair& pair : broadPhase.GetPairs())
			{
				const OwnerHandle ownerA = colliders.colliders[pair.colA].owner;
				const OwnerHandle ownerB = colliders.colliders[pair.colB].owner;
				
				// Only soft-soft pairs for now
				// TODO: Maybe use for soft-rigid pairs later?
				if (ownerA.GetOwnerType() != OwnerType::Softbody || ownerB.GetOwnerType() != OwnerType::Softbody)
					continue;

				const Collider& colA = colliders.colliders[pair.colA];
				const Collider& colB = colliders.colliders[pair.colB];

				// If their layers do not collide, continue.
				if (!worldOptions.collisionMatrix.ShouldCollide(colA.GetLayer(), colB.GetLayer()))
					continue;

				if (ownerA.GetOwnerType() == OwnerType::Softbody)
				{
					softbodiesToPrepare.push_back(SoftbodyHandle(ownerA.GetOwnerHandle()));
				}

				if (ownerB.GetOwnerType() == OwnerType::Softbody)
				{
					softbodiesToPrepare.push_back(SoftbodyHandle(ownerB.GetOwnerHandle()));
				}
			}
			
			// Mark for prepare self-colliding bodies
			const SoftbodySet& activeSet = softbodies.GetActiveSet();
			for (int i=0; i<activeSet.Size(); i++)
			{
				const Softbody& body = activeSet.bodies[i];

				if (body.hasCollision && body.collision.selfCollision)
				{
					softbodiesToPrepare.push_back(activeSet.indexToHandle[i]);
				}
			}

			// A body can be in several pairs: keep each body once
			std::sort(softbodiesToPrepare.begin(), softbodiesToPrepare.end(),
				[](SoftbodyHandle a, SoftbodyHandle b) { return (int)a < (int)b; });
			softbodiesToPrepare.erase(std::unique(softbodiesToPrepare.begin(), softbodiesToPrepare.end()), softbodiesToPrepare.end());

			// Prepare bodies
			Utilities::ParallelFor(threadPool, softbodiesToPrepare.size(), 1, [&](int start, int end, int worker)
				{
					for (int i = start; i < end; i++)
					{

						softbodies.GetInternalSoftbody(softbodiesToPrepare[i]).BuildCollisionHash();
					}
				});
		}

		void GenerateContacts(const PhysicsWorldOptions& options, const CollisionFilter& collisionFilter, const BroadPhase& broadPhase, const ColliderCollection& colliders, const SurfaceMaterialCollection& surfaceMaterials, const ShapeCollection& shapes, const RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, float margin, float dt, Quanta::Collections::ThreadPool& threadPool)
		{
			// Clear old contacts
			rigidContacts.clear();
			rigidParticleContacts.clear();
			rigidTriangleContacts.clear();
			particleTriangleContacts.clear();
			particleParticleContacts.clear();

			PrepareGenerateContactWorkers(threadPool.GetWorkerCount());

			// Parallely detect contacts
			const std::vector<BroadPhasePair>& pairs = broadPhase.GetPairs();
			Utilities::ParallelFor(threadPool, pairs.size(), 4, [&](int start, int end, int worker)
			{
					// TODO: To achieve deterministic results, we may store the results indexed by blocks,
					// instead of by worker index.

					for (int i = start; i < end; i++)
					{
						const BroadPhasePair& pair = pairs[i];

						const Collider& colA = colliders.colliders[pair.colA];
						const Collider& colB = colliders.colliders[pair.colB];

						// Same body colliders should not collide with each other.
						if (colA.owner.GetRawValue() == colB.owner.GetRawValue())
							continue;
				
						// Check if the colliders should collide based on their layers
						// TODO: Since most objects will be left at the default layer, investigate if checking if their layer is the same
						//		 before referring to the collision matrix, saves us any time.
						// TODO: Check if we get any significan performance, by using handles and layer packed in the broad phase pairs.
						if (!options.collisionMatrix.ShouldCollide(colA.GetLayer(), colB.GetLayer()))
							continue;

						// Check if colliders should collide, based on additional per collider filter.
						if (!collisionFilter.ShouldCollide(pair.colA, colA.owner, pair.colB, colB.owner))
							continue;

						// Rigid-Rigid contacts
						if ((colA.owner.GetOwnerType() == OwnerType::Rigidbody || colA.owner.GetOwnerType() == OwnerType::None) && (colB.owner.GetOwnerType() == OwnerType::Rigidbody || colB.owner.GetOwnerType() == OwnerType::None))
						{
							ContactManifold manifold;
							if (!Collide(shapes, colA.shape, colliders.worldPose[pair.colA], colB.shape, colliders.worldPose[pair.colB], margin, manifold))
								continue;

							// TODO: Handle Trigger Contacts
							if (colA.GetIsTrigger() || colB.GetIsTrigger())
								continue;

							// Get materials
							const SurfaceMaterial& matA = surfaceMaterials.GetInternalMaterial(colA.surfaceMaterial);
							const SurfaceMaterial& matB = surfaceMaterials.GetInternalMaterial(colB.surfaceMaterial);

							const SurfaceMaterial combined = SurfaceMaterial::Combine(matA, matB);

							RigidContactManifold contact = {};
							contact.ownerA = colA.owner;
							contact.ownerB = colB.owner;
							contact.normal = manifold.normal;
							contact.pointCount = manifold.pointCount;


							contact.staticFriction = combined.staticFriction;
							contact.kineticFriction = combined.kineticFriction;

							contact.restitution = combined.restitution;
							contact.rollingResistance = combined.rollingResistance;

							for (int i = 0; i < manifold.pointCount; i++)
							{
								// The test gives one point per contact, midway between the two surfaces. Each body gets the point on its own surface.
								const Math::Vector3 onA = manifold.points[i].point + (0.5f * manifold.points[i].depth) * manifold.normal;
								const Math::Vector3 onB = manifold.points[i].point - (0.5f * manifold.points[i].depth) * manifold.normal;

								contact.points[i].localPointA = ToBodyLocal(rigidbodies, colA.owner, onA);
								contact.points[i].localPointB = ToBodyLocal(rigidbodies, colB.owner, onB);
								contact.points[i].correctionLambda = 0.0f;
							}

							blockScratchContacts[worker].rigidContacts.push_back(contact);
						}

						// Soft-Soft contacts
						else if (colA.owner.GetOwnerType() == OwnerType::Softbody && colB.owner.GetOwnerType() == OwnerType::Softbody)
						{
							// TODO: Handle Trigger Contacts
							if (colA.GetIsTrigger() || colB.GetIsTrigger())
								continue;

							const SoftbodyHandle handleA = colA.owner.GetOwnerHandle();
							const SoftbodyHandle handleB = colB.owner.GetOwnerHandle();

							Softbody& bodyA = softbodies.GetInternalSoftbody(colA.owner.GetOwnerHandle());
							Softbody& bodyB = softbodies.GetInternalSoftbody(colB.owner.GetOwnerHandle());

							// Get materials
							const SurfaceMaterial& matA = surfaceMaterials.GetInternalMaterial(colA.surfaceMaterial);
							const SurfaceMaterial& matB = surfaceMaterials.GetInternalMaterial(colB.surfaceMaterial);

							const SurfaceMaterial combined = SurfaceMaterial::Combine(matA, matB);

							const float staticFriction = combined.staticFriction;
							const float kineticFriction = combined.kineticFriction;

							const bool trianglesA = bodyA.collision.collisionType == SoftbodyCollisionType::SurfaceTriangles;
							const bool trianglesB = bodyB.collision.collisionType == SoftbodyCollisionType::SurfaceTriangles;

							if (trianglesA && trianglesB)
							{
								GenerateParticleTriangleContacts(bodyA, handleA, bodyB, handleB, staticFriction, kineticFriction, margin, blockScratchContacts[worker].particleTriangleContacts);
								GenerateParticleTriangleContacts(bodyB, handleB, bodyA, handleA, staticFriction, kineticFriction, margin, blockScratchContacts[worker].particleTriangleContacts);
							}
							else if (trianglesA)        // B is particles
							{
								GenerateParticleTriangleContacts(bodyB, handleB, bodyA, handleA, staticFriction, kineticFriction, margin, blockScratchContacts[worker].particleTriangleContacts);
								GenerateParticleParticleContacts(bodyA, handleA, bodyB, handleB, staticFriction, kineticFriction, margin, blockScratchContacts[worker].particleParticleContacts);
							}
							else if (trianglesB)        // A is particles
							{
								GenerateParticleTriangleContacts(bodyA, handleA, bodyB, handleB, staticFriction, kineticFriction, margin, blockScratchContacts[worker].particleTriangleContacts);
								GenerateParticleParticleContacts(bodyB, handleB, bodyA, handleA, staticFriction, kineticFriction, margin, blockScratchContacts[worker].particleParticleContacts);
							}
							else
							{
								GenerateParticleParticleContacts(bodyA, handleA, bodyB, handleB, staticFriction, kineticFriction, margin, blockScratchContacts[worker].particleParticleContacts);
							}
						}

						// Soft-Rigid contacts
						else
						{
							const ColliderHandle softHandle = colA.owner.GetOwnerType() == OwnerType::Softbody ? pair.colA : pair.colB;
							const ColliderHandle rigidHandle = colA.owner.GetOwnerType() == OwnerType::Softbody ? pair.colB : pair.colA;

							const Collider& soft = colliders.colliders[softHandle];
							const Collider& rigid = colliders.colliders[rigidHandle];

							const SoftbodyMemoryLocation& memLoc = softbodies.handleToMemoryLocation[soft.owner.GetOwnerHandle()];
							const Softbody& body = softbodies.bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()];
							const float radius = body.collision.thickness;

							// Only particles inside the rigid collider's bounds can touch it.
							const Math::Pose& rigidPose = colliders.worldPose[rigidHandle];
							Math::Bounds bounds = shapes.ComputeBounds(rigid.shape, rigidPose);
							bounds.min -= radius + margin;
							bounds.max += radius + margin;

							const SurfaceMaterial& matSoft = surfaceMaterials.GetInternalMaterial(soft.surfaceMaterial);
							const SurfaceMaterial& matRigid = surfaceMaterials.GetInternalMaterial(rigid.surfaceMaterial);

							const SurfaceMaterial combined = SurfaceMaterial::Combine(matSoft, matRigid);

							const float staticFriction = combined.staticFriction;
							const float kineticFriction = combined.kineticFriction;

							switch (body.collision.collisionType)
							{
							case SoftbodyCollisionType::Particles:
							{
								for (uint32_t i = 0; i < (uint32_t)body.particles.size(); i++)
								{
									const Math::Vector3& p = body.particles[i].pos;
									if (!bounds.Contains(p))
										continue;

									ContactPoint hit;
									if (!Collide(shapes, rigid.shape, rigidPose, p, radius, margin, hit))
										continue;

									// TODO: Handle Trigger Contacts
									if (colA.GetIsTrigger() || colB.GetIsTrigger())
										continue;

									RigidParticleContact contact =
									{
										soft.owner.GetOwnerHandle(),
										i,
										rigid.owner,
										ToBodyLocal(rigidbodies, rigid.owner, hit.point),
										hit.normal,
										radius,
										staticFriction,
										kineticFriction,
										0.0f
									};

									blockScratchContacts[worker].rigidParticleContacts.push_back(contact);
								}
								break;
							}
							case SoftbodyCollisionType::SurfaceParticles:
							{
								int particleIndex;
								for (uint32_t i = 0; i < (uint32_t)body.collision.surfaceParticles.size(); i++)
								{
									particleIndex = body.collision.surfaceParticles[i];
									const Math::Vector3& p = body.particles[particleIndex].pos;
									if (!bounds.Contains(p))
										continue;

									ContactPoint hit;
									if (!Collide(shapes, rigid.shape, rigidPose, p, radius, margin, hit))
										continue;

									// TODO: Handle Trigger Contacts
									if (colA.GetIsTrigger() || colB.GetIsTrigger())
										continue;

									RigidParticleContact contact =
									{
										soft.owner.GetOwnerHandle(),
										particleIndex,
										rigid.owner,
										ToBodyLocal(rigidbodies, rigid.owner, hit.point),
										hit.normal,
										radius,
										staticFriction,
										kineticFriction,
										0.0f
									};

									blockScratchContacts[worker].rigidParticleContacts.push_back(contact);
								}
								break;
							}
							case SoftbodyCollisionType::SurfaceTriangles:
							{
								const float thickness = body.collision.thickness;
								const std::vector<uint32_t>& tris = body.collision.surfaceTriangles;

								// Vertex contacts: each surface particle against the shape, like SurfaceParticles mode.
								// One contact per particle with one normal, so a particle shared by several triangles
								// isn't pushed in different directions by each of them.
								for (const uint32_t particleIndex : body.collision.surfaceParticles)
								{
									const Math::Vector3& p = body.particles[particleIndex].pos;
									if (!bounds.Contains(p))
										continue;

									ContactPoint hit;
									if (!Collide(shapes, rigid.shape, rigidPose, p, thickness, margin, hit))
										continue;

									// TODO: Handle Trigger Contacts
									if (colA.GetIsTrigger() || colB.GetIsTrigger())
										continue;

									blockScratchContacts[worker].rigidParticleContacts.push_back(RigidParticleContact{
										soft.owner.GetOwnerHandle(), particleIndex, rigid.owner,
										ToBodyLocal(rigidbodies, rigid.owner, hit.point), hit.normal, thickness,
										staticFriction, kineticFriction, 0.0f });
								}

								for (size_t t = 0; t < tris.size(); t += 3)
								{
									const uint32_t i0 = tris[t], i1 = tris[t + 1], i2 = tris[t + 2];
									const Math::Vector3& a = body.particles[i0].pos;
									const Math::Vector3& b = body.particles[i1].pos;
									const Math::Vector3& c = body.particles[i2].pos;

									// Cheap rejection: the triangle's bounds, grown by its thickness and the margin, against the rigid collider's bounds.
									Math::Bounds triBounds(a, Math::Vector3::Zero());
									triBounds.Encapsulate(b);
									triBounds.Encapsulate(c);
									triBounds.min -= thickness + margin;
									triBounds.max += thickness + margin;
									if (!triBounds.Overlaps(bounds))
										continue;

									// Outward, because the surface triangles are wound outwards.
									const Math::Vector3 cross = Math::Vector3::Cross(b - a, c - a);
									const float area2 = cross.Length();
									if (area2 < 1e-12f)
										continue;   // Collapsed triangle
									const Math::Vector3 outward = cross / area2;

									TriangleContactManifold hits;
									if (!Collide(shapes, rigid.shape, rigidPose, a, b, c, outward, thickness, margin, hits))    // Dispatch on sphere / capsule
										continue;

									// TODO: Handle Trigger Contacts
									if (colA.GetIsTrigger() || colB.GetIsTrigger())
										continue;

									for (int h = 0; h < hits.count; h++)
									{
										const TriangleContact& hit = hits.contacts[h];

										// A hit at a triangle corner is that particle's vertex contact, already made above.
										constexpr float kVertex = 1.0f - 1e-4f;
										if (hit.bar.x > kVertex || hit.bar.y > kVertex || hit.bar.z > kVertex)
											continue;

										blockScratchContacts[worker].rigidTriangleContacts.push_back(RigidTriangleContact{
											soft.owner.GetOwnerHandle(), {i0, i1, i2}, hit.bar,
											rigid.owner, ToBodyLocal(rigidbodies, rigid.owner, hit.point), hit.normal, thickness,
											staticFriction, kineticFriction, 0.0f });
									}
								}
								break;
							}
							}
						}				
			
					}

			});

			GatherContacts();
		}

		std::vector<RigidContactManifold>& GetRigidContacts()
		{
			return rigidContacts;
		}
	
		std::vector<RigidParticleContact>& GetRigidParticleContacts()
		{
			return rigidParticleContacts;
		}
	
		std::vector<RigidTriangleContact>& GetRigidTriangleContacts()
		{
			return rigidTriangleContacts;
		}

		std::vector<ParticleTriangleContact>& GetParticleTriangleContacts()
		{
			return particleTriangleContacts;
		}

		std::vector<ParticleParticleContact>& GetParticleParticleContacts()
		{
			return particleParticleContacts;
		}
};
}