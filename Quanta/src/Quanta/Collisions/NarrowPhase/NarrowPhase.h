#pragma once

#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/NarrowPhase/Collide.h>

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

namespace Quanta
{
	class NarrowPhase
	{
	private:
		std::vector<RigidContactManifold> rigidContacts;
		std::vector<RigidParticleContact> rigidParticleContacts;
		std::vector<RigidTriangleContact> rigidTriangleContacts;
		std::vector<ParticleTriangleContact> particleTriangleContacts;
		std::vector<ParticleParticleContact> particleParticleContacts;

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

			const RigidbodyMemoryLocation& memLoc = rigidbodies.handleToMemoryLocation[owner.GetOwnerHandle()];
			const RigidbodySet& set = rigidbodies.bodySets[memLoc.GetSetIndex()];

			if (set.collisionDetectionMode[memLoc.GetIndex()] != CollisionDetectionMode::Speculative)
				return Math::Vector3::Zero();

			return dt * set.vel[memLoc.GetIndex()].linearVel;
		}

		// Contacts between the surface particles of 'particleBody' and the surface triangles of 'triangleBody'.
		// The same body twice means self collision: then mesh neighbours are skipped.
		void GenerateParticleTriangleContacts(Softbody& particleBody, SoftbodyHandle particleHandle,
			const Softbody& triangleBody, SoftbodyHandle triangleHandle, float staticFriction, float kineticFriction, float margin)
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

				particleShape.surfaceHashGrid.Query(query, [&](uint32_t hashed)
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

						particleTriangleContacts.push_back(ParticleTriangleContact{
							particleHandle, particle, triangleHandle, { i0, i1, i2 }, bar, normal, thickness,
							staticFriction, kineticFriction, 0.0f });
					});
			}
		}

		// Contacts between the collision particles of A and those of B, as spheres. The same body twice means self collision.
		void GenerateParticleParticleContacts(Softbody& bodyA, SoftbodyHandle handleA, Softbody& bodyB, SoftbodyHandle handleB,
			float staticFriction, float kineticFriction, float margin)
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

				shapeA.surfaceHashGrid.Query(pB, reach, [&](uint32_t hashed)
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

						particleParticleContacts.push_back(ParticleParticleContact{
							handleA, particleA, handleB, particleB, distance, staticFriction, kineticFriction, 0.0f });
					});
			}
		}

	public:
		// Builds internal acceleration structures for soft contacts
		// After the broad phase: hashes the surface particles of every softbody that is in a softbody - softbody pair
		// or has self collision. The others keep their old hash, unused.
		void NarrowPhase::PrepareSoftContacts(const PhysicsWorldOptions& worldOptions, const BroadPhase& broadPhase, const ColliderCollection& colliders, SoftbodyCollection& softbodies)
		{
			QT_PROFILE_FUNCTION();

			// 1. Which softbodies need a hash this step.
			auto prepare = [&](Softbody& body)
				{
					SoftbodyCollisionShape& shape = body.collision;
					if (shape.hasHashGridBuilt)
						return;

					// Build hash grid, either from surface particles or include internal too.
					// Pack position data.
					if (shape.collisionType == SoftbodyCollisionType::SurfaceParticles || shape.collisionType == SoftbodyCollisionType::SurfaceTriangles)
					{
						shape.hashGridPositionsPacked.resize(shape.surfaceParticles.size());
						for (size_t i = 0; i < shape.surfaceParticles.size(); i++)
							shape.hashGridPositionsPacked[i] = body.particles[shape.surfaceParticles[i]].pos;
					}
					else if (shape.collisionType == SoftbodyCollisionType::Particles)
					{
						shape.hashGridPositionsPacked.resize(body.particles.size());
						for (size_t i = 0; i < body.particles.size(); i++)
							shape.hashGridPositionsPacked[i] = body.particles[i].pos;
					}

					shape.surfaceHashGrid.Build(shape.hashGridPositionsPacked.data(), (uint32_t)shape.hashGridPositionsPacked.size(), shape.averageSurfaceEdge + 2.0f * shape.thickness);
					shape.hasHashGridBuilt = true;
				};

			// Clear last step's flag on the active softbodies, then build for pairs and self collision.
			for (Softbody& body : softbodies.GetActiveSet().bodies)
				body.collision.hasHashGridBuilt = false;

			// Prepare softbodies that have possible collisions (are in the broad phase pairs)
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

				// Body A
				if (ownerA.GetOwnerType() == OwnerType::Softbody)
				{
					const SoftbodyMemoryLocation memLoc = softbodies.handleToMemoryLocation[ownerA.GetOwnerHandle()];
					prepare(softbodies.bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()]);
				}

				// Body B
				if (ownerB.GetOwnerType() == OwnerType::Softbody)
				{
					const SoftbodyMemoryLocation memLoc = softbodies.handleToMemoryLocation[ownerB.GetOwnerHandle()];
					prepare(softbodies.bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()]);
				}
			}

			// Prepare self-colliding bodies
			for (Softbody& body : softbodies.GetActiveSet().bodies)
			{
				if (body.hasCollision && body.collision.selfCollision)
					prepare(body);
			}
		}

		void GenerateContacts(const PhysicsWorldOptions& options, const BroadPhase& broadPhase, const ColliderCollection& colliders, const SurfaceMaterialCollection& surfaceMaterials, const ShapeCollection& shapes, const RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, float margin, float dt)
		{
			QT_PROFILE_FUNCTION();

			// Clear old contacts
			rigidContacts.clear();
			rigidParticleContacts.clear();
			rigidTriangleContacts.clear();
			particleTriangleContacts.clear();
			particleParticleContacts.clear();

			const std::vector<BroadPhasePair>& pairs = broadPhase.GetPairs();

			for (const BroadPhasePair& pair : pairs)
			{
				// Same body colliders should not collide with each other.
				if (pair.colA == pair.colB)
					continue;

				const Collider& colA = colliders.colliders[pair.colA];
				const Collider& colB = colliders.colliders[pair.colB];

				// Check if the colliders should collide based on their layers
				// TODO: Since most objects will be left at the default layer, investigate if checking if their layer is the same
				//		 before referring to the collision matrix, saves us any time.
				// TODO: Check if we get any significan performance, by using handles and layer packed in the broad phase pairs.
				if (!options.collisionMatrix.ShouldCollide(colA.GetLayer(), colB.GetLayer()))
					continue;

				// Rigid-Rigid contacts
				if ((colA.owner.GetOwnerType() == OwnerType::Rigidbody || colA.owner.GetOwnerType() == OwnerType::None) && (colB.owner.GetOwnerType() == OwnerType::Rigidbody || colB.owner.GetOwnerType() == OwnerType::None))
				{
					// Two colliders of one body never collide.
					if (colA.owner.GetRawValue() == colB.owner.GetRawValue() && colA.owner.GetOwnerType() != OwnerType::None)
						continue;

					ContactManifold manifold;
					if (!Collide(shapes, colA.shape, colliders.worldPose[pair.colA], colB.shape, colliders.worldPose[pair.colB], margin, manifold))
						continue;

					// Get materials
					const SurfaceMaterial& matA = surfaceMaterials.GetInternalMaterial(colA.surfaceMaterial);
					const SurfaceMaterial& matB = surfaceMaterials.GetInternalMaterial(colB.surfaceMaterial);

					RigidContactManifold contact = {};
					contact.ownerA = colA.owner;
					contact.ownerB = colB.owner;
					contact.normal = manifold.normal;
					contact.pointCount = manifold.pointCount;

					contact.staticFriction = std::sqrt(matA.staticFriction * matB.staticFriction);
					contact.kineticFriction = std::sqrt(matA.kineticFriction * matB.kineticFriction);

					contact.restitution = std::max(matA.restitution, matB.restitution);
					contact.rollingResistance = std::max(matA.rollingResistance, matB.rollingResistance);

					for (int i = 0; i < manifold.pointCount; i++)
					{
						// The test gives one point per contact, midway between the two surfaces. Each body gets the point on its own surface.
						const Math::Vector3 onA = manifold.points[i].point + (0.5f * manifold.points[i].depth) * manifold.normal;
						const Math::Vector3 onB = manifold.points[i].point - (0.5f * manifold.points[i].depth) * manifold.normal;

						contact.points[i].localPointA = ToBodyLocal(rigidbodies, colA.owner, onA);
						contact.points[i].localPointB = ToBodyLocal(rigidbodies, colB.owner, onB);
						contact.points[i].correctionLambda = 0.0f;
					}

					rigidContacts.push_back(contact);
				}

				// Soft-Soft contacts
				else if (colA.owner.GetOwnerType() == OwnerType::Softbody && colB.owner.GetOwnerType() == OwnerType::Softbody)
				{
					const SoftbodyHandle handleA = colA.owner.GetOwnerHandle();
					const SoftbodyHandle handleB = colB.owner.GetOwnerHandle();

					Softbody& bodyA = softbodies.GetInternalSoftbody(colA.owner.GetOwnerHandle());
					Softbody& bodyB = softbodies.GetInternalSoftbody(colB.owner.GetOwnerHandle());

					// Get materials
					const SurfaceMaterial& matA = surfaceMaterials.GetInternalMaterial(colA.surfaceMaterial);
					const SurfaceMaterial& matB = surfaceMaterials.GetInternalMaterial(colB.surfaceMaterial);

					const float staticFriction = std::sqrt(matA.staticFriction * matB.staticFriction);
					const float kineticFriction = std::sqrt(matA.kineticFriction * matB.kineticFriction);

					const bool trianglesA = bodyA.collision.collisionType == SoftbodyCollisionType::SurfaceTriangles;
					const bool trianglesB = bodyB.collision.collisionType == SoftbodyCollisionType::SurfaceTriangles;

					if (trianglesA && trianglesB)
					{
						GenerateParticleTriangleContacts(bodyA, handleA, bodyB, handleB, staticFriction, kineticFriction, margin);
						GenerateParticleTriangleContacts(bodyB, handleB, bodyA, handleA, staticFriction, kineticFriction, margin);
					}
					else if (trianglesA)        // B is particles
					{
						GenerateParticleTriangleContacts(bodyB, handleB, bodyA, handleA, staticFriction, kineticFriction, margin);
						GenerateParticleParticleContacts(bodyA, handleA, bodyB, handleB, staticFriction, kineticFriction, margin);
					}
					else if (trianglesB)        // A is particles
					{
						GenerateParticleTriangleContacts(bodyA, handleA, bodyB, handleB, staticFriction, kineticFriction, margin);
						GenerateParticleParticleContacts(bodyB, handleB, bodyA, handleA, staticFriction, kineticFriction, margin);
					}
					else
					{
						GenerateParticleParticleContacts(bodyA, handleA, bodyB, handleB, staticFriction, kineticFriction, margin);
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
					const float staticFriction = std::sqrt(matSoft.staticFriction * matRigid.staticFriction);
					const float kineticFriction = std::sqrt(matSoft.kineticFriction * matRigid.kineticFriction);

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

							rigidParticleContacts.push_back(contact);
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

							rigidParticleContacts.push_back(contact);
						}
						break;
					}
					case SoftbodyCollisionType::SurfaceTriangles:
					{
						const float thickness = body.collision.thickness;
						const std::vector<uint32_t>& tris = body.collision.surfaceTriangles;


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

							TriangleContact hit;
							if (!Collide(shapes, rigid.shape, rigidPose, a, b, c, outward, thickness, margin, hit))    // Dispatch on sphere / capsule
								continue;

							rigidTriangleContacts.push_back(RigidTriangleContact{
								soft.owner.GetOwnerHandle(), {i0, i1, i2}, hit.bar,
								rigid.owner, ToBodyLocal(rigidbodies, rigid.owner, hit.point), hit.normal, thickness,
								staticFriction, kineticFriction, 0.0f });
						}
						break;
					}
					}
				}				
			}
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