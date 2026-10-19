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

#include <vector>

namespace Quanta
{
	class NarrowPhase
	{
	private:
		std::vector<RigidContactManifold> rigidContacts;
		std::vector<RigidParticleContact> rigidParticleContacts;
		std::vector<RigidTriangleContact> rigidTriangleContacts;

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

	public:
		void GenerateContacts(const BroadPhase& broadPhase, const ColliderCollection& colliders, const SurfaceMaterialCollection& surfaceMaterials, const ShapeCollection& shapes, const RigidbodyCollection& rigidbodies, const SoftbodyCollection& softbodies, float margin)
		{
			// Clear old contacts
			rigidContacts.clear();
			rigidParticleContacts.clear();
			rigidTriangleContacts.clear();

			const std::vector<BroadPhasePair>& pairs = broadPhase.GetPairs();

			for (const BroadPhasePair& pair : pairs)
			{
				const Collider& colA = colliders.colliders[pair.colA];
				const Collider& colB = colliders.colliders[pair.colB];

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
					// TODO: Add this.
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
};
}