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
		//std::vector<ParticleContact> softRigidContacts;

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
		void GenerateContacts(const BroadPhase& broadPhase, const ColliderCollection& colliders, const SurfaceMaterialCollection& surfaceMaterials, const ShapeCollection& shapes, const RigidbodyCollection& rigidbodies, float margin)
		{
			// Clear old contacts
			rigidContacts.clear();

			const std::vector<BroadPhasePair>& pairs = broadPhase.GetPairs();

			for (const BroadPhasePair& pair : pairs)
			{
				const Collider& colA = colliders.colliders[pair.colA];
				const Collider& colB = colliders.colliders[pair.colB];

				// Softbody pairs take the particle path instead.
				if (colA.owner.GetOwnerType() == OwnerType::Softbody || colB.owner.GetOwnerType() == OwnerType::Softbody)
					continue;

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
		}


		std::vector<RigidContactManifold>& GetRigidContacts()
		{
			return rigidContacts;
		}
	};
}