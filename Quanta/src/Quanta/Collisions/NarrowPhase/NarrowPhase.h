#pragma once

#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/NarrowPhase/Collide.h>

#include <Quanta/Collisions/BroadPhase/BroadPhase.h>
#include <Quanta/Collisions/ColliderCollection.h>
#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Shapes/ShapeCollection.h>

#include <vector>

namespace Quanta
{
	class NarrowPhase
	{
	private:
		std::vector<RigidContactManifold> rigidContacts;
		//std::vector<ParticleContact> softRigidContacts;

		// The signature every entry of the table has: shapes given by handle.
		using CollideFunction = bool (*)(const ShapeCollection& shapes,
			ShapeHandle a, const Math::Pose& poseA,
			ShapeHandle b, const Math::Pose& poseB,
			ContactManifold& out);
		
		// The test for every pair of shape types, indexed by [type of A][type of B].
		// Only filled where A's type comes before or is the same as B's: Collide() swaps the other pairs.
		// nullptr: no test written yet.
		static constexpr CollideFunction collideTable[(int)ShapeType::Count][(int)ShapeType::Count] =
		{
			//              Sphere								Box								Capsule
			/* Sphere  */ { TestShapes<Sphere, Sphere, Test>,	TestShapes<Sphere, Box, Test>,	TestShapes<Sphere, Capsule, Test> },
			/* Box     */ { nullptr,							nullptr,						nullptr },
			/* Capsule */ { nullptr,							nullptr,						nullptr },
		};


		// A world point in the owner's mass frame. A static collider has no body, so its points stay in world space.
		Math::Vector3 ToBodyLocal(const RigidbodyCollection& rigidbodies, OwnerHandle owner, const Math::Vector3& worldPoint)
		{
			if (owner.GetOwnerType() == OwnerType::None)
				return worldPoint;

			const RigidbodyMemoryLocation& memLoc = rigidbodies.handleToMemoryLocation[owner.GetOwnerHandle()];
			const RigidbodyState& state = rigidbodies.bodySets[memLoc.GetSetIndex()].currState[memLoc.GetIndex()];

			return state.rotation.Inverse().Rotate(worldPoint - state.position);
		}

		// Tests two shapes. The manifold's normal points from A towards B.
		inline bool Collide(const ShapeCollection& shapes, ShapeHandle a, const Math::Pose& poseA, ShapeHandle b, const Math::Pose& poseB, ContactManifold& out)
		{
			const int typeA = a.GetShapeTypeIndex();
			const int typeB = b.GetShapeTypeIndex();

			out.pointCount = 0;

			// The table only has the tests where A's type comes first.
			if (typeA <= typeB)
				return collideTable[typeA][typeB](shapes, a, poseA, b, poseB, out);

			// Otherwise test the pair the other way round, and turn the normal back.
			const bool touching = collideTable[typeB][typeA](shapes, b, poseB, a, poseA, out);

			out.normal = -out.normal;

			return touching;
		}

	public:
		void GenerateContacts(const BroadPhase& broadPhase, const ColliderCollection& colliders, const ShapeCollection& shapes, const RigidbodyCollection& rigidbodies)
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
				if (!Collide(shapes, colA.shape, colliders.worldPose[pair.colA], colB.shape, colliders.worldPose[pair.colB], manifold))
					continue;

				RigidContactManifold contact = {};
				contact.ownerA = colA.owner;
				contact.ownerB = colB.owner;
				contact.normal = manifold.normal;
				contact.pointCount = manifold.pointCount;

				for (int i = 0; i < manifold.pointCount; i++)
				{
					// The test gives one point per contact, midway between the two surfaces. Each body gets the point on its own surface.
					const Math::Vector3 onA = manifold.points[i].point + (0.5f * manifold.points[i].depth) * manifold.normal;
					const Math::Vector3 onB = manifold.points[i].point - (0.5f * manifold.points[i].depth) * manifold.normal;

					contact.points[i].localPointA = ToBodyLocal(rigidbodies, colA.owner, onA);
					contact.points[i].localPointB = ToBodyLocal(rigidbodies, colB.owner, onB);
					contact.points[i].normalLambda = 0.0f;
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