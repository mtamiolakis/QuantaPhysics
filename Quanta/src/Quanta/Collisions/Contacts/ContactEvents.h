#pragma once

#include <QUANTA_API.h>
#include <Quanta/Collisions/ColliderPair.h>
#include <Quanta/Collisions/Contacts/ContactPoint.h>

#include <vector>

namespace Quanta
{
	class PhysicsWorld;
	class ContactPairCache;

	// Two colliders that started touching during the last step
	class QUANTA_API ContactBeginEvent
	{
	public:
		ColliderHandle GetColliderA() const { return pair.First(); }
		ColliderHandle GetColliderB() const { return pair.Second(); }

		// The other collider of the pair, given one of them.
		ColliderHandle GetOther(const ColliderHandle self) const { return pair.Other(self); }

		// The contact now, with normals from A towards B.
		// Returns false if the contact no longer exists.
		bool GetContact(ContactInfo& outInfo) const;

		// Ns - The sum of the points' push during the last step. 0 if the contact is gone.
		float GetTotalNormalImpulse() const;

	private:
		friend class ContactPairCache;

		ContactBeginEvent(const PhysicsWorld* world, const ColliderPair pair)
			: world(world), pair(pair)
		{}

		const PhysicsWorld* world;
		ColliderPair pair;
	};

	// Two colliders that stopped touching during the last step.
	class ContactEndEvent
	{
	public:
		ColliderHandle GetColliderA() const { return pair.First(); }
		ColliderHandle GetColliderB() const { return pair.Second(); }

		// The other collider of the pair, given one of them.
		ColliderHandle GetOther(const ColliderHandle self) const { return pair.Other(self); }

	private:
		friend class ContactPairCache;

		explicit ContactEndEvent(const ColliderPair pair)
			: pair(pair)
		{}

		ColliderPair pair;
	};

	// The contacts that started/ended during the last step.
	struct ContactEvents
	{
		std::vector<ContactBeginEvent> begin;
		std::vector<ContactEndEvent> end;
	};
}