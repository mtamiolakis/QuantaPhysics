#pragma once

#include <QUANTA_API.h>
#include <Quanta/Collections/Span.h>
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

		// The number of points of the contact now: 0 if the contact is gone.
		int GetContactPointCount() const;

		// Fills up to 'capacity' points of the contact now, with normals from A towards B.
		// Returns the number written: 0 if the contact is gone.
		int GetContactPoints(ContactPointInfo* outPoints, int capacity) const;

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

	// The contacts that started/ended during the last step, valid until the next step.
	struct ContactEvents
	{
		Collections::Span<ContactBeginEvent> begin;
		Collections::Span<ContactEndEvent> end;
	};
}