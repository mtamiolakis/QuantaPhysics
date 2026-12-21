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

	/**
	 * @brief Two colliders that started touching during the last step.
	 * @ingroup Events
	 */
	class QUANTA_API ContactBeginEvent
	{
	public:
		/** @brief Gets the first collider of the pair. */
		ColliderHandle GetColliderA() const { return pair.First(); }

		/** @brief Gets the second collider of the pair. */
		ColliderHandle GetColliderB() const { return pair.Second(); }

		/** @brief Gets the other collider of the pair, given one of them. */
		ColliderHandle GetOther(const ColliderHandle self) const { return pair.Other(self); }

		/** @brief Gets the number of points the contact has now. 0 if the contact is gone. */
		int GetContactPointCount() const;

		/**
		 * @brief Writes the points the contact has now, with normals from collider A towards collider B.
		 * @param outPoints The buffer to write to.
		 * @param capacity The most points to write. Use GetContactPointCount to size the buffer.
		 * @return The number of points written. 0 if the contact is gone.
		 */
		int GetContactPoints(ContactPointInfo* outPoints, int capacity) const;

	private:
		friend class ContactPairCache;
		friend struct EventLayout;	// The C API's layout checks

		ContactBeginEvent(const PhysicsWorld* world, const ColliderPair pair)
			: world(world), pair(pair)
		{}

		const PhysicsWorld* world;
		ColliderPair pair;
	};

	/**
	 * @brief Two colliders that stopped touching during the last step.
	 *
	 * Removing a touching collider also ends its contacts, so either collider may no longer exist.
	 * @ingroup Events
	 */
	class ContactEndEvent
	{
	public:
		/** @brief Gets the first collider of the pair. */
		ColliderHandle GetColliderA() const { return pair.First(); }

		/** @brief Gets the second collider of the pair. */
		ColliderHandle GetColliderB() const { return pair.Second(); }

		/** @brief Gets the other collider of the pair, given one of them. */
		ColliderHandle GetOther(const ColliderHandle self) const { return pair.Other(self); }

	private:
		friend class ContactPairCache;
		friend struct EventLayout;	// The C API's layout checks

		explicit ContactEndEvent(const ColliderPair pair)
			: pair(pair)
		{}

		ColliderPair pair;
	};

	/**
	 * @brief The contacts that began and ended during the last step. Valid until the next step.
	 * @ingroup Events
	 */
	struct ContactEvents
	{
		Collections::Span<ContactBeginEvent> begin;	///< The pairs that started touching.
		Collections::Span<ContactEndEvent> end;		///< The pairs that stopped touching.
	};
}