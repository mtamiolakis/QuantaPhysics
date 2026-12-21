#pragma once

#include <QUANTA_API.h>
#include <Quanta/Collections/Span.h>
#include <Quanta/Collisions/ShapeFeature.h>
#include <Quanta/Handles/ColliderHandle.h>

#include <vector>

namespace Quanta
{
	class PhysicsWorld;
	class TriggerSystem;

	/**
	 * @brief One element of a visitor's shape inside a trigger.
	 * @ingroup Events
	 */
	struct TriggerElement
	{
		ShapeFeature feature;	///< The kind of element: SoftParticle, SoftSegment or SoftTriangle.
		int index;				///< The element's index in the visitor's shape.
	};

	/**
	 * @brief A collider that entered a trigger during the last step.
	 * @ingroup Events
	 */
	class QUANTA_API TriggerBeginEvent
	{
	public:
		/** @brief Gets the trigger. */
		ColliderHandle GetTrigger() const { return trigger; }

		/** @brief Gets the collider that entered the trigger. */
		ColliderHandle GetVisitor() const { return visitor; }

		/** @brief Gets the number of the visitor's elements inside the trigger now. Same as PhysicsWorld::GetTriggerElementCount. */
		int GetElementCount() const;

		/**
		 * @brief Writes the visitor's elements inside the trigger now. Same as PhysicsWorld::GetTriggerElements.
		 * @param outElements The buffer to write to.
		 * @param capacity The most elements to write.
		 * @return The number of elements written.
		 */
		int GetElements(TriggerElement* outElements, int capacity) const;

		/**
		 * @brief Appends the visitor's elements inside the trigger now. Same as PhysicsWorld::GetTriggerElements.
		 * @param outElements The vector to append to. It isn't cleared.
		 * @return The number of elements added.
		 */
		int GetElements(std::vector<TriggerElement>& outElements) const;

	private:
		friend class TriggerSystem;
		friend struct EventLayout;	// The C API's layout checks

		TriggerBeginEvent(PhysicsWorld* world, const ColliderHandle trigger, const ColliderHandle visitor)
			: world(world), trigger(trigger), visitor(visitor)
		{}

		PhysicsWorld* world;
		ColliderHandle trigger;
		ColliderHandle visitor;
	};

	/**
	 * @brief A collider that left a trigger during the last step.
	 * @ingroup Events
	 */
	class TriggerEndEvent
	{
	public:
		/** @brief Gets the trigger. */
		ColliderHandle GetTrigger() const { return trigger; }

		/** @brief Gets the collider that left the trigger. It may no longer exist, if it was removed. */
		ColliderHandle GetVisitor() const { return visitor; }

	private:
		friend class TriggerSystem;
		friend struct EventLayout;	// The C API's layout checks

		TriggerEndEvent(const ColliderHandle trigger, const ColliderHandle visitor)
			: trigger(trigger), visitor(visitor)
		{}

		ColliderHandle trigger;
		ColliderHandle visitor;
	};

	/**
	 * @brief The trigger events of the last step. Valid until the next step.
	 * @ingroup Events
	 */
	struct TriggerEvents
	{
		Collections::Span<TriggerBeginEvent> begin;	///< The colliders that entered a trigger.
		Collections::Span<TriggerEndEvent> end;		///< The colliders that left a trigger.
	};
}