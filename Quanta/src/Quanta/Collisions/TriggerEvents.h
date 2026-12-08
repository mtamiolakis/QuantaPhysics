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

	// One part of a visitor's shape inside a trigger.
	struct TriggerElement
	{
		ShapeFeature feature;	// SoftParticle, SoftSegment, SoftTriangle: the element's index in the shape (shape particle, segment or triangle)
		int index;
	};

	// A collider that entered a trigger during the last step.
	class QUANTA_API TriggerBeginEvent
	{
	public:
		ColliderHandle GetTrigger() const { return trigger; }
		ColliderHandle GetVisitor() const { return visitor; }

		// Same as the PhysicsWorld calls, for this pair.
		int GetElementCount() const;
		int GetElements(TriggerElement* outElements, int capacity) const;
		void GetElements(std::vector<TriggerElement>& outElements) const;

	private:
		friend class TriggerSystem;

		TriggerBeginEvent(const PhysicsWorld* world, const ColliderHandle trigger, const ColliderHandle visitor)
			: world(world), trigger(trigger), visitor(visitor)
		{}

		const PhysicsWorld* world;
		ColliderHandle trigger;
		ColliderHandle visitor;
	};

	// A collider that left a trigger during the last step.
	class TriggerEndEvent
	{
	public:
		ColliderHandle GetTrigger() const { return trigger; }
		ColliderHandle GetVisitor() const { return visitor; }	// May be invalid: the visitor was removed

	private:
		friend class TriggerSystem;

		TriggerEndEvent(const ColliderHandle trigger, const ColliderHandle visitor)
			: trigger(trigger), visitor(visitor)
		{}

		ColliderHandle trigger;
		ColliderHandle visitor;
	};

	// The trigger events of the last step, valid until the next step.
	struct TriggerEvents
	{
		Collections::Span<TriggerBeginEvent> begin;
		Collections::Span<TriggerEndEvent> end;
	};
}