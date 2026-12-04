#pragma once

#include <Quanta/Collections/Span.h>
#include <Quanta/Handles/ColliderHandle.h>

#include <vector>

namespace Quanta
{
	// Quanta/Collisions/TriggerEvents.h
	struct TriggerEvent
	{
		ColliderHandle trigger;   // The trigger collider
		ColliderHandle visitor;   // The collider that entered or left it. May be invalid in end events (removed)
	};

	// The trigger enters/leaves of the last step, valid until the next step.
	struct TriggerEvents
	{
		Collections::Span<TriggerEvent> begin;
		Collections::Span<TriggerEvent> end;
	};

	// Per trigger, inside the engine
	struct TriggerState
	{
		ColliderHandle collider;
		std::vector<ColliderHandle> previous;   // Sorted: last step's overlaps
		std::vector<ColliderHandle> current;    // Sorted: this step's overlaps
	};
}