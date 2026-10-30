#pragma once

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

	struct TriggerEvents
	{
		std::vector<TriggerEvent> begin;
		std::vector<TriggerEvent> end;
	};

	// Per trigger, inside the engine
	struct TriggerState
	{
		ColliderHandle collider;
		std::vector<ColliderHandle> previous;   // Sorted: last step's overlaps
		std::vector<ColliderHandle> current;    // Sorted: this step's overlaps
	};
}