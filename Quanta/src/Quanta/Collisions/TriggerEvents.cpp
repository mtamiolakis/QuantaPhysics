#include "TriggerEvents.h"

#include <Quanta/PhysicsWorld.h>

namespace Quanta
{
	int TriggerBeginEvent::GetElementCount() const
	{
		return world->GetTriggerElementCount(trigger, visitor);
	}

	int TriggerBeginEvent::GetElements(TriggerElement* outElements, const int capacity) const
	{
		return world->GetTriggerElements(trigger, visitor, outElements, capacity);
	}

	int TriggerBeginEvent::GetElements(std::vector<TriggerElement>& outElements) const
	{
		return world->GetTriggerElements(trigger, visitor, outElements);
	}
}