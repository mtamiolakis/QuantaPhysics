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

	void TriggerBeginEvent::GetElements(std::vector<TriggerElement>& outElements) const
	{
		world->GetTriggerElements(trigger, visitor, outElements);
	}
}