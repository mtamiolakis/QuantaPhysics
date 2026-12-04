#include "ContactEvents.h"

#include <Quanta/PhysicsWorld.h>

namespace Quanta
{
	int ContactBeginEvent::GetContactPointCount() const
	{
		return world->GetContactPointCount(pair.First(), pair.Second());
	}

	int ContactBeginEvent::GetContactPoints(ContactPointInfo* outPoints, const int capacity) const
	{
		return world->GetContactPoints(pair.First(), pair.Second(), outPoints, capacity);
	}
}