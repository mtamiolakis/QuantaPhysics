#include "ContactEvents.h"

#include <Quanta/PhysicsWorld.h>

namespace Quanta
{
	bool ContactBeginEvent::GetContact(ContactInfo& outInfo) const
	{
		return world->GetContact(pair.First(), pair.Second(), outInfo);
	}

	float ContactBeginEvent::GetTotalNormalImpulse() const
	{
		ContactInfo info;
		if (!GetContact(info))
			return 0.0f;

		float total = 0.0f;
		for (int i = 0; i < info.pointCount; i++)
			total += info.points[i].normalImpulse;

		return total;
	}
}