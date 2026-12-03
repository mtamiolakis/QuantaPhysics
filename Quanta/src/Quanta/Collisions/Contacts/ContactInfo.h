#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/ColliderHandle.h>

namespace Quanta
{
	// One point of a contact, in world space.
	struct ContactPointInfo
	{
		Math::Vector3 position;		// Midway between the two surfaces
		Math::Vector3 normal;		// From colliderA towards colliderB
		float separation;			// Along the normal: negative when penetrating
		float normalImpulse;		// Ns - The push during the last step: above 0 if the point touched at any time in it. Divide by the step time for a force
	};

	// The contact between two colliders.
	struct ContactInfo
	{
		ColliderHandle colliderA;
		ColliderHandle colliderB;
		int pointCount = 0;
		ContactPointInfo points[4];
	};
}