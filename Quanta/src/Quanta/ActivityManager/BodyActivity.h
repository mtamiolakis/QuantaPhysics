#pragma once

#include <stdint.h>

namespace Quanta
{
	struct BodyActivity
	{
		float sleepVelocityThreshold;		// The max speed threshold of this body in order to be able to sleep.

		uint8_t sleepTimestepsThreshold;	// How many steps this body must be under the velocity threshold in order to sleep.

		uint8_t timestepsUnderThreshold;

		bool sleepCandidate;
	};
}