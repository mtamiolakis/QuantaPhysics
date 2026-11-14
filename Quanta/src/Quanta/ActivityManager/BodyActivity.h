#pragma once

#include <Quanta/Math/Math.h>

#include <stdint.h>

namespace Quanta
{
	// Sleep tracking, by motion: a body may sleep once it has stayed close to where it went still for a while.
	// Measuring how far it moved, not its velocity, ignores the velocity jitter of resting contacts.
	struct BodyActivity
	{
		float sleepVelocityThreshold;		// m/s: the body may move sleepVelocityThreshold * sleepTime from its reference and still sleep.
		float sleepTime;					// s: how long it must stay that close in order to sleep.

		float stillTime;					// s: how long it has stayed close so far.
		bool hasReference;					// false: the next update takes the reference (a new or woken body).
		bool sleepCandidate;

		Math::Vector3 referencePosition;	// Rigidbodies: the pose where the body went still. Softbodies keep per-particle references instead.
		Math::Quaternion referenceRotation;

		BodyActivity(float sleepVelocityThreshold, float sleepTime)
			: sleepVelocityThreshold(sleepVelocityThreshold), sleepTime(sleepTime), stillTime(0.0f), hasReference(false), sleepCandidate(false),
			referencePosition(Math::Vector3::Zero()), referenceRotation(Math::Quaternion::Identity())
		{}
	};
}
