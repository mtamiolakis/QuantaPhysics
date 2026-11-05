#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Rigidbodies/InertiaTensor.h>

namespace Quanta
{
	struct alignas(64) RigidbodyState 
	{
		Math::Vector3 position;
		float invMass;
		
		Math::Quaternion rotation;
		Math::Vector3 invInertia;

		// Padding
	};

	struct RigidbodyVelocity
	{
		Math::Vector3 linearVel;
		Math::Vector3 angularVel;
	};

	struct RigidbodyActivity
	{
		float sleepVelocityThreshold;		// The max speed threshold of this body in order to be able to sleep.

		uint8_t sleepTimestepsThreshold;	// How many steps this body must be under the velocity threshold in order to sleep.

		uint8_t timestepsUnderThreshold;

		bool sleepCandidate;
	};

	// Cold data properties.
	// Not used by the solver, but needed to revert changes
	struct RigidbodyDescriptionProperties
	{
		float mass;

		Math::Vector3 centerOfMass;
		InertiaTensor inertia;

		Math::Vector3 automaticCenterOfMass;
		InertiaTensor automaticUnitInertiaTensor;

		bool automaticCenterOfMassEnabled;
		bool automaticInertiaTensorEnabled;
	};

	enum class CollisionDetectionMode : uint8_t
	{
		Discrete,
		Speculative
	};
}