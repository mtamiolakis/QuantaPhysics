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
		uint32_t motionLocks; // for locked axis

		float linearDamping;
		float angularDamping;

		float gravityScale;

		// Padding
	};

	struct RigidbodyVelocity
	{
		Math::Vector3 linearVel;
		Math::Vector3 angularVel;
	};

	// Forces applied by the user this step, in world space. Cleared after each step.
	struct RigidbodyForces
	{
		Math::Vector3 force;    // At the center of mass
		Math::Vector3 torque;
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