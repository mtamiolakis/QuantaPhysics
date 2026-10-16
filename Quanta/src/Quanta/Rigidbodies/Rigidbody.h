#pragma once

#include <Quanta/Math/Math.h>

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

	enum class CollisionDetectionMode : uint8_t
	{
		Discrete,
		Speculative
	};
}