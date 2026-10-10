#pragma once

#include <Quanta/Math/Math.h>

namespace Quanta
{
	using Quanta::Math::Vector3;
	using Quanta::Math::Quaternion;

	struct alignas(64) RigidbodyState 
	{
		Vector3 position;
		float invMass;
		
		Quaternion rotation;
		Vector3 invInertia;

		// Padding
	};

	struct RigidbodyVelocity
	{
		Vector3 linearVel;
		Vector3 angularVel;
	};
}