#pragma once

#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>

#include <Quanta/Math/Math.h>

namespace Quanta
{
	struct ContactPoint
	{
		Math::Vector3 point; // World space point
		float depth; // Positive when overlaping
	};

	struct ContactManifold
	{
		Math::Vector3 normal; // World space, from A to B
		ContactPoint points[4];
		int pointCount;
	};

	struct RigidContactPoint
	{
		Math::Vector3 localPointA;
		Math::Vector3 localPointB;
		float correctionLambda;			// Size of this substep's positional correction due to contact solving (0 when the contact wasn't touching) - Added by the solver.
		//float normalLambda;
		//float tangentLambda;
	};

	// Contact between 2 rigidbodies
	struct RigidContactManifold
	{
		OwnerHandle ownerA;
		OwnerHandle ownerB;

		Math::Vector3 normal; // World space
		RigidContactPoint points[4];
		int pointCount;

		// Bookeeping to avoid per contact point calculations.
		float staticFriction;
		float kineticFriction; 
		float restitution;
		float rollingResistance;
	};

	// Contact between a softbody's particle and a rigidbody
	struct ParticleContact
	{
		SoftbodyHandle softbody;
		int particleIndex;

		RigidbodyHandle rb;
	};
}