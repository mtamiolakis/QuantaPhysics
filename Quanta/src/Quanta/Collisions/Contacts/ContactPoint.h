#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Collisions/HitFeature.h>

namespace Quanta
{
	// One side of a contact point: the part of the collider that touched.
	struct ContactFeature
	{
		HitFeature feature = HitFeature::Shape;
		int index = -1;										// The index of the triangle, particle or segment. -1 for shapes
		Math::Vector3 barycentric = Math::Vector3::Zero();	// Where on the element: (1, 0, 0) for a particle, (1 - t, t, 0) for a segment.
	};

	// One point of a contact, in world space.
	struct ContactPointInfo
	{
		Math::Vector3 position;		// Midway between the two surfaces. The points touching at detection, carried with their bodies to the end of the step: may trail a fast body by up to its velocity * dt
		Math::Vector3 normal;		// From colliderA towards colliderB
		float separation;			// Along the normal: negative when penetrating
		float normalImpulse;		// Ns - The push during the last step: above 0 if the point touched at any time in it. Divide by the step time for a force
		ContactFeature featureA;
		ContactFeature featureB;
	};

	// The contact between two colliders.
	// TODO: Removed once GetContactPoints replaces GetContact.
	struct ContactInfo
	{
		ColliderHandle colliderA;
		ColliderHandle colliderB;
		int pointCount = 0;
		ContactPointInfo points[4];
	};
}