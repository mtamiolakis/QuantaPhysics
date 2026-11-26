#pragma once

#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Math/Math.h>

namespace Quanta
{
	// Stores information about a shapecast result.
	struct ShapecastResult
	{
		friend class PhysicsWorld;

	private:
		int index = -1;   // Mesh and height field hits: the triangle. -1 otherwise

	public:
		ColliderHandle collider;
		OwnerHandle owner;              // The body (rigid, soft) or none for static colliders

		float distance = 0.0f;          // How far the shape moved along the path before touching
		Math::Vector3 worldPosition;    // The contact point, on the hit collider's surface
		Math::Vector3 worldNormal;      // Out of the hit collider, towards the shape

		bool startedOverlapping = false;   // Already touching at the start: distance is 0
		float depth = 0.0f;                // How deep, if it started overlapping

		// For mesh and height field hits, -1 otherwise.
		int GetTriangleIndex() const
		{
			return index;
		}
	};
}