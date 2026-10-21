#pragma once

#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Math/Math.h>

namespace Quanta
{
	enum class ObjectType
	{
		Shape, SoftbodyParticle, Triangle
	};

	// Stores information about a raycast result.
	struct RaycastResult
	{
		friend class PhysicsWorld;

	private:
		int index = -1;				// Generic index. If hit a triangle, the index of it. If hit a particle of a softbody, the particle index.
		Math::Vector3 barycentric;			// weights of the triangle's to the hit point.

	public:
		ColliderHandle collider;
		OwnerHandle owner;          // the body (rigid, soft) or none for static colliders

		float distance;             // along the ray, from its origin
		Math::Vector3 worldPosition;
		Math::Vector3 worldNormal;

		ObjectType GetHitObjectType()
		{
			if (owner.GetOwnerType() == OwnerType::None || owner.GetOwnerType() == OwnerType::Rigidbody)
				return ObjectType::Shape;
		}

		int GetParticleIndex()
		{
			return index;
		}

		int GetTriangleIndex()
		{
			return index;
		}

		Math::Vector3 GetTriangleBarycentricCoords()
		{
			return barycentric;
		}
	};
}