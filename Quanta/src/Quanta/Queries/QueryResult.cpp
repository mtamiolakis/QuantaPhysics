#include "qtpch.h"
#include "QueryResult.h"

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Collisions/ColliderElements.h>

namespace Quanta
{
	bool QueryResult::IsColliderUnchanged() const
	{
		QT_ASSERT(world != nullptr, "The result isn't from a query");
		if (world == nullptr)
			return false;

		const bool unchanged = world->colliders.ColliderExists(collider) &&
			world->colliders.GetInternalCollider(collider).shape.GetRawValue() == shape.GetRawValue();

		QT_ASSERT(unchanged, "The hit collider was removed, or its shape changed, since the query");
		return unchanged;
	}

	int QueryResult::GetSoftbodyParticles(int outParticles[3]) const
	{
		if (!IsColliderUnchanged())
			return 0;

		const int count = GetColliderElementSoftbodyParticles(*world, collider, feature, index, outParticles);
		QT_ASSERT(count > 0, "The hit isn't on a softbody");
		return count;
	}

	Math::Vector3 QueryResult::GetPointVelocity() const
	{
		if (!IsColliderUnchanged())
			return Math::Vector3::Zero();

		switch (owner.GetOwnerType())
		{
		case OwnerType::Rigidbody:
		{
			const RigidbodyHandle body(owner.GetOwnerHandle());
			const RigidbodyVelocity& velocity = world->rigidbodies.GetInternalVelocity(body);
			const Math::Vector3& centerOfMass = world->rigidbodies.GetInternalBodyState(body).position;
			return velocity.linearVel + Math::Vector3::Cross(velocity.angularVel, worldPosition - centerOfMass);
		}

		case OwnerType::Softbody:
		{
			const Softbody& body = world->softbodies.GetInternalSoftbody(SoftbodyHandle(owner.GetOwnerHandle()));

			int particles[3];
			const int count = GetSoftbodyParticles(particles);
			const Math::Vector3 weights = GetBarycentric();
			const float w[3] = { weights.x, weights.y, weights.z };

			Math::Vector3 velocity = Math::Vector3::Zero();
			for (int i = 0; i < count; i++)
				velocity += w[i] * body.vel[particles[i]];

			return velocity;
		}

		default:
			return Math::Vector3::Zero();
		}
	}

	SurfaceMaterialHandle QueryResult::GetSurfaceMaterial() const
	{
		if (!IsColliderUnchanged())
			return SurfaceMaterialHandle(0);

		return world->colliders.GetInternalCollider(collider).surfaceMaterial;
	}

	bool QueryResult::GetTriangle(Math::Vector3& outA, Math::Vector3& outB, Math::Vector3& outC) const
	{
		if (!IsColliderUnchanged())
			return false;

		const bool found = GetColliderElementTriangle(*world, collider, feature, index, outA, outB, outC);
		QT_ASSERT(found, "The hit isn't on a triangle");
		return found;
	}
}