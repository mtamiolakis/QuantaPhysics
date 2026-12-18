#pragma once

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Collisions/ColliderElements.h>

namespace Quanta
{
	// Internal: the helpers shared by RaycastResult and ShapecastResult.
	struct QueryHelpers
	{
		template <typename R>
		static bool IsColliderUnchanged(const R& r)
		{
			QT_ASSERT(r.world != nullptr, "The result isn't from a query");
			if (r.world == nullptr)
				return false;

			const bool unchanged = r.world->colliders.ColliderExists(r.collider) &&
				r.world->colliders.GetInternalCollider(r.collider).shape.GetRawValue() == r.shape.GetRawValue();

			QT_ASSERT(unchanged, "The hit collider was removed, or its shape changed, since the query");
			return unchanged;
		}

		template <typename R>
		static int GetSoftbodyParticles(const R& r, int outParticles[3])
		{
			if (!IsColliderUnchanged(r))
				return 0;

			const int count = GetColliderElementSoftbodyParticles(*r.world, r.collider, r.feature, r.index, outParticles);
			QT_ASSERT(count > 0, "The hit isn't on a softbody");
			return count;
		}

		template <typename R>
		static Math::Vector3 GetPointVelocity(const R& r)
		{
			if (!IsColliderUnchanged(r))
				return Math::Vector3::Zero();

			switch (r.owner.GetOwnerType())
			{
			case OwnerType::Rigidbody:
			{
				const RigidbodyHandle body(r.owner.GetOwnerHandle());
				const RigidbodyVelocity& velocity = r.world->rigidbodies.GetInternalVelocity(body);
				const Math::Vector3& centerOfMass = r.world->rigidbodies.GetInternalState(body).position;
				return velocity.linearVel + Math::Vector3::Cross(velocity.angularVel, r.worldPosition - centerOfMass);
			}

			case OwnerType::Softbody:
			{
				const Softbody& body = r.world->softbodies.GetInternalSoftbody(SoftbodyHandle(r.owner.GetOwnerHandle()));

				int particles[3];
				const int count = GetSoftbodyParticles(r, particles);
				const Math::Vector3 weights = r.GetBarycentric();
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

		template <typename R>
		static SurfaceMaterialHandle GetSurfaceMaterial(const R& r)
		{
			if (!IsColliderUnchanged(r))
				return SurfaceMaterialHandle(0);

			return r.world->colliders.GetInternalCollider(r.collider).surfaceMaterial;
		}

		template <typename R>
		static bool GetTriangle(const R& r, Math::Vector3& outA, Math::Vector3& outB, Math::Vector3& outC)
		{
			if (!IsColliderUnchanged(r))
				return false;

			const bool found = GetColliderElementTriangle(*r.world, r.collider, r.feature, r.index, outA, outB, outC);
			QT_ASSERT(found, "The hit isn't on a triangle");
			return found;
		}
	};
}