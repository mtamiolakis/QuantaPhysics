#include "qtpch.h"
#include "QueryResult.h"

#include <Quanta/PhysicsWorld.h>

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

	int QueryResult::GetParticles(int outParticles[3]) const
	{
		if (!IsColliderUnchanged())
			return 0;

		switch (feature)
		{
		case HitFeature::SoftParticle:
			outParticles[0] = index;
			return 1;

		case HitFeature::SoftSegment:
		{
			uint32_t p0, p1;
			world->shapes.Get<SoftbodySegmentsShape>(shape).SegmentParticles((uint32_t)index, p0, p1);
			outParticles[0] = (int)p0;
			outParticles[1] = (int)p1;
			return 2;
		}

		case HitFeature::SoftTriangle:
		{
			uint32_t p0, p1, p2;
			world->shapes.Get<SoftbodyTrianglesShape>(shape).TriangleParticles((uint32_t)index, p0, p1, p2);
			outParticles[0] = (int)p0;
			outParticles[1] = (int)p1;
			outParticles[2] = (int)p2;
			return 3;
		}

		default:
			QT_ASSERT(false, "The hit isn't on a softbody");
			return 0;
		}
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
			const int count = GetParticles(particles);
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

		if (feature == HitFeature::Triangle)
		{
			// Mesh and height field triangles are in the shape's space.
			if (shape.GetShapeType() == ShapeType::TriangleMesh)
				world->shapes.Get<TriangleMesh>(shape).GetTriangle((uint32_t)index, outA, outB, outC);
			else
				world->shapes.Get<HeightField>(shape).GetTriangle((uint32_t)index, outA, outB, outC);

			const Math::Pose& pose = world->colliders.GetInternalColliderWorldPose(collider);
			outA = pose.LocalToWorld(outA);
			outB = pose.LocalToWorld(outB);
			outC = pose.LocalToWorld(outC);
			return true;
		}

		if (feature == HitFeature::SoftTriangle)
		{
			int particles[3];
			GetParticles(particles);

			const Softbody& body = world->softbodies.GetInternalSoftbody(SoftbodyHandle(owner.GetOwnerHandle()));
			outA = body.particles[particles[0]].pos;
			outB = body.particles[particles[1]].pos;
			outC = body.particles[particles[2]].pos;
			return true;
		}

		QT_ASSERT(false, "The hit isn't on a triangle");
		return false;
	}
}