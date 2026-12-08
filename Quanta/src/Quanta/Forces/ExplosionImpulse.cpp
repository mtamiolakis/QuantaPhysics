#include "qtpch.h"
#include "ExplosionImpulse.h"

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Forces/Explosion.h>
#include <Quanta/Collisions/Distance/Gjk.h>
#include <Quanta/Collisions/Distance/ShapeProxy.h>
#include <Quanta/Rigidbodies/RigidbodyRef.h>
#include <Quanta/Diagnostics/Validation.h>

#include <algorithm>
#include <cmath>

namespace Quanta
{
	namespace
	{
		using Math::Vector3;
		using Math::Pose;

		// The share of the full impulse at 'distance' from the centre: all of it within the radius, fading to none over the falloff.
		float Scale(const Explosion& e, float distance)
		{
			if (distance <= e.radius)
				return 1.0f;

			if (e.falloff <= 0.0f)
				return 0.0f;

			return std::clamp((e.radius + e.falloff - distance) / e.falloff, 0.0f, 1.0f);
		}

		// Unit direction from the centre to 'point'. Up when on it.
		Vector3 Direction(const Explosion& e, const Vector3& point)
		{
			const Vector3 d = point - e.position;
			const float length = d.Length();
			return length > 1e-6f ? d * (1.0f / length) : Vector3(0.0f, 1.0f, 0.0f);
		}

		// ---- Rigid shapes: the area facing unit 'direction' (local space) ----

		float ProjectedArea(const Sphere& sphere, const Vector3&)
		{
			return Math::kPi * sphere.radius * sphere.radius;
		}

		float ProjectedArea(const Capsule& capsule, const Vector3& direction)
		{
			const float sine = std::sqrt(std::max(0.0f, 1.0f - direction.y * direction.y));
			return Math::kPi * capsule.radius * capsule.radius + 2.0f * capsule.radius * (2.0f * capsule.halfHeight) * sine;
		}

		float ProjectedArea(const Box& box, const Vector3& direction)
		{
			const Vector3& h = box.halfExtents;
			return 4.0f * (h.y * h.z * std::abs(direction.x) + h.x * h.z * std::abs(direction.y) + h.x * h.y * std::abs(direction.z));
		}

		float ProjectedArea(const ConvexHull& hull, const Vector3& direction)
		{
			// Every face counted from both sides: half of it faces the blast.
			float area = 0.0f;
			for (size_t f = 0; f < hull.faceEdges.size(); f++)
			{
				Vector3 centroid;
				area += hull.ComputeFaceArea(f, centroid) * std::abs(Vector3::Dot(hull.planes[f].normal, direction));
			}
			return 0.5f * area;
		}

		void ExplodeRigid(PhysicsWorld& world, const ShapeCollection& shapes, float invMass, const Pose& pose, const Collider& col, const Explosion& e)
		{
			const RigidbodyHandle body(col.owner.GetOwnerHandle());
			if (invMass == 0.0f)
				return;

			if (ShapeCollection::GetCategory(col.shape.GetShapeType()) != ShapeCategory::Convex)
				return;

			const Vector3 origin = Vector3::Zero();
			const ShapeProxy center = ShapeProxy::FromInline(&origin, 1, 0.0f);
			const Pose centerPose(e.position, Math::Quaternion::Identity());

			shapes.VisitConvex(col.shape, [&](const auto& shape)
				{
					const DistanceOutput closest = ShapeDistance(MakeProxy(shape), pose, center, centerPose);
					const float scale = Scale(e, closest.distance);
					if (scale <= 0.0f)
						return;

					// Centre inside the shape: push from the shape's middle.
					const Vector3 point = closest.coresOverlap || closest.distance <= 0.0f ? pose.position : closest.pointA;
					const Vector3 direction = Direction(e, point);
					const float area = ProjectedArea(shape, pose.rotation.Conjugate().Rotate(direction));

					RigidbodyRef(body, &world).ApplyImpulseAtPoint((e.impulsePerArea * area * scale) * direction, point, true);
				});
		}

		// ---- Soft shapes: each element pushed by its own distance and facing area ----

		// Splits 'impulse' evenly over the element's particles. Pinned particles ignore it.
		void PushParticles(Softbody& body, const uint32_t* particles, int count, const Vector3& impulse)
		{
			const Vector3 share = (1.0f / (float)count) * impulse;
			for (int i = 0; i < count; i++)
			{
				const uint32_t p = particles[i];
				body.vel[p] += body.particles[p].invMass * share;
			}
		}

		void ExplodeShape(const SoftbodyParticlesShape& shape, const Explosion& e, Softbody& body)
		{
			const float radius = shape.GetRadius();
			const float area = Math::kPi * radius * radius;

			for (uint32_t i = 0; i < shape.PointCount(); i++)
			{
				const uint32_t p = shape.PointSoftbodyParticle(i);
				const Vector3& position = body.particles[p].pos;

				const float scale = Scale(e, (position - e.position).Length() - radius);
				if (scale > 0.0f)
					PushParticles(body, &p, 1, (e.impulsePerArea * area * scale) * Direction(e, position));
			}
		}

		void ExplodeShape(const SoftbodySegmentsShape& shape, const Explosion& e, Softbody& body)
		{
			const float radius = shape.GetRadius();

			for (uint32_t s = 0; s < shape.SegmentCount(); s++)
			{
				uint32_t v0, v1;
				shape.SegmentEnds(s, v0, v1);
				const uint32_t p[2] = { shape.PointSoftbodyParticle(v0), shape.PointSoftbodyParticle(v1) };

				const Vector3& a = body.particles[p[0]].pos;
				const Vector3& b = body.particles[p[1]].pos;
				const float length = (b - a).Length();
				if (length <= 0.0f)
					continue;

				const Vector3 middle = 0.5f * (a + b);
				const float scale = Scale(e, (middle - e.position).Length() - radius);
				if (scale <= 0.0f)
					continue;

				// The side facing the blast: 2r by the length, by how square the segment is to it.
				const Vector3 direction = Direction(e, middle);
				const float sine = Vector3::Cross((b - a) * (1.0f / length), direction).Length();
				PushParticles(body, p, 2, (e.impulsePerArea * 2.0f * radius * length * sine * scale) * direction);
			}
		}

		void ExplodeShape(const SoftbodyTrianglesShape& shape, const Explosion& e, Softbody& body)
		{
			const float radius = shape.GetRadius();
			const bool twoSided = shape.IsDoubleSided();

			for (uint32_t t = 0; t < shape.TriangleCount(); t++)
			{
				uint32_t v0, v1, v2;
				shape.TriangleCorners(t, v0, v1, v2);
				const uint32_t p[3] = { shape.PointSoftbodyParticle(v0), shape.PointSoftbodyParticle(v1), shape.PointSoftbodyParticle(v2) };

				const Vector3& a = body.particles[p[0]].pos;
				const Vector3& b = body.particles[p[1]].pos;
				const Vector3& c = body.particles[p[2]].pos;

				const Vector3 centroid = (1.0f / 3.0f) * (a + b + c);
				const float scale = Scale(e, (centroid - e.position).Length() - radius);
				if (scale <= 0.0f)
					continue;

				// A one-sided triangle is pushed only when its outside faces the centre.
				const Vector3 direction = Direction(e, centroid);
				const float facing = -Vector3::Dot(0.5f * Vector3::Cross(b - a, c - a), direction);
				const float area = twoSided ? std::abs(facing) : facing;
				if (area > 0.0f)
					PushParticles(body, p, 3, (e.impulsePerArea * area * scale) * direction);
			}
		}
	}

	void ApplyExplosion(PhysicsWorld& world, ColliderHandle collider, const Explosion& explosion)
	{
		const Collider& col = world.colliders.GetInternalCollider(collider);
		if (col.IsTrigger())
			return;

		switch (col.owner.GetOwnerType())
		{
		case OwnerType::Rigidbody:
		{
			const float invMass = world.rigidbodies.GetInternalBodyState(RigidbodyHandle(col.owner.GetOwnerHandle())).invMass;
			ExplodeRigid(world, world.shapes, invMass, world.colliders.GetInternalColliderWorldPose(collider), col, explosion);
			return;
		}
		case OwnerType::Softbody:
		{
			const SoftbodyHandle handle(col.owner.GetOwnerHandle());
			if (world.softbodies.IsSoftbodySleeping(handle))
				world.MarkToWake(handle);

			Softbody& body = world.softbodies.GetInternalSoftbody(handle);
			world.shapes.VisitDynamic(col.shape, [&](const auto& shape) { ExplodeShape(shape, explosion, body); });
			return;
		}
		default:
			return;
		}
	}

	void PhysicsWorld::Explode(const Explosion& explosion)
	{
		QT_PROFILE_SCOPE("Explode");

		QT_ASSERT(Validation::IsFinite(explosion.position) && Validation::IsNonNegative(explosion.radius) &&
			Validation::IsNonNegative(explosion.falloff) && Validation::IsFinite(explosion.impulsePerArea),
			"The explosion needs a finite position and impulse, and a radius and falloff >= 0");

		const float reach = explosion.radius + explosion.falloff;
		const Math::Vector3 extent(reach, reach, reach);

		// Collected first: waking bodies can move their proxies between the broad phase trees.
		std::vector<ColliderHandle> hits;
		broadPhase.Query(Math::Bounds::FromMinMax(explosion.position - extent, explosion.position + extent),
			[&](ColliderHandle collider) { hits.push_back(collider); return true; });

		for (const ColliderHandle handle : hits)
			if (explosion.layerMask.CheckLayer(colliders.GetInternalCollider(handle).GetLayer()))
				ApplyExplosion(*this, handle, explosion);
	}
}