#include "qtpch.h"
#include "FluidForce.h"

#include <Quanta/Forces/FluidFlow.h>
#include <Quanta/PhysicsWorld.h>
#include <Quanta/Rigidbodies/RigidbodyRef.h>

#include <algorithm>

namespace Quanta
{
	namespace
	{
		using Math::Vector3;
		using Math::Pose;

		// The direction a point moves through the fluid, and its dynamic pressure (1/2 rho s^2). False when it moves with the fluid.
		bool Sample(const FluidFlow& flow, const Vector3& velocity, Vector3& direction, float& pressure)
		{
			const Vector3 relative = velocity - flow.velocity;
			const float speed = relative.Length();
			if (speed < 1e-6f)
				return false;

			direction = relative * (1.0f / speed);
			const float clamped = std::min(speed, flow.maxSpeed);
			pressure = 0.5f * flow.density * clamped * clamped;
			return true;
		}

		// Drag on a round cross-section of 'area' (spheres, capsule ends, particles).
		Vector3 RoundForce(const FluidFlow& flow, const Vector3& velocity, float area)
		{
			Vector3 direction;
			float pressure;
			if (!Sample(flow, velocity, direction, pressure))
				return Vector3::Zero();

			return (-pressure * flow.drag * area) * direction;
		}

		// Drag and lift on a flat panel of 'area' with unit 'normal'. A one-sided panel feels the flow only on the side 'normal' faces.
		Vector3 PanelForce(const FluidFlow& flow, const Vector3& velocity, Vector3 normal, float area, bool twoSided)
		{
			Vector3 direction;
			float pressure;
			if (!Sample(flow, velocity, direction, pressure))
				return Vector3::Zero();

			float cosine = Vector3::Dot(normal, direction);
			if (cosine < 0.0f)
			{
				if (!twoSided)
					return Vector3::Zero();

				cosine = -cosine;
				normal = -normal;
			}

			// Drag by the projected area along the flow, lift across it (largest at 45 degrees).
			return (-pressure * area * cosine) * (flow.drag * direction + flow.lift * (normal - cosine * direction));
		}

		// The side of a cylinder along unit 'axis': a panel of 2 * radius * length facing the flow across the axis.
		Vector3 CylinderForce(const FluidFlow& flow, const Vector3& velocity, const Vector3& axis, float length, float radius)
		{
			const Vector3 relative = velocity - flow.velocity;
			const Vector3 across = relative - Vector3::Dot(relative, axis) * axis;
			const float acrossLength = across.Length();
			if (acrossLength < 1e-6f)
				return Vector3::Zero();

			return PanelForce(flow, velocity, across * (1.0f / acrossLength), 2.0f * radius * length, false);
		}

		// 'force' shortened to at most 'maxLength'.
		Vector3 Cap(const Vector3& force, float maxLength)
		{
			const float length = force.Length();
			return length > maxLength ? force * (maxLength / length) : force;
		}

		// ---- Rigid shapes ----

		// Sums forces and torques about the body's centre of mass, and where they push.
		struct RigidPush
		{
			Vector3 center;
			RigidbodyVelocity velocity;
			std::vector<Vector3>& points;
			Vector3 force = Vector3::Zero();
			Vector3 torque = Vector3::Zero();

			Vector3 VelocityAt(const Vector3& point) const
			{
				return velocity.linearVel + Vector3::Cross(velocity.angularVel, point - center);
			}

			void Add(const Vector3& f, const Vector3& point)
			{
				if (f.LengthSqr() == 0.0f)
					return;

				force += f;
				torque += Vector3::Cross(point - center, f);
				points.push_back(point);
			}

			// The largest share of the push (at most 1) that reverses no pushed point's motion through the fluid within 'dt'.
			float StableShare(const RigidbodyState& state, const FluidFlow& flow, float dt) const
			{
				const Vector3 deltaLinear = (dt * state.invMass) * force;
				const Vector3 deltaAngular = dt * state.rotation.Rotate(state.rotation.Conjugate().Rotate(torque) * state.invInertia);

				float share = 1.0f;
				for (const Vector3& point : points)
				{
					const Vector3 relative = VelocityAt(point) - flow.velocity;
					const float change = Vector3::Dot(deltaLinear + Vector3::Cross(deltaAngular, point - center), relative);
					if (change < 0.0f)
						share = std::min(share, relative.LengthSqr() / -change);
				}
				return share;
			}
		};

		void AddShapeForce(const Sphere& sphere, const Pose& pose, const FluidFlow& flow, RigidPush& push)
		{
			const float area = Math::kPi * sphere.radius * sphere.radius;
			push.Add(RoundForce(flow, push.VelocityAt(pose.position), area), pose.position);
		}

		void AddShapeForce(const Capsule& capsule, const Pose& pose, const FluidFlow& flow, RigidPush& push)
		{
			const Vector3 velocity = push.VelocityAt(pose.position);
			const Vector3 axis = pose.rotation.Rotate(Vector3(0.0f, 1.0f, 0.0f));
			const float endArea = Math::kPi * capsule.radius * capsule.radius;

			push.Add(RoundForce(flow, velocity, endArea) + CylinderForce(flow, velocity, axis, 2.0f * capsule.halfHeight, capsule.radius), pose.position);
		}

		void AddShapeForce(const Box& box, const Pose& pose, const FluidFlow& flow, RigidPush& push)
		{
			const Vector3& h = box.halfExtents;
			const Vector3 axes[3] = { Vector3(1.0f, 0.0f, 0.0f), Vector3(0.0f, 1.0f, 0.0f), Vector3(0.0f, 0.0f, 1.0f) };
			const float halves[3] = { h.x, h.y, h.z };
			const float areas[3] = { 4.0f * h.y * h.z, 4.0f * h.x * h.z, 4.0f * h.x * h.y };

			for (int a = 0; a < 3; a++)
			{
				const Vector3 axis = pose.rotation.Rotate(axes[a]);
				for (const float side : { 1.0f, -1.0f })
				{
					const Vector3 normal = side * axis;
					const Vector3 center = pose.position + halves[a] * normal;
					push.Add(PanelForce(flow, push.VelocityAt(center), normal, areas[a], false), center);
				}
			}
		}

		void AddShapeForce(const ConvexHull& hull, const Pose& pose, const FluidFlow& flow, RigidPush& push)
		{
			for (size_t f = 0; f < hull.faceEdges.size(); f++)
			{
				// Fan from the face's first corner: its area and centroid.
				const uint16_t first = hull.faceEdges[f];
				const Vector3& a = hull.vertices[hull.edges[first].origin];

				float area = 0.0f;
				Vector3 centroid = Vector3::Zero();
				for (uint16_t e = hull.edges[first].next; hull.edges[e].next != first; e = hull.edges[e].next)
				{
					const Vector3& b = hull.vertices[hull.edges[e].origin];
					const Vector3& c = hull.vertices[hull.edges[hull.edges[e].next].origin];
					const float triangleArea = 0.5f * Vector3::Cross(b - a, c - a).Length();

					area += triangleArea;
					centroid += (triangleArea / 3.0f) * (a + b + c);
				}

				if (area <= 0.0f)
					continue;

				const Vector3 center = pose.LocalToWorld(centroid * (1.0f / area));
				const Vector3 normal = pose.rotation.Rotate(hull.planes[f].normal);
				push.Add(PanelForce(flow, push.VelocityAt(center), normal, area, false), center);
			}
		}

		// ---- Soft shapes ----

		void AddShapeForce(const SoftbodyParticlesShape& shape, const FluidFlow& flow, const Softbody& body, std::vector<Vector3>& forces)
		{
			const float area = Math::kPi * shape.GetRadius() * shape.GetRadius();
			for (uint32_t i = 0; i < shape.PointCount(); i++)
			{
				const uint32_t p = shape.PointParticle(i);
				forces[p] += RoundForce(flow, body.vel[p], area);
			}
		}

		void AddShapeForce(const SoftbodySegmentsShape& shape, const FluidFlow& flow, const Softbody& body, std::vector<Vector3>& forces)
		{
			for (uint32_t s = 0; s < shape.SegmentCount(); s++)
			{
				uint32_t v0, v1;
				shape.SegmentEnds(s, v0, v1);
				const uint32_t p0 = shape.PointParticle(v0);
				const uint32_t p1 = shape.PointParticle(v1);

				const Vector3 axis = body.particles[p1].pos - body.particles[p0].pos;
				const float length = axis.Length();
				if (length <= 0.0f)
					continue;

				const Vector3 velocity = 0.5f * (body.vel[p0] + body.vel[p1]);
				const Vector3 half = 0.5f * CylinderForce(flow, velocity, axis * (1.0f / length), length, shape.GetRadius());
				forces[p0] += half;
				forces[p1] += half;
			}
		}

		void AddShapeForce(const SoftbodyTrianglesShape& shape, const FluidFlow& flow, const Softbody& body, std::vector<Vector3>& forces)
		{
			const bool twoSided = shape.IsDoubleSided();
			for (uint32_t t = 0; t < shape.TriangleCount(); t++)
			{
				uint32_t v0, v1, v2;
				shape.TriangleCorners(t, v0, v1, v2);
				const uint32_t p0 = shape.PointParticle(v0);
				const uint32_t p1 = shape.PointParticle(v1);
				const uint32_t p2 = shape.PointParticle(v2);

				const Vector3& a = body.particles[p0].pos;
				const Vector3 areaVector = 0.5f * Vector3::Cross(body.particles[p1].pos - a, body.particles[p2].pos - a);
				const float area = areaVector.Length();
				if (area <= 0.0f)
					continue;

				const Vector3 velocity = (1.0f / 3.0f) * (body.vel[p0] + body.vel[p1] + body.vel[p2]);
				const Vector3 third = (1.0f / 3.0f) * PanelForce(flow, velocity, areaVector * (1.0f / area), area, twoSided);
				forces[p0] += third;
				forces[p1] += third;
				forces[p2] += third;
			}
		}
	}

	void ApplyFluidForce(PhysicsWorld& world, ColliderHandle collider, const FluidFlow& flow, bool wake)
	{
		const Collider& col = world.colliders.GetInternalCollider(collider);
		if (col.GetIsTrigger())
			return;

		switch (col.owner.GetOwnerType())
		{
		case OwnerType::Rigidbody:
		{
			const RigidbodyHandle handle(col.owner.GetOwnerHandle());
			const RigidbodyState& state = world.rigidbodies.GetInternalBodyState(handle);
			if (state.invMass == 0.0f || (!wake && world.rigidbodies.IsRigidbodySleeping(handle)))
				return;

			if (ShapeCollection::GetCategory(col.shape.GetShapeType()) != ShapeCategory::Convex)
				return;

			static thread_local std::vector<Vector3> points;
			points.clear();

			RigidPush push{ state.position, world.rigidbodies.GetInternalVelocity(handle), points };
			const Pose& pose = world.colliders.GetInternalColliderWorldPose(collider);
			world.shapes.VisitConvex(col.shape, [&](const auto& shape) { AddShapeForce(shape, pose, flow, push); });

			// Scaled as a whole, so neither the force nor the torque overshoots within the step.
			const float share = push.StableShare(state, flow, world.lastTimeStep);

			const RigidbodyRef body(handle, &world);
			body.ApplyForce(share * push.force, wake);
			body.ApplyTorque(share * push.torque, wake);
			return;
		}
		case OwnerType::Softbody:
		{
			const SoftbodyHandle handle(col.owner.GetOwnerHandle());
			if (world.softbodies.IsSoftbodySleeping(handle))
			{
				if (!wake)
					return;
				world.MarkToWake(handle);
			}

			Softbody& body = world.softbodies.GetInternalSoftbody(handle);

			// Summed per particle first: a particle shares many triangles, and the cap is on its total.
			static thread_local std::vector<Vector3> forces;
			forces.assign(body.particles.size(), Vector3::Zero());
			world.shapes.VisitDynamic(col.shape, [&](const auto& shape) { AddShapeForce(shape, flow, body, forces); });

			// No more than the step needs to bring each particle to the flow's velocity.
			for (uint32_t p = 0; p < (uint32_t)forces.size(); p++)
			{
				const float invMass = body.particles[p].invMass;
				if (invMass == 0.0f || forces[p].LengthSqr() == 0.0f)
					continue;

				const float maxForce = (body.vel[p] - flow.velocity).Length() / (invMass * world.lastTimeStep);
				body.AddParticleForce(p, Cap(forces[p], maxForce));
			}
			return;
		}
		default:
			return;
		}
	}
}