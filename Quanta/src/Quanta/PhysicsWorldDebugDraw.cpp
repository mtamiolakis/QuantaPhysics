#include <qtpch.h>

#include "PhysicsWorld.h"

#include <Quanta/DebugDraw/DebugRenderer.h>
#include <Quanta/DebugDraw/DebugDrawSettings.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace Quanta
{
	namespace
	{
		using Math::Vector3;

		constexpr uint32_t kNoParticle = UINT32_MAX;

		// Unit sphere triangles. With an even ring count none crosses the equator, so capsules reuse the two halves.
		struct SphereMesh
		{
			std::vector<Vector3> corners;
			std::vector<Vector3> equator;

			SphereMesh(int rings, int slices)
			{
				auto point = [&](int ring, int slice)
					{
						const float theta = Math::kPi * ((float)ring / (float)rings - 0.5f);
						const float phi = 2.0f * Math::kPi * (float)slice / (float)slices;
						return Vector3(std::cos(theta) * std::cos(phi), std::sin(theta), std::cos(theta) * std::sin(phi));
					};

				for (int ring = 0; ring < rings; ring++)
				{
					for (int slice = 0; slice < slices; slice++)
					{
						const Vector3 p00 = point(ring, slice), p01 = point(ring, slice + 1);
						const Vector3 p10 = point(ring + 1, slice), p11 = point(ring + 1, slice + 1);

						if (ring < rings - 1)
							corners.insert(corners.end(), { p00, p10, p11 });
						if (ring > 0)
							corners.insert(corners.end(), { p00, p11, p01 });
					}
				}

				for (int slice = 0; slice <= slices; slice++)
					equator.push_back(point(rings / 2, slice));
			}
		};

		const SphereMesh& BodySphere()
		{
			static const SphereMesh mesh(8, 12);
			return mesh;
		}

		const SphereMesh& ParticleSphere()
		{
			static const SphereMesh mesh(4, 6);
			return mesh;
		}

		void DrawSphere(DebugRenderer& r, const SphereMesh& mesh, const Vector3& center, float radius, Color color)
		{
			const std::vector<Vector3>& c = mesh.corners;
			for (size_t i = 0; i < c.size(); i += 3)
				r.DrawTriangle(center + radius * c[i], center + radius * c[i + 1], center + radius * c[i + 2], color);
		}

		void DrawSphere(DebugRenderer& r, const SphereMesh& mesh, const Math::Pose& pose, float radius, Color color)
		{
			const std::vector<Vector3>& c = mesh.corners;
			for (size_t i = 0; i < c.size(); i += 3)
				r.DrawTriangle(pose.LocalToWorld(radius * c[i]), pose.LocalToWorld(radius * c[i + 1]), pose.LocalToWorld(radius * c[i + 2]), color);
		}

		// Along n from a to b, with the mesh's x and z axes on u and v (u x n = v).
		void DrawCapsule(DebugRenderer& r, const SphereMesh& mesh, const Vector3& a, const Vector3& b, float radius,
			const Vector3& u, const Vector3& n, const Vector3& v, Color color)
		{
			auto map = [&](const Vector3& p) { return radius * (p.x * u + p.y * n + p.z * v); };

			const std::vector<Vector3>& c = mesh.corners;
			for (size_t i = 0; i < c.size(); i += 3)
			{
				const Vector3& end = c[i].y + c[i + 1].y + c[i + 2].y < 0.0f ? a : b;
				r.DrawTriangle(end + map(c[i]), end + map(c[i + 1]), end + map(c[i + 2]), color);
			}

			const std::vector<Vector3>& e = mesh.equator;
			for (size_t i = 0; i + 1 < e.size(); i++)
			{
				const Vector3 p0 = map(e[i]), p1 = map(e[i + 1]);
				r.DrawTriangle(a + p0, b + p0, b + p1, color);
				r.DrawTriangle(a + p0, b + p1, a + p1, color);
			}
		}

		void DrawCapsule(DebugRenderer& r, const SphereMesh& mesh, const Vector3& a, const Vector3& b, float radius, Color color)
		{
			const Vector3 d = b - a;
			const float length = d.Length();
			if (length < 1e-6f)
			{
				DrawSphere(r, mesh, a, radius, color);
				return;
			}

			const Vector3 n = d / length;
			const Vector3 u = Vector3::Cross(n, std::abs(n.x) < 0.9f ? Vector3(1.0f, 0.0f, 0.0f) : Vector3(0.0f, 1.0f, 0.0f)).Normalized();
			DrawCapsule(r, mesh, a, b, radius, u, n, Vector3::Cross(u, n), color);
		}

		void DrawBox(DebugRenderer& r, const Math::Pose& pose, const Vector3& h, Color color)
		{
			static constexpr int kFaces[6][4] = { { 0, 4, 6, 2 }, { 1, 3, 7, 5 }, { 0, 1, 5, 4 }, { 2, 6, 7, 3 }, { 0, 2, 3, 1 }, { 4, 5, 7, 6 } };

			Vector3 c[8];
			for (int i = 0; i < 8; i++)
				c[i] = pose.LocalToWorld(Vector3((i & 1) ? h.x : -h.x, (i & 2) ? h.y : -h.y, (i & 4) ? h.z : -h.z));

			for (const auto& f : kFaces)
			{
				r.DrawTriangle(c[f[0]], c[f[1]], c[f[2]], color);
				r.DrawTriangle(c[f[0]], c[f[2]], c[f[3]], color);
			}
		}

		void DrawBounds(DebugRenderer& r, const Math::Bounds& b, Color color)
		{
			Vector3 c[8];
			for (int i = 0; i < 8; i++)
				c[i] = Vector3((i & 1) ? b.max.x : b.min.x, (i & 2) ? b.max.y : b.min.y, (i & 4) ? b.max.z : b.min.z);

			for (int i = 0; i < 8; i++)
				for (int bit = 1; bit < 8; bit <<= 1)
					if ((i & bit) == 0)
						r.DrawLine(c[i], c[i | bit], color);
		}

		// Wound away from 'inside'.
		void DrawFace(DebugRenderer& r, const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& inside, Color color)
		{
			if (Vector3::Dot(Vector3::Cross(b - a, c - a), inside - a) > 0.0f)
				r.DrawTriangle(a, c, b, color);
			else
				r.DrawTriangle(a, b, c, color);
		}

		Color Average(Color a, Color b, Color c)
		{
			return Color((uint8_t)((a.r + b.r + c.r) / 3), (uint8_t)((a.g + b.g + c.g) / 3), (uint8_t)((a.b + b.b + c.b) / 3), (uint8_t)((a.a + b.a + c.a) / 3));
		}

		template <typename Mesh>
		void DrawTriangles(DebugRenderer& r, const Mesh& mesh, const Math::Pose& pose, Color color)
		{
			for (uint32_t t = 0; t < mesh.TriangleCount(); t++)
			{
				if (!mesh.HasTriangle(t))
					continue;

				Vector3 a, b, c;
				mesh.GetTriangle(t, a, b, c);
				r.DrawTriangle(pose.LocalToWorld(a), pose.LocalToWorld(b), pose.LocalToWorld(c), color);
			}
		}

		template <typename ColorOf>
		void DrawSoftCollider(const SoftbodyCollection& softbodies, const ShapeCollection& shapes, DebugRenderer& r, const Collider& col, ColorOf& colorOf)
		{
			const std::vector<Particle>& particles = softbodies.GetInternalSoftbody(col.owner.GetOwnerHandle()).particles;

			switch (col.shape.GetShapeType())
			{
			case ShapeType::SoftbodyParticles:
			{
				const SoftbodyParticlesShape& shape = shapes.Get<SoftbodyParticlesShape>(col.shape);
				for (uint32_t p = 0; p < shape.PointCount(); p++)
				{
					const uint32_t particle = shape.PointSoftbodyParticle(p);
					DrawSphere(r, ParticleSphere(), particles[particle].pos, shape.GetRadius(), colorOf(col, particle));
				}
				break;
			}
			case ShapeType::SoftbodySegments:
			{
				const SoftbodySegmentsShape& shape = shapes.Get<SoftbodySegmentsShape>(col.shape);
				for (uint32_t s = 0; s < shape.SegmentCount(); s++)
				{
					uint32_t v0, v1;
					shape.SegmentEnds(s, v0, v1);
					const uint32_t p0 = shape.PointSoftbodyParticle(v0), p1 = shape.PointSoftbodyParticle(v1);
					DrawCapsule(r, ParticleSphere(), particles[p0].pos, particles[p1].pos, shape.GetRadius(), Color::Lerp(colorOf(col, p0), colorOf(col, p1), 0.5f));
				}
				break;
			}
			case ShapeType::SoftbodyTriangles:
			{
				const SoftbodyTrianglesShape& shape = shapes.Get<SoftbodyTrianglesShape>(col.shape);
				for (uint32_t t = 0; t < shape.TriangleCount(); t++)
				{
					uint32_t v0, v1, v2;
					shape.TriangleCorners(t, v0, v1, v2);
					const uint32_t p0 = shape.PointSoftbodyParticle(v0), p1 = shape.PointSoftbodyParticle(v1), p2 = shape.PointSoftbodyParticle(v2);
					r.DrawTriangle(particles[p0].pos, particles[p1].pos, particles[p2].pos, Average(colorOf(col, p0), colorOf(col, p1), colorOf(col, p2)));
				}
				break;
			}
			default:
				break;
			}
		}

		// Draws every collider in colorOf(collider, particle). particle is kNoParticle for rigid shapes.
		template <typename ColorOf>
		void DrawColliders(const ColliderCollection& colliders, const ShapeCollection& shapes, const SoftbodyCollection& softbodies,
			DebugRenderer& r, ColorOf colorOf, bool softColliders = true)
		{
			for (size_t i = 0; i < colliders.colliders.size(); i++)
			{
				if (!colliders.ColliderExists(ColliderHandle((int)i)))
					continue;

				const Collider& col = colliders.colliders[i];
				const Math::Pose& pose = colliders.worldPose[i];

				switch (col.shape.GetShapeType())
				{
				case ShapeType::Sphere:
					DrawSphere(r, BodySphere(), pose, shapes.Get<Sphere>(col.shape).radius, colorOf(col, kNoParticle));
					break;
				case ShapeType::Box:
					DrawBox(r, pose, shapes.Get<Box>(col.shape).halfExtents, colorOf(col, kNoParticle));
					break;
				case ShapeType::Capsule:
				{
					const Capsule& capsule = shapes.Get<Capsule>(col.shape);
					const Vector3 u = pose.rotation.Rotate(Vector3(1.0f, 0.0f, 0.0f));
					const Vector3 n = pose.rotation.Rotate(Vector3(0.0f, 1.0f, 0.0f));
					const Vector3 v = pose.rotation.Rotate(Vector3(0.0f, 0.0f, 1.0f));
					DrawCapsule(r, BodySphere(), pose.position - capsule.halfHeight * n, pose.position + capsule.halfHeight * n, capsule.radius, u, n, v, colorOf(col, kNoParticle));
					break;
				}
				case ShapeType::ConvexHull:
				{
					const ConvexHull& hull = shapes.Get<ConvexHull>(col.shape);
					const Color color = colorOf(col, kNoParticle);
					for (int f = 0; f < hull.FaceCount(); f++)
					{
						const int first = hull.faceEdges[f];
						const Vector3 origin = pose.LocalToWorld(hull.EdgeStart(first));
						for (int e = hull.edges[first].next; hull.edges[e].next != first; e = hull.edges[e].next)
							r.DrawTriangle(origin, pose.LocalToWorld(hull.EdgeStart(e)), pose.LocalToWorld(hull.EdgeEnd(e)), color);
					}
					break;
				}
				case ShapeType::TriangleMesh:
					DrawTriangles(r, shapes.Get<TriangleMesh>(col.shape), pose, colorOf(col, kNoParticle));
					break;
				case ShapeType::HeightField:
					DrawTriangles(r, shapes.Get<HeightField>(col.shape), pose, colorOf(col, kNoParticle));
					break;
				default:
					if (softColliders)
						DrawSoftCollider(softbodies, shapes, r, col, colorOf);
					break;
				}
			}
		}

		// A tetrahedron's four faces, shrunk towards its center so neighbours leave gaps.
		void DrawShrunkTetrahedron(DebugRenderer& r, const Vector3& pa, const Vector3& pb, const Vector3& pc, const Vector3& pd, float shrink, const Color& color)
		{
			const Vector3 center = 0.25f * (pa + pb + pc + pd);
			const Vector3 a = center + shrink * (pa - center);
			const Vector3 b = center + shrink * (pb - center);
			const Vector3 c = center + shrink * (pc - center);
			const Vector3 d = center + shrink * (pd - center);

			DrawFace(r, a, b, c, center, color);
			DrawFace(r, a, b, d, center, color);
			DrawFace(r, a, c, d, center, color);
			DrawFace(r, b, c, d, center, color);
		}

		// Distance constraints as lines, tetrahedra (volume and elasticity) and bend triangle pairs shrunk so they leave gaps, segment bends as their middle particle's offset.
		void DrawSoftbodyConstraints(DebugRenderer& r, const Softbody& body, const DebugColors& colors)
		{
			constexpr float kShrink = 0.8f;
			const std::vector<Particle>& p = body.particles;

			for (size_t h = 0; h < body.distanceConstraintHandleToIndex.size(); h++)
			{
				const DistanceConstraint& c = body.distanceConstraints[body.distanceConstraintHandleToIndex[h]];
				r.DrawLine(p[c.a].pos, p[c.b].pos, colors.Category(body.distanceConstraintHandleToMaterialIndex[h]));
			}

			for (size_t h = 0; h < body.tetrahedronVolumeConstraintHandleToIndex.size(); h++)
			{
				const TetrahedronVolumeConstraint& c = body.tetrahedronVolumeConstraints[body.tetrahedronVolumeConstraintHandleToIndex[h]];
				DrawShrunkTetrahedron(r, p[c.a].pos, p[c.b].pos, p[c.c].pos, p[c.d].pos, kShrink, colors.Category(body.tetrahedronVolumeConstraintHandleToMaterialIndex[h]));
			}

			for (size_t h = 0; h < body.tetrahedronElasticityConstraintHandleToIndex.size(); h++)
			{
				const TetrahedronElasticityConstraint& c = body.tetrahedronElasticityConstraints[body.tetrahedronElasticityConstraintHandleToIndex[h]];
				DrawShrunkTetrahedron(r, p[c.a].pos, p[c.b].pos, p[c.c].pos, p[c.d].pos, kShrink, colors.Category(body.tetrahedronElasticityConstraintHandleToMaterialIndex[h]));
			}

			for (size_t h = 0; h < body.dihedralConstraintHandleToIndex.size(); h++)
			{
				const DihedralBendConstraint& c = body.dihedralConstraints[body.dihedralConstraintHandleToIndex[h]];
				const Color color = colors.Category(body.dihedralConstraintHandleToMaterialIndex[h]);

				const Vector3& a = p[c.a].pos;
				const Vector3& b = p[c.b].pos;
				const Vector3 hinge = 0.5f * (a + b);

				r.DrawTriangle(a, b, hinge + kShrink * (p[c.c].pos - hinge), color);
				r.DrawTriangle(b, a, hinge + kShrink * (p[c.d].pos - hinge), color);
			}

			// Segment bends as the middle particle's offset from the centroid: no line when straight, longer the more it bends.
			for (size_t h = 0; h < body.segmentBendConstraintHandleToIndex.size(); h++)
			{
				const SegmentBendConstraint& c = body.segmentBendConstraints[body.segmentBendConstraintHandleToIndex[h]];
				const Color color = colors.Category(body.segmentBendConstraintHandleToMaterialIndex[h]);

				const Vector3 centroid = (1.0f / 3.0f) * (p[c.a].pos + p[c.b].pos + p[c.c].pos);
				r.DrawLine(centroid, p[c.b].pos, color);
			}
		}
	
		// A joint frame in world space. The world end (no body) is already in world space.
		Math::Pose WorldFrame(const RigidbodyCollection& rigidbodies, const RigidbodyHandle body, const Math::Pose& frame)
		{
			if (!body.IsValid())
				return frame;

			const RigidbodyState& state = rigidbodies.GetInternalBodyState(body);
			return Math::Pose(state.position + state.rotation.Rotate(frame.position), state.rotation * frame.rotation);
		}

		Vector3 WorldAnchor(const RigidbodyCollection& rigidbodies, const RigidbodyHandle body, const Vector3& anchor)
		{
			if (!body.IsValid())
				return anchor;

			const RigidbodyState& state = rigidbodies.GetInternalBodyState(body);
			return state.position + state.rotation.Rotate(anchor);
		}

		void DrawCross(DebugRenderer& r, const Vector3& p, float size, Color color)
		{
			r.DrawLine(p - Vector3(size, 0.0f, 0.0f), p + Vector3(size, 0.0f, 0.0f), color);
			r.DrawLine(p - Vector3(0.0f, size, 0.0f), p + Vector3(0.0f, size, 0.0f), color);
			r.DrawLine(p - Vector3(0.0f, 0.0f, size), p + Vector3(0.0f, 0.0f, size), color);
		}

		// A short line across 'direction' at p.
		void DrawTick(DebugRenderer& r, const Vector3& p, const Vector3& direction, float size, Color color)
		{
			Vector3 side = Vector3::Cross(direction, Vector3(0.0f, 1.0f, 0.0f));
			if (side.LengthSqr() < 1e-6f)
				side = Vector3::Cross(direction, Vector3(1.0f, 0.0f, 0.0f));

			side = side.NormalizedSafe();
			r.DrawLine(p - size * side, p + size * side, color);
		}

		void DrawFrameAxes(DebugRenderer& r, const Math::Pose& frame, float length, Color color)
		{
			r.DrawLine(frame.position, frame.position + length * frame.rotation.Rotate(Vector3(1.0f, 0.0f, 0.0f)), color);
			r.DrawLine(frame.position, frame.position + length * frame.rotation.Rotate(Vector3(0.0f, 1.0f, 0.0f)), color);
			r.DrawLine(frame.position, frame.position + length * frame.rotation.Rotate(Vector3(0.0f, 0.0f, 1.0f)), color);
		}

		void DrawDistanceJoint(DebugRenderer& r, const Vector3& pA, const Vector3& pB, const DistanceJointSettings& settings, float size, const DebugColors& colors)
		{
			DrawCross(r, pA, 0.15f * size, colors.jointLink);
			DrawCross(r, pB, 0.15f * size, colors.jointLink);
			r.DrawLine(pA, pB, colors.jointLink);

			const Vector3 offset = pB - pA;
			const float length = offset.Length();
			if (length < 1e-6f)
				return;

			const Vector3 direction = (1.0f / length) * offset;

			if (settings.minDistance > 0.0f)
				DrawTick(r, pA + settings.minDistance * direction, direction, 0.3f * size, colors.jointLimit);
			if (settings.maxDistance > settings.minDistance && settings.maxDistance < 1e6f)
				DrawTick(r, pA + settings.maxDistance * direction, direction, 0.3f * size, colors.jointLimit);
		}

		void DrawFrameJoint(DebugRenderer& r, const Math::Pose& frameA, const Math::Pose& frameB, float size, const DebugColors& colors)
		{
			DrawCross(r, frameA.position, 0.15f * size, colors.jointLink);
			DrawCross(r, frameB.position, 0.15f * size, colors.jointLink);
			r.DrawLine(frameA.position, frameB.position, colors.jointLink);
		}

		// The point at 'angle' about 'axis' from 'zero' (a unit vector perpendicular to the axis), at 'radius' from 'center'.
		Vector3 ArcPoint(const Vector3& center, const Vector3& axis, const Vector3& zero, float radius, float angle)
		{
			return center + radius * (std::cos(angle) * zero + std::sin(angle) * Vector3::Cross(axis, zero));
		}

		void DrawArc(DebugRenderer& r, const Vector3& center, const Vector3& axis, const Vector3& zero, float radius, float from, float to, Color color)
		{
			const int segments = std::max(2, (int)std::ceil(std::abs(to - from) / (Math::kPi / 16.0f)));

			Vector3 previous = ArcPoint(center, axis, zero, radius, from);
			for (int i = 1; i <= segments; i++)
			{
				const Vector3 point = ArcPoint(center, axis, zero, radius, from + (to - from) * (float)i / (float)segments);
				r.DrawLine(previous, point, color);
				previous = point;
			}
		}

		// The hinge axis, the limit arc from A's y (angle 0), B's current angle and the position motor's target, all about A's x.
		void DrawHingeJoint(DebugRenderer& r, const HingeJoint& joint, const Math::Pose& frameA, const Math::Pose& frameB, float size, const DebugColors& colors)
		{
			DrawFrameJoint(r, frameA, frameB, size, colors);

			const Vector3& center = frameA.position;
			const Vector3 axis = frameA.rotation.Rotate(Vector3(1.0f, 0.0f, 0.0f));
			const Vector3 zero = frameA.rotation.Rotate(Vector3(0.0f, 1.0f, 0.0f));

			r.DrawLine(center - size * axis, center + size * axis, colors.jointAxis);

			if (joint.minLimit.enabled || joint.maxLimit.enabled)
			{
				// A disabled side is open: the arc runs to half a turn.
				const float from = joint.minLimit.enabled ? joint.minLimit.limit : -Math::kPi;
				const float to = joint.maxLimit.enabled ? joint.maxLimit.limit : Math::kPi;
				DrawArc(r, center, axis, zero, size, from, to, colors.jointLimit);

				if (joint.minLimit.enabled)
					r.DrawLine(center, ArcPoint(center, axis, zero, size, from), colors.jointLimit);
				if (joint.maxLimit.enabled)
					r.DrawLine(center, ArcPoint(center, axis, zero, size, to), colors.jointLimit);
			}

			Vector3 measuredAxis;
			const float angle = HingeJoint::HingeAngle(frameA.rotation, frameB.rotation, measuredAxis);
			r.DrawLine(center, ArcPoint(center, axis, zero, 1.1f * size, angle), colors.jointCurrent);

			if (joint.motor.mode == JointMotor::Mode::Position)
				r.DrawLine(center, ArcPoint(center, axis, zero, 1.2f * size, joint.motor.target), colors.jointMotor);
		}

		// The slide axis through A's anchor, ticks at the limits, B's anchor's current position along it and the position motor's target.
		void DrawSliderJoint(DebugRenderer& r, const SliderJoint& joint, const Math::Pose& frameA, const Math::Pose& frameB, float size, const DebugColors& colors)
		{
			DrawFrameJoint(r, frameA, frameB, size, colors);

			const Vector3& pA = frameA.position;
			const Vector3 axis = frameA.rotation.Rotate(Vector3(1.0f, 0.0f, 0.0f));
			const float tick = 0.3f * size;

			r.DrawLine(pA - size * axis, pA + size * axis, colors.jointAxis);

			if (joint.minLimit.enabled && joint.maxLimit.enabled)
				r.DrawLine(pA + joint.minLimit.limit * axis, pA + joint.maxLimit.limit * axis, colors.jointLimit);
			if (joint.minLimit.enabled)
				DrawTick(r, pA + joint.minLimit.limit * axis, axis, tick, colors.jointLimit);
			if (joint.maxLimit.enabled)
				DrawTick(r, pA + joint.maxLimit.limit * axis, axis, tick, colors.jointLimit);

			const float along = Vector3::Dot(frameB.position - pA, axis);
			DrawTick(r, pA + along * axis, axis, tick, colors.jointCurrent);

			if (joint.motor.mode == JointMotor::Mode::Position)
				DrawTick(r, pA + joint.motor.target * axis, axis, 1.5f * tick, colors.jointMotor);
		}

		// The rotation of a rotation vector (axis * angle).
		Math::Quaternion FromRotationVector(const Vector3& v)
		{
			const float angle = v.Length();
			if (angle < 1e-6f)
				return Math::Quaternion::Identity();

			const float s = std::sin(0.5f * angle) / angle;
			return Math::Quaternion(v.x * s, v.y * s, v.z * s, std::cos(0.5f * angle));
		}

		// The twist axis, the swing limit outline (the solver's per-quadrant ellipse or rectangle), B's current x axis,
		// the twist limit arc from A's y and B's current twist, all in A's frame.
		void DrawBallJoint(DebugRenderer& r, const BallJoint& joint, const Math::Pose& frameA, const Math::Pose& frameB, float size, const DebugColors& colors)
		{
			DrawFrameJoint(r, frameA, frameB, size, colors);

			const Vector3& center = frameA.position;
			const Vector3 axis = frameA.rotation.Rotate(Vector3(1.0f, 0.0f, 0.0f));
			const Vector3 zero = frameA.rotation.Rotate(Vector3(0.0f, 1.0f, 0.0f));

			r.DrawLine(center - size * axis, center + size * axis, colors.jointAxis);

			// A disabled side doesn't limit: half a turn, as in the solver.
			auto bound = [](const JointLimit& limit, float unlimited) { return limit.enabled ? limit.limit : unlimited; };

			// ---- Swing: the outline of the allowed directions of B's x ----
			if (joint.swingYMin.enabled || joint.swingYMax.enabled || joint.swingZMin.enabled || joint.swingZMax.enabled)
			{
				constexpr int kSamples = 48;

				// A swing (y, z), as axis * angle in A's frame, to where it turns the x axis.
				auto swungPoint = [&](float y, float z)
					{
						return center + size * frameA.rotation.Rotate(FromRotationVector(Vector3(0.0f, y, z)).Rotate(Vector3(1.0f, 0.0f, 0.0f)));
					};

				const float minY = bound(joint.swingYMin, -Math::kPi), maxY = bound(joint.swingYMax, Math::kPi);
				const float minZ = bound(joint.swingZMin, -Math::kPi), maxZ = bound(joint.swingZMax, Math::kPi);

				Vector3 outline[kSamples];
				for (int i = 0; i < kSamples; i++)
				{
					const float t = 2.0f * Math::kPi * (float)i / (float)kSamples;
					const float c = std::cos(t), s = std::sin(t);

					float y, z;
					if (joint.swingShape == BallJointDescription::SwingShape::Pyramid)
					{
						// The rectangle's edge along the ray from its centre (the zero swing) at angle t.
						const float reachY = c >= 0.0f ? maxY : minY;
						const float reachZ = s >= 0.0f ? maxZ : minZ;
						const float scaleY = std::abs(c) > 1e-6f ? reachY / c : FLT_MAX;
						const float scaleZ = std::abs(s) > 1e-6f ? reachZ / s : FLT_MAX;
						const float scale = std::min(std::abs(scaleY), std::abs(scaleZ));
						y = scale * c;
						z = scale * s;
					}
					else
					{
						// The ellipse through this quadrant's bounds.
						y = c * std::abs(c >= 0.0f ? maxY : minY);
						z = s * std::abs(s >= 0.0f ? maxZ : minZ);
					}

					outline[i] = swungPoint(y, z);
				}

				for (int i = 0; i < kSamples; i++)
				{
					r.DrawLine(outline[i], outline[(i + 1) % kSamples], colors.jointLimit);

					// A few spokes from the anchor show the cone.
					if (i % (kSamples / 4) == 0)
						r.DrawLine(center, outline[i], colors.jointLimit);
				}
			}

			Vector3 swing;
			const float twistAngle = BallJoint::Decompose(frameA.rotation, frameB.rotation, swing);
			r.DrawLine(center, center + 1.1f * size * frameB.rotation.Rotate(Vector3(1.0f, 0.0f, 0.0f)), colors.jointCurrent);

			// ---- Twist: about A's x, from A's y ----
			const float twistRadius = 0.5f * size;
			if (joint.twistMin.enabled || joint.twistMax.enabled)
			{
				const float from = bound(joint.twistMin, -Math::kPi);
				const float to = bound(joint.twistMax, Math::kPi);
				DrawArc(r, center, axis, zero, twistRadius, from, to, colors.jointLimit);

				if (joint.twistMin.enabled)
					r.DrawLine(center, ArcPoint(center, axis, zero, twistRadius, from), colors.jointLimit);
				if (joint.twistMax.enabled)
					r.DrawLine(center, ArcPoint(center, axis, zero, twistRadius, to), colors.jointLimit);
			}

			r.DrawLine(center, ArcPoint(center, axis, zero, 1.1f * twistRadius, twistAngle), colors.jointCurrent);
		}

		void DrawJoints(DebugRenderer& r, const JointCollection& joints, const RigidbodyCollection& rigidbodies, const SoftbodyCollection& softbodies, const DebugDrawSettings& settings)
		{
			const DebugColors& colors = settings.colors;
			const float size = settings.jointSize;

			auto particle = [&](const SoftbodyHandle body, const int index) -> const Vector3& { return softbodies.GetInternalSoftbody(body).particles[index].pos; };

			// Every set: the active one and the sleeping islands.
			for (const JointSet& set : joints.jointSets)
			{
				for (const DistanceJoint_RigidRigid& j : set.GetTypeSet<DistanceJoint_RigidRigid>().joints)
					DrawDistanceJoint(r, WorldAnchor(rigidbodies, j.bodyA, j.localAnchorA), WorldAnchor(rigidbodies, j.bodyB, j.localAnchorB), j.settings, size, colors);

				for (const DistanceJoint_ParticleRigid& j : set.GetTypeSet<DistanceJoint_ParticleRigid>().joints)
					DrawDistanceJoint(r, particle(j.softbody, j.particle), WorldAnchor(rigidbodies, j.body, j.localAnchor), j.settings, size, colors);

				for (const DistanceJoint_ParticleParticle& j : set.GetTypeSet<DistanceJoint_ParticleParticle>().joints)
					DrawDistanceJoint(r, particle(j.softbodyA, j.particleA), particle(j.softbodyB, j.particleB), j.settings, size, colors);

				for (const FixedJoint& j : set.GetTypeSet<FixedJoint>().joints)
				{
					const Math::Pose frameA = WorldFrame(rigidbodies, j.bodyA, j.localAnchorA);
					const Math::Pose frameB = WorldFrame(rigidbodies, j.bodyB, j.localAnchorB);
					DrawFrameJoint(r, frameA, frameB, size, colors);
					DrawFrameAxes(r, frameA, 0.5f * size, colors.jointAxis);
					DrawFrameAxes(r, frameB, 0.5f * size, colors.jointCurrent);
				}

				for (const BallJoint& j : set.GetTypeSet<BallJoint>().joints)
					DrawBallJoint(r, j,WorldFrame(rigidbodies, j.bodyA, j.localAnchorA), WorldFrame(rigidbodies, j.bodyB, j.localAnchorB), size, colors);

				for (const HingeJoint& j : set.GetTypeSet<HingeJoint>().joints)
					DrawHingeJoint(r, j, WorldFrame(rigidbodies, j.bodyA, j.localAnchorA), WorldFrame(rigidbodies, j.bodyB, j.localAnchorB), size, colors);

				for (const SliderJoint& j : set.GetTypeSet<SliderJoint>().joints)
					DrawSliderJoint(r, j, WorldFrame(rigidbodies, j.bodyA, j.localAnchorA), WorldFrame(rigidbodies, j.bodyB, j.localAnchorB), size, colors);
			}
		}
	}

	void PhysicsWorld::DebugDraw(DebugRenderer& renderer, const DebugDrawSettings& settings) const
	{
		const DebugColors& colors = settings.colors;

		switch (settings.view)
		{
		case DebugView::Colliders:
			DrawColliders(colliders, shapes, softbodies, renderer, [&](const Collider& col, uint32_t)
				{
					if (col.IsTrigger())
						return colors.trigger;

					switch (col.owner.GetOwnerType())
					{
					case OwnerType::Rigidbody:
					{
						RigidbodyHandle body = col.owner.GetOwnerHandle();
						return rigidbodies.GetInternalBodyState(body).invMass == 0 ? colors.kinematicBody : colors.dynamicBody;
					}
					case OwnerType::Softbody:
						return colors.softbody;
					default:
						return colors.staticBody;
					}
				});
			break;
		case DebugView::Activity:
			DrawColliders(colliders, shapes, softbodies, renderer, [&](const Collider& col, uint32_t)
				{ 
					const int body = col.owner.GetOwnerHandle();

					switch (col.owner.GetOwnerType())
					{
					case OwnerType::Rigidbody:
					{
						if (rigidbodies.IsRigidbodySleeping(body))
							return colors.sleeping;

						return rigidbodies.IsRigidbodySleepCandidate(body) ? colors.sleepCandidate : colors.awake;
					}
					case OwnerType::Softbody:
					{
						if (softbodies.IsSoftbodySleeping(body))
							return colors.sleeping;

						return softbodies.IsSoftbodySleepCandidate(body) ? colors.sleepCandidate : colors.awake;
					}
					default:
						return colors.staticBody;
					}
				});
			break;
		case DebugView::Velocity:
			DrawColliders(colliders, shapes, softbodies, renderer, [&](const Collider& col, uint32_t particle)
				{
					const int body = col.owner.GetOwnerHandle();
					float speed = 0.0f;

					switch (col.owner.GetOwnerType())
					{
					case OwnerType::Rigidbody:
						speed = rigidbodies.GetInternalVelocity(body).linearVel.Length();
						break;
					case OwnerType::Softbody:
						if (particle != kNoParticle)
							speed = softbodies.GetInternalSoftbody(body).vel[particle].Length();
						break;
					default:
						return settings.colors.staticBody;
					}

					return settings.colors.Heat(speed / std::max(settings.maxSpeed, 1e-6f));
				});
			break;
		case DebugView::Mass:
			DrawColliders(colliders, shapes, softbodies, renderer, [&](const Collider& col, uint32_t particle) {

					const int body = col.owner.GetOwnerHandle();
					float invMass = 0.0f;

					switch (col.owner.GetOwnerType())
					{
					case OwnerType::Rigidbody:
						invMass = rigidbodies.GetInternalBodyState(body).invMass;
						break;
					case OwnerType::Softbody:
						if (particle != kNoParticle)
							invMass = softbodies.GetInternalSoftbody(body).particles[particle].invMass;
						break;
					default:
						break;
					}

					if (invMass == 0.0f)
						return settings.colors.staticBody;

					return settings.colors.Heat(1.0f / (invMass * std::max(settings.maxMass, 1e-6f)));
				});
			break;
		case DebugView::Bounds:
			DrawColliders(colliders, shapes, softbodies, renderer, [&](const Collider& col, uint32_t)
				{
					if (col.IsTrigger())
						return colors.trigger;

					switch (col.owner.GetOwnerType())
					{
					case OwnerType::Rigidbody:
					{
						RigidbodyHandle body = col.owner.GetOwnerHandle();
						return rigidbodies.GetInternalBodyState(body).invMass == 0 ? colors.kinematicBody : colors.dynamicBody;
					}
					case OwnerType::Softbody:
						return colors.softbody;
					default:
						return colors.staticBody;
					}
				});
			broadPhase.ForEachProxyBounds([&](const Math::Bounds& bounds, bool) 
				{ 
					DrawBounds(renderer, bounds, colors.bounds);
				});
			break;
		case DebugView::Material:
			DrawColliders(colliders, shapes, softbodies, renderer, [&](const Collider& col, uint32_t)
				{ 
					return colors.Category((uint32_t)(int)col.surfaceMaterial);
				});
			break;
		case DebugView::SoftbodyMaterial:
			DrawColliders(colliders, shapes, softbodies, renderer, [&](const Collider&, uint32_t)
				{ 
					return colors.neutral;
				}, false);

			for (const SoftbodySet& set : softbodies.bodySets)
				for (const Softbody& body : set.bodies)
					DrawSoftbodyConstraints(renderer, body, colors);
			break;
		case DebugView::Layer:
			DrawColliders(colliders, shapes, softbodies, renderer, [&](const Collider& col, uint32_t)
				{ 
					return colors.Category(col.GetLayer());
				});
			break;
		case DebugView::Body:
			DrawColliders(colliders, shapes, softbodies, renderer, [&](const Collider& col, uint32_t)
				{ 
					const uint32_t body = (uint32_t)col.owner.GetOwnerHandle();

					switch (col.owner.GetOwnerType())
					{
					case OwnerType::Rigidbody:
						return colors.Category(2 * body);
					case OwnerType::Softbody:
						return colors.Category(2 * body + 1);
					default:
						return colors.staticBody;
					}
				});
			break;

		case DebugView::Joints:
			DrawColliders(colliders, shapes, softbodies, renderer, [&](const Collider&, uint32_t)
				{
					return colors.neutral;
				});
			DrawJoints(renderer, joints, rigidbodies, softbodies, settings);
			break;
		}
	}
}
