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
		}
	}
}
