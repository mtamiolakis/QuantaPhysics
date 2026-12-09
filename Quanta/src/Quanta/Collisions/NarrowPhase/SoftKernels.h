#pragma once

#include <Quanta/Collisions/NarrowPhase/Collide.h>
#include <Quanta/Collisions/NarrowPhase/PairContext.h>
#include <Quanta/Collisions/NarrowPhase/ContactConstraintWriter.h>
#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/Softbodies/Softbody.h>

#include <algorithm>

// Softbody Contacts
namespace Quanta::SoftKernels
{
	// Skips nothing: between two bodies.
	struct NoSkip
	{
		template <typename... Args>
		bool operator()(Args&&...) const { return false; }
	};

	// The rotation taking +Y (a capsule's axis) to the unit direction d.
	inline Math::Quaternion RotationFromUp(const Math::Vector3& d)
	{
		// Half way between +Y and d: cross(+Y, d) = (d.z, 0, -d.x), w = 1 + dot(+Y, d).
		const float w = 1.0f + d.y;
		if (w < 1e-6f)
			return Math::Quaternion(1.0f, 0.0f, 0.0f, 0.0f);   // d points down: half a turn about x

		return Math::Quaternion(d.z, 0.0f, -d.x, w).Normalized();
	}

	// Grows 'bounds' to also cover 'other'.
	inline void Encapsulate(Math::Bounds& bounds, const Math::Bounds& other)
	{
		bounds.Encapsulate(other.min);
		bounds.Encapsulate(other.max);
	}

	// The most any point of a rigid collider can move during the step. 0 for static colliders.
	inline float RigidMotion(const PairContext& ctx, const Collider& rigid, const Math::Pose& pose)
	{
		if (rigid.owner.GetOwnerType() != OwnerType::Rigidbody)
			return 0.0f;

		const RigidbodyCollection& bodies = ctx.narrowCtx.rigidbodies;
		const RigidbodyMemoryLocation& location = bodies.GetMemoryLocation(rigid.owner.GetOwnerHandle());
		const RigidbodySet& set = bodies.bodySets[location.GetSetIndex()];
		const int index = location.GetIndex();

		const Math::Vector3& center = set.currState[index].position;
		const Math::Bounds bounds = ctx.narrowCtx.shapes.ComputeBounds(rigid.shape, pose);
		const Math::Vector3 farthest(
			std::max(std::abs(bounds.min.x - center.x), std::abs(bounds.max.x - center.x)),
			std::max(std::abs(bounds.min.y - center.y), std::abs(bounds.max.y - center.y)),
			std::max(std::abs(bounds.min.z - center.z), std::abs(bounds.max.z - center.z)));

		const float speed = set.vel[index].linearVel.Length() + set.vel[index].angularVel.Length() * farthest.Length();
		return ctx.dt * speed * (1.0f + DynamicShapeCore::kMotionSlack);
	}

	// One point of B against the points of A around it.
	// selfNeighbors: self collision (the same shape): each pair once, and never particles next to each other in the mesh.
	template <typename ShapeA, typename ShapeB>
	void CollidePointPoints(const PairContext& ctx, const ShapeA& shapeA, SoftbodyHandle handleA, const ShapeB& shapeB, SoftbodyHandle handleB,
		const NeighborData* selfNeighbors, uint32_t k)
	{
		using Math::Vector3;

		const bool self = selfNeighbors != nullptr;
		const float distance = shapeA.GetRadius() + shapeB.GetRadius();

		const float reach = distance + ctx.margin;
		const float queryGrow = shapeB.GetRadius() + ctx.margin;

		const Vector3& pB = shapeB.PointPosition(k);
		const uint32_t particleB = shapeB.PointSoftbodyParticle(k);

		Math::Bounds query = shapeB.SweptPathBounds(k);
		query.min -= queryGrow;
		query.max += queryGrow;

		shapeA.QueryPoints(query, [&](uint32_t point)
			{
				const uint32_t particleA = shapeA.PointSoftbodyParticle(point);

				if (self)
				{
					// Each pair once (the tree finds it from both particles), never a particle with itself,
					// and never particles next to each other in the mesh: they touch all the time.
					if (particleA <= particleB)
						return;
					if (selfNeighbors->AreNeighbors(particleA, particleB))
						return;
				}

				// Bodies moving together never meet.
				const Vector3 offset = shapeA.PointPosition(point) - pB;
				const Vector3 relative = shapeA.PointDisplacement(point) - shapeB.PointDisplacement(k);
				const float relativeSqr = relative.LengthSqr();
				const float along = relativeSqr > 1e-12f ? std::clamp(-Vector3::Dot(offset, relative) / relativeSqr, 0.0f, 1.0f) : 0.0f;
				const float pairReach = reach + DynamicShapeCore::kMotionSlack * std::sqrt(relativeSqr);
				if ((offset + along * relative).LengthSqr() > pairReach * pairReach)
					return;

				ctx.writer.WriteParticleParticle(ctx, handleA, particleA, handleB, particleB, distance);
			});
	}

	template <typename ShapeA, typename ShapeB>
	void CollidePointsPoints(const PairContext& ctx, const ShapeA& shapeA, SoftbodyHandle handleA, const ShapeB& shapeB, SoftbodyHandle handleB)
	{
		for (uint32_t k = 0; k < shapeB.PointCount(); k++)
			CollidePointPoints(ctx, shapeA, handleA, shapeB, handleB, nullptr, k);
	}

	// One segment against the points of another shape around it.
	// Hits at a segment's ends are skipped: the points against the segments shape's own points make those.
	// skip(point, segment): true to leave that pair out (self collision: neighbours).
	template <typename PointsShape, typename SegmentsShape, typename Skip = NoSkip>
	void CollideSegmentPoints(const PairContext& ctx, const PointsShape& points, SoftbodyHandle pointsHandle,
		const SegmentsShape& segs, SoftbodyHandle segsHandle, uint32_t s, const Skip& skip = Skip())
	{
		using Math::Vector3;

		constexpr float kEnd = 1e-4f;   // Within this of an end (as a share of the segment): that particle's contact

		const float distance = points.GetRadius() + segs.GetRadius();
		const float reach = distance + ctx.margin;

		uint32_t v0, v1;
		segs.SegmentEnds(s, v0, v1);

		const Vector3& a = segs.PointPosition(v0);
		const Vector3& b = segs.PointPosition(v1);
		const Vector3& aPrevious = segs.PointPreviousPosition(v0);
		const Vector3& bPrevious = segs.PointPreviousPosition(v1);

		const Vector3 axis = b - a;
		const float lengthSqr = axis.LengthSqr();
		if (lengthSqr < 1e-12f)
			return;   // Collapsed: its ends' contacts cover it

		// Where the segment may be during the step. The points' leaves cover their own paths and radius.
		Math::Bounds query = segs.SweptPathBounds(v0);
		Encapsulate(query, segs.SweptPathBounds(v1));

		const float queryGrow = segs.GetRadius() + ctx.margin;
		query.min -= queryGrow;
		query.max += queryGrow;

		const float segmentMotion = std::max(segs.PointMotion(v0), segs.PointMotion(v1));

		const uint32_t particle0 = segs.PointSoftbodyParticle(v0);
		const uint32_t particle1 = segs.PointSoftbodyParticle(v1);
		const float invLengthSqr = 1.0f / lengthSqr;

		points.QueryPoints(query, [&](uint32_t point)
			{
				const Vector3& p = points.PointPosition(point);

				// Where along the segment it's closest. Beyond or at an end: the ends' point contacts.
				const float t = Vector3::Dot(p - a, axis) * invLengthSqr;
				if (t < kEnd || t > 1.0f - kEnd)
					return;
				if (skip(point, s))
					return;

				const float pairReach = reach + segmentMotion + points.PointMotion(point);

				// Its offset from the segment now, and at the start of the last substep from the same place along it.
				const Vector3 d = p - (a + t * axis);
				const Vector3 dPrevious = points.PointPreviousPosition(point) - (aPrevious + t * (bPrevious - aPrevious));

				Vector3 normal;
				if (Vector3::Dot(d, dPrevious) < 0.0f)
				{
					// On the other side now. It went through the tube only if its path (relative to the segment) came within reach of it,
					// otherwise it went around it.
					const Vector3 e = d - dPrevious;
					const float along = std::clamp(-Vector3::Dot(dPrevious, e) / std::max(e.LengthSqr(), 1e-12f), 0.0f, 1.0f);
					if ((dPrevious + along * e).LengthSqr() > pairReach * pairReach)
						return;

					const float previousLength = dPrevious.Length();
					if (previousLength < 1e-9f)
						return;

					normal = dPrevious / previousLength;   // Back to the side it came from
				}
				else
				{
					const float lengthSqrD = d.LengthSqr();
					if (lengthSqrD > pairReach * pairReach)
						return;

					const float length = std::sqrt(lengthSqrD);
					if (length < 1e-9f)
						return;   // On the axis: no direction to push

					normal = d / length;
				}

				ctx.writer.WriteParticleSegment(ctx, pointsHandle, points.PointSoftbodyParticle(point), segsHandle, s, particle0, particle1, t, normal, distance);
			});
	}

	// Points of one shape against the segments of another.
	template <typename PointsShape, typename SegmentsShape>
	void CollidePointsSegments(const PairContext& ctx, const PointsShape& points, SoftbodyHandle pointsHandle,
		const SegmentsShape& segs, SoftbodyHandle segsHandle)
	{
		using Math::Vector3;

		const float reach = points.GetRadius() + segs.GetRadius() + ctx.margin;

		// Only segments near the other body: where the two bounds meet.
		Math::Bounds region = points.GetBounds();
		const Math::Bounds& own = segs.GetBounds();
		const float regionGrow = reach + points.GetMaxPointMotion() + segs.GetMaxPointMotion();
		region.min -= regionGrow;
		region.max += regionGrow;
		region.min = Vector3(std::max(region.min.x, own.min.x), std::max(region.min.y, own.min.y), std::max(region.min.z, own.min.z));
		region.max = Vector3(std::min(region.max.x, own.max.x), std::min(region.max.y, own.max.y), std::min(region.max.z, own.max.z));

		segs.QuerySegments(region, [&](uint32_t s)
			{
				CollideSegmentPoints(ctx, points, pointsHandle, segs, segsHandle, s);
				return true;
			});
	}

	// One point against the triangles around it: keeps the closest few.
	// selfNeighbors: self collision (the same shape): a triangle's own corners, and particles next to them in the mesh, are skipped.
	template <typename PointsShape, typename TrianglesShape>
	void CollidePointTriangles(const PairContext& ctx, const PointsShape& points, SoftbodyHandle pointsHandle,
		const TrianglesShape& tris, SoftbodyHandle trisHandle, const NeighborData* selfNeighbors, uint32_t point)
	{
		using Math::Vector3;

		static constexpr int kMaxContactsPerPoint = 4;

		struct Candidate
		{
			float gap;
			uint32_t triangle;
			uint32_t corners[3];
			Vector3 bar;
			Vector3 normal;
		};

		const float thickness = points.GetRadius() + tris.GetRadius();
		const float grow = thickness + ctx.margin;

		const uint32_t particle = points.PointSoftbodyParticle(point);
		const Vector3& p = points.PointPosition(point);
		const Vector3& pPrevious = points.PointPreviousPosition(point);
		const float pointMotion = points.PointMotion(point);

		// Where the point may be during the step. The triangle leaves cover their own swept corners.
		Math::Bounds query = points.SweptPathBounds(point);
		query.min -= grow;
		query.max += grow;

		Candidate closest[kMaxContactsPerPoint];   // Sorted, closest first
		int count = 0;

		tris.QueryTriangles(query, [&](uint32_t t)
			{
				uint32_t v0, v1, v2;
				tris.TriangleCorners(t, v0, v1, v2);

				const uint32_t i0 = tris.PointSoftbodyParticle(v0), i1 = tris.PointSoftbodyParticle(v1), i2 = tris.PointSoftbodyParticle(v2);

				if (selfNeighbors)
				{
					// Its own corners, and particles next to them in the mesh, touch it all the time: not a collision.
					if (particle == i0 || particle == i1 || particle == i2)
						return true;
					if (selfNeighbors->AreNeighbors(particle, i0) || selfNeighbors->AreNeighbors(particle, i1) || selfNeighbors->AreNeighbors(particle, i2))
						return true;
				}

				const Vector3& a = tris.PointPosition(v0);
				const Vector3& b = tris.PointPosition(v1);
				const Vector3& c = tris.PointPosition(v2);

				const Vector3 cross = Vector3::Cross(b - a, c - a);
				const float length = cross.Length();
				if (length < 1e-12f)
					return true;   // Collapsed triangle
				Vector3 outward = cross / length;

				const Vector3& aPrevious = tris.PointPreviousPosition(v0);
				const Vector3& bPrevious = tris.PointPreviousPosition(v1);
				const Vector3& cPrevious = tris.PointPreviousPosition(v2);

				// Where the triangle faced at the start of the last substep; the current facing if it was collapsed then.
				const Vector3 previousCross = Vector3::Cross(bPrevious - aPrevious, cPrevious - aPrevious);
				const float previousLength = previousCross.Length();
				Vector3 previousOutward = previousLength > 1e-12f ? previousCross / previousLength : outward;

				// Double-sided: the side the particle came from is this triangle's front.
				if (tris.IsDoubleSided() && Vector3::Dot(pPrevious - aPrevious, previousOutward) < 0.0f)
				{
					outward = -outward;
					previousOutward = -previousOutward;
				}

				const float triangleMotion = std::max(tris.PointMotion(v0), std::max(tris.PointMotion(v1), tris.PointMotion(v2)));

				Vector3 bar, normal;
				if (!Collide(p, pPrevious, a, b, c, outward, aPrevious, previousOutward,
					thickness, ctx.margin + triangleMotion + pointMotion, bar, normal))
					return true;

				const Vector3 onTriangle = bar.x * a + bar.y * b + bar.z * c;
				const float gap = Vector3::Dot(p - onTriangle, normal) - thickness;

				// Full: it replaces the farthest, if it's closer.
				if (count == kMaxContactsPerPoint && gap >= closest[count - 1].gap)
					return true;

				int slot = count < kMaxContactsPerPoint ? count++ : count - 1;
				while (slot > 0 && closest[slot - 1].gap > gap)
				{
					closest[slot] = closest[slot - 1];
					slot--;
				}

				closest[slot] = { gap, t, { i0, i1, i2 }, bar, normal };
				return true;
			});

		for (int i = 0; i < count; i++)
			ctx.writer.WriteParticleTriangle(ctx, pointsHandle, particle, trisHandle, closest[i].triangle, closest[i].corners, closest[i].bar, closest[i].normal, thickness);
	}

	// Points of one shape against the triangles of another.
	template <typename PointsShape, typename TrianglesShape>
	void CollidePointsTriangles(const PairContext& ctx, const PointsShape& points, SoftbodyHandle pointsHandle,
		const TrianglesShape& tris, SoftbodyHandle trisHandle)
	{
		// Only points near the triangles. The point leaves already cover their paths and radius.
		Math::Bounds region = tris.GetBounds();
		const float regionGrow = tris.GetRadius() + ctx.margin + tris.GetMaxPointMotion();
		region.min -= regionGrow;
		region.max += regionGrow;

		points.QueryPoints(region, [&](uint32_t point)
			{
				CollidePointTriangles(ctx, points, pointsHandle, tris, trisHandle, nullptr, point);
			});
	}

	// Spheres of a dynamic shape against a rigid or static collider. Only points inside the collider's bounds can touch it.
	template <typename SoftShape>
	void CollidePointsRigid(const PairContext& ctx, const SoftShape& soft, SoftbodyHandle softHandle,
		const Collider& rigid, const Math::Pose& rigidPose)
	{
		const float radius = soft.GetRadius();
		const float rigidMotion = RigidMotion(ctx, rigid, rigidPose);

		// The point leaves already include the radius.
		Math::Bounds bounds = ctx.narrowCtx.shapes.ComputeBounds(rigid.shape, rigidPose);
		bounds.min -= ctx.margin + rigidMotion;
		bounds.max += ctx.margin + rigidMotion;

		soft.QueryPoints(bounds, [&](uint32_t point)
			{
				const Math::Vector3& p = soft.PointPosition(point);

				ContactPoint hit;
				if (!Collide(ctx.narrowCtx.shapes, rigid.shape, rigidPose, p, radius, ctx.margin + rigidMotion + soft.PointMotion(point), hit))
					return;

				ctx.writer.WriteParticleRigid(ctx, softHandle, soft.PointSoftbodyParticle(point), radius, rigid, hit);
			});
	}

	// Spheres of a dynamic shape against a non-convex static triangle mesh.
	template <typename SoftShape, typename NonConvexShape>
	void CollidePointsMesh(const PairContext& ctx, const SoftShape& soft, SoftbodyHandle softHandle,
		const Collider& meshCollider, const Math::Pose& meshPose, const NonConvexShape& mesh)
	{
		using Math::Vector3;

		static constexpr int kMaxHits = 4;
		static constexpr float kSameDirection = 0.95f;   // Within about 18 degrees: one push

		const float radius = soft.GetRadius();
		const float reach = radius + ctx.margin;

		// Only points near the mesh.
		Math::Bounds bounds = ctx.narrowCtx.shapes.ComputeBounds(meshCollider.shape, meshPose);
		bounds.min -= ctx.margin;
		bounds.max += ctx.margin;

		soft.QueryPoints(bounds, [&](uint32_t point)
			{
				const Vector3& p = soft.PointPosition(point);

				// In the mesh's space: its triangles are used as stored.
				const Vector3 local = meshPose.WorldToLocal(p);
				const Vector3 localPrevious = meshPose.WorldToLocal(soft.PointPreviousPosition(point));

				// The triangles the point may reach during the step.
				const float motion = soft.PointMotion(point);

				Math::Bounds query(local, Vector3::Zero());
				query.Encapsulate(localPrevious);
				query.min -= reach + motion;
				query.max += reach + motion;

				struct Hit
				{
					Vector3 point;
					Vector3 normal;
					float depth;
					uint32_t triangle;
				};

				Hit hits[kMaxHits];
				int hitCount = 0;

				mesh.QueryTriangles(query, [&](uint32_t t)
					{
						Vector3 a, b, c;
						mesh.GetTriangle(t, a, b, c);
						const Vector3 face = mesh.TriangleNormal(t);

						Hit hit;
						uint16_t feature;
						if (!TestParticleMeshTriangle(local, localPrevious, radius, a, b, c, face, ctx.margin + motion, hit.point, hit.normal, feature))
							return;

						// On an inactive edge or corner, push along the face: a smooth surface has no edges to catch on.
						if (!mesh.IsFeatureActive(t, feature))
							hit.normal = face;

						hit.depth = radius - Vector3::Dot(local - hit.point, hit.normal);
						hit.triangle = t;

						// A hit pushing the same way as one already found: keep the deeper.
						for (int h = 0; h < hitCount; h++)
						{
							if (Vector3::Dot(hits[h].normal, hit.normal) > kSameDirection)
							{
								if (hit.depth > hits[h].depth)
									hits[h] = hit;
								return;
							}
						}

						if (hitCount < kMaxHits)
						{
							hits[hitCount++] = hit;
							return;
						}

						// Full: it replaces the shallowest, if it's deeper.
						int shallowest = 0;
						for (int h = 1; h < hitCount; h++)
							if (hits[h].depth < hits[shallowest].depth)
								shallowest = h;
						if (hit.depth > hits[shallowest].depth)
							hits[shallowest] = hit;
					});

				const uint32_t particle = soft.PointSoftbodyParticle(point);

				for (int h = 0; h < hitCount; h++)
				{
					ContactPoint contact;
					contact.point = meshPose.LocalToWorld(hits[h].point);
					contact.normal = meshPose.DirectionLocalToWorld(hits[h].normal);
					contact.depth = hits[h].depth;

					ctx.writer.WriteParticleRigid(ctx, softHandle, particle, radius, meshCollider, contact, hits[h].triangle);
				}
			});
	}

	// Triangles of a dynamic shape against a static triangle mesh's convex edges.
	template <typename TrianglesShape, typename NonConvexShape>
	void CollideTrianglesMesh(const PairContext& ctx, const TrianglesShape& soft, SoftbodyHandle softHandle,
		const Collider& meshCollider, const Math::Pose& meshPose, const NonConvexShape& mesh)
	{
		using Math::Vector3;

		static constexpr int kMaxHits = 3;
		static constexpr int kMaxEdges = 32;             // Edges tested per triangle, to skip the ones shared by two mesh triangles
		static constexpr float kSameDirection = 0.95f;   // Within about 18 degrees: one push

		const float thickness = soft.GetRadius();
		const float reach = thickness + ctx.margin;

		Math::Bounds bounds = ctx.narrowCtx.shapes.ComputeBounds(meshCollider.shape, meshPose);
		bounds.min -= reach;
		bounds.max += reach;

		soft.QueryTriangles(bounds, [&](uint32_t t)
			{
				uint32_t v0, v1, v2;
				soft.TriangleCorners(t, v0, v1, v2);

				// In the mesh's space: its edges are used as stored.
				const Vector3 a = meshPose.WorldToLocal(soft.PointPosition(v0));
				const Vector3 b = meshPose.WorldToLocal(soft.PointPosition(v1));
				const Vector3 c = meshPose.WorldToLocal(soft.PointPosition(v2));

				// Outward, because the triangles are wound outwards.
				const Vector3 cross = Vector3::Cross(b - a, c - a);
				const float area2 = cross.Length();
				if (area2 < 1e-12f)
					return true;   // Collapsed triangle
				const Vector3 outward = cross / area2;

				Math::Bounds query(a, Vector3::Zero());
				query.Encapsulate(b);
				query.Encapsulate(c);

				const float motion = std::max(soft.PointMotion(v0), std::max(soft.PointMotion(v1), soft.PointMotion(v2)));
				query.min -= reach + motion;
				query.max += reach + motion;

				TriangleContact hits[kMaxHits];
				uint32_t hitTriangles[kMaxHits];
				int hitCount = 0;

				uint64_t tested[kMaxEdges];
				int testedCount = 0;

				mesh.QueryTriangles(query, [&](uint32_t m)
					{
						if (mesh.activeEdges[m] == 0)
							return true;

						uint32_t corner[3];
						mesh.TriangleVertices(m, corner[0], corner[1], corner[2]);
						for (int e = 0; e < 3; e++)
						{
							if (!mesh.IsEdgeActive(m, e))
								continue;

							// An edge shared by two triangles is found from both: test it once.
							const uint32_t i0 = corner[e];
							const uint32_t i1 = corner[(e + 1) % 3];
							const uint64_t key = i0 < i1 ? ((uint64_t)i0 << 32) | i1 : ((uint64_t)i1 << 32) | i0;

							bool seen = false;
							for (int k = 0; k < testedCount && !seen; k++)
								seen = tested[k] == key;
							if (seen)
								continue;
							if (testedCount < kMaxEdges)
								tested[testedCount++] = key;

							// Double-sided: the side the mesh edge is on is this triangle's front.
							Vector3 edgeOutward = outward;
							if (soft.IsDoubleSided() && Vector3::Dot(0.5f * (mesh.Vertex(i0) + mesh.Vertex(i1)) - a, outward) < 0.0f)
								edgeOutward = -outward;

							TriangleContact hit;
							if (!TestMeshEdgeTriangle(mesh.Vertex(i0), mesh.Vertex(i1), a, b, c, edgeOutward, thickness, ctx.margin + motion, hit))
								continue;

							// A hit at a corner is that particle's vertex contact, already made.
							constexpr float kVertex = 1.0f - 1e-4f;
							if (hit.bar.x > kVertex || hit.bar.y > kVertex || hit.bar.z > kVertex)
								continue;

							// Pushing the same way as one already found (two edges of one crest meeting at a corner): keep the deeper.
							bool merged = false;
							for (int h = 0; h < hitCount && !merged; h++)
							{
								if (Vector3::Dot(hits[h].normal, hit.normal) > kSameDirection)
								{
									if (hit.depth > hits[h].depth)
									{
										hits[h] = hit;
										hitTriangles[h] = m;
									}
									merged = true;
								}
							}
							if (merged)
								continue;

							if (hitCount < kMaxHits)
							{
								hits[hitCount] = hit;
								hitTriangles[hitCount++] = m;
								continue;
							}

							// Full: it replaces the shallowest, if it's deeper.
							int shallowest = 0;
							for (int h = 1; h < hitCount; h++)
								if (hits[h].depth < hits[shallowest].depth)
									shallowest = h;
							if (hit.depth > hits[shallowest].depth)
							{
								hits[shallowest] = hit;
								hitTriangles[shallowest] = m;
							}
						}

						return true;
					});

				const uint32_t corners[3] = { soft.PointSoftbodyParticle(v0), soft.PointSoftbodyParticle(v1), soft.PointSoftbodyParticle(v2) };

				for (int h = 0; h < hitCount; h++)
				{
					TriangleContact contact = hits[h];
					contact.point = meshPose.LocalToWorld(contact.point);
					contact.normal = meshPose.DirectionLocalToWorld(contact.normal);

					ctx.writer.WriteTriangleRigid(ctx, softHandle, t, corners, thickness, meshCollider, contact, hitTriangles[h]);
				}

				return true;
			});
	}

	// Triangles of a dynamic shape against a rigid or static collider (the corners' vertex contacts are made separately).
	template <typename TrianglesShape>
	void CollideTrianglesRigid(const PairContext& ctx, const TrianglesShape& soft, SoftbodyHandle softHandle,
		const Collider& rigid, const Math::Pose& rigidPose)
	{
		using Math::Vector3;

		const float thickness = soft.GetRadius();
		const float rigidMotion = RigidMotion(ctx, rigid, rigidPose);

		Math::Bounds bounds = ctx.narrowCtx.shapes.ComputeBounds(rigid.shape, rigidPose);
		bounds.min -= thickness + ctx.margin + rigidMotion;
		bounds.max += thickness + ctx.margin + rigidMotion;

		soft.QueryTriangles(bounds, [&](uint32_t t)
			{
				uint32_t v0, v1, v2;
				soft.TriangleCorners(t, v0, v1, v2);

				const Vector3& a = soft.PointPosition(v0);
				const Vector3& b = soft.PointPosition(v1);
				const Vector3& c = soft.PointPosition(v2);

				// Outward, because the triangles are wound outwards.
				const Vector3 cross = Vector3::Cross(b - a, c - a);
				const float area2 = cross.Length();
				if (area2 < 1e-12f)
					return true;   // Collapsed triangle
				Vector3 outward = cross / area2;

				// Double-sided: the side the rigid shape's center is on is this triangle's front.
				if (soft.IsDoubleSided() && Vector3::Dot(rigidPose.position - a, outward) < 0.0f)
					outward = -outward;

				TriangleContactManifold hits;
				const float motion = std::max(soft.PointMotion(v0), std::max(soft.PointMotion(v1), soft.PointMotion(v2)));
				if (!Collide(ctx.narrowCtx.shapes, rigid.shape, rigidPose, a, b, c, outward, thickness, ctx.margin + rigidMotion + motion, hits))
					return true;

				for (int h = 0; h < hits.count; h++)
				{
					const TriangleContact& hit = hits.contacts[h];

					// A hit at a corner is that particle's vertex contact, already made.
					constexpr float kVertex = 1.0f - 1e-4f;
					if (hit.bar.x > kVertex || hit.bar.y > kVertex || hit.bar.z > kVertex)
						continue;

					const uint32_t corners[3] = { soft.PointSoftbodyParticle(v0), soft.PointSoftbodyParticle(v1), soft.PointSoftbodyParticle(v2) };
					ctx.writer.WriteTriangleRigid(ctx, softHandle, t, corners, thickness, rigid, hit);
				}

				return true;
			});
	}

	// Segments (as capsules) of a dynamic shape against a static triangle mesh.
	template <typename SegmentsShape, typename NonConvexShape>
	void CollideSegmentsMesh(const PairContext& ctx, const SegmentsShape& soft, SoftbodyHandle softHandle,
		const Collider& meshCollider, const Math::Pose& meshPose, const NonConvexShape& mesh)
	{
		using Math::Vector3;

		static constexpr int kMaxHits = 4;
		static constexpr float kSameDirection = 0.95f;   // Within about 18 degrees: one push
		static constexpr float kEnd = 1e-4f;             // Within this of an end (as a share of the segment): that particle's vertex contact

		const float radius = soft.GetRadius();
		const float reach = radius + ctx.margin;

		// Only segments near the mesh.
		Math::Bounds bounds = ctx.narrowCtx.shapes.ComputeBounds(meshCollider.shape, meshPose);
		bounds.min -= reach;
		bounds.max += reach;

		soft.QuerySegments(bounds, [&](uint32_t s)
			{
				uint32_t v0, v1;
				soft.SegmentEnds(s, v0, v1);

				// In the mesh's space: its triangles are used as stored.
				const Vector3 p = meshPose.WorldToLocal(soft.PointPosition(v0));
				const Vector3 q = meshPose.WorldToLocal(soft.PointPosition(v1));
				const Vector3 axis = q - p;
				const float length = axis.Length();
				if (length < 1e-6f)
					return true;   // Collapsed: its ends' vertex contacts cover it

				Capsule capsule;
				capsule.radius = radius;
				capsule.halfHeight = 0.5f * length;
				const Math::Pose capsulePose(0.5f * (p + q), RotationFromUp(axis / length));

				Math::Bounds query(p, Vector3::Zero());
				query.Encapsulate(q);

				const float motion = std::max(soft.PointMotion(v0), soft.PointMotion(v1));
				query.min -= reach + motion;
				query.max += reach + motion;

				struct Hit
				{
					Vector3 point;    // On the mesh's surface
					Vector3 normal;   // From the mesh towards the segment
					float depth;
					uint32_t triangle;
				};

				Hit hits[kMaxHits];
				int hitCount = 0;

				mesh.QueryTriangles(query, [&](uint32_t t)
					{
						Vector3 a, b, c;
						mesh.GetTriangle(t, a, b, c);
						const Vector3 face = mesh.TriangleNormal(t);

						ContactManifold manifold;
						if (!TestMeshTriangle(a, b, c, face, capsule, capsulePose, ctx.margin + motion, manifold))
							return;

						for (int i = 0; i < manifold.pointCount; i++)
						{
							const ContactManifoldPoint& point = manifold.points[i];

							// The test's point is midway between the surfaces: the mesh's own is half the depth further along the normal.
							Hit hit;
							hit.point = point.point + (0.5f * point.depth) * manifold.normal;
							hit.normal = manifold.normal;
							hit.depth = point.depth;
							hit.triangle = t;

							// On an inactive edge or corner, push along the face: a smooth surface has no edges to catch on.
							if (!mesh.IsFeatureActive(t, point.featureId))
							{
								hit.depth *= std::max(Vector3::Dot(hit.normal, face), 0.0f);
								hit.normal = face;
							}

							// A hit pushing the same way as one already found: keep the deeper.
							bool merged = false;
							for (int h = 0; h < hitCount && !merged; h++)
							{
								if (Vector3::Dot(hits[h].normal, hit.normal) > kSameDirection)
								{
									if (hit.depth > hits[h].depth)
										hits[h] = hit;
									merged = true;
								}
							}
							if (merged)
								continue;

							if (hitCount < kMaxHits)
							{
								hits[hitCount++] = hit;
								continue;
							}

							// Full: it replaces the shallowest, if it's deeper.
							int shallowest = 0;
							for (int h = 1; h < hitCount; h++)
								if (hits[h].depth < hits[shallowest].depth)
									shallowest = h;
							if (hit.depth > hits[shallowest].depth)
								hits[shallowest] = hit;
						}
					});

				const uint32_t particle0 = soft.PointSoftbodyParticle(v0);
				const uint32_t particle1 = soft.PointSoftbodyParticle(v1);
				const float invLengthSqr = 1.0f / (length * length);

				for (int h = 0; h < hitCount; h++)
				{
					// Where along the segment it pushes.
					const float t = std::clamp(Vector3::Dot(hits[h].point - p, axis) * invLengthSqr, 0.0f, 1.0f);
					if (t < kEnd || t > 1.0f - kEnd)
						continue;

					ContactPoint contact;
					contact.point = meshPose.LocalToWorld(hits[h].point);
					contact.normal = meshPose.DirectionLocalToWorld(hits[h].normal);
					contact.depth = hits[h].depth;

					ctx.writer.WriteSegmentRigid(ctx, softHandle, s, particle0, particle1, t, radius, meshCollider, contact, hits[h].triangle);
				}

				return true;
			});
	}

	// Segments (as capsules) of a dynamic shape against a rigid or static collider.
	template <typename SegmentsShape>
	void CollideSegmentsRigid(const PairContext& ctx, const SegmentsShape& soft, SoftbodyHandle softHandle,
		const Collider& rigid, const Math::Pose& rigidPose)
	{
		using Math::Vector3;

		constexpr float kEnd = 1e-4f;   // Within this of an end (as a share of the segment): that particle's vertex contact

		const float radius = soft.GetRadius();
		const float rigidMotion = RigidMotion(ctx, rigid, rigidPose);

		Math::Bounds bounds = ctx.narrowCtx.shapes.ComputeBounds(rigid.shape, rigidPose);
		bounds.min -= radius + ctx.margin + rigidMotion;
		bounds.max += radius + ctx.margin + rigidMotion;

		soft.QuerySegments(bounds, [&](uint32_t s)
			{
				uint32_t v0, v1;
				soft.SegmentEnds(s, v0, v1);

				const Vector3& p = soft.PointPosition(v0);
				const Vector3& q = soft.PointPosition(v1);
				const Vector3 axis = q - p;
				const float length = axis.Length();
				if (length < 1e-6f)
					return true;   // Collapsed: its ends' vertex contacts cover it

				Capsule capsule;
				capsule.radius = radius;
				capsule.halfHeight = 0.5f * length;
				const Math::Pose capsulePose(0.5f * (p + q), RotationFromUp(axis / length));

				ContactManifold manifold;
				const float motion = std::max(soft.PointMotion(v0), soft.PointMotion(v1));
				if (!CollideCapsule(ctx.narrowCtx.shapes, rigid.shape, rigidPose, capsule, capsulePose, ctx.margin + rigidMotion + motion, manifold))
					return true;

				const float invLengthSqr = 1.0f / (length * length);

				for (int i = 0; i < manifold.pointCount; i++)
				{
					const ContactManifoldPoint& point = manifold.points[i];

					// The test's point is midway between the surfaces: the rigid shape's own is half the depth further along the normal.
					ContactPoint hit;
					hit.point = point.point + (0.5f * point.depth) * manifold.normal;
					hit.normal = manifold.normal;   // From the rigid shape towards the segment
					hit.depth = point.depth;

					const float t = std::clamp(Vector3::Dot(hit.point - p, axis) * invLengthSqr, 0.0f, 1.0f);
					if (t < kEnd || t > 1.0f - kEnd)
						continue;

					ctx.writer.WriteSegmentRigid(ctx, softHandle, s, soft.PointSoftbodyParticle(v0), soft.PointSoftbodyParticle(v1), t, radius, rigid, hit);
				}

				return true;
			});
	}

	// One segment (as a capsule) of A against the segments of B around it.
	// skip(segmentA, segmentB): true to leave that pair out (self collision: neighbours, and each pair once).
	template <typename SegmentsA, typename SegmentsB, typename Skip = NoSkip>
	void CollideSegmentSegments(const PairContext& ctx, const SegmentsA& shapeA, SoftbodyHandle handleA,
		const SegmentsB& shapeB, SoftbodyHandle handleB, uint32_t segmentA, const Skip& skip = Skip())
	{
		using Math::Vector3;

		constexpr float kEnd = 1e-4f;   // Within this of an end (as a share of the segment): that particle's contact

		const float distance = shapeA.GetRadius() + shapeB.GetRadius();
		const float reach = distance + ctx.margin;

		uint32_t a0, a1;
		shapeA.SegmentEnds(segmentA, a0, a1);

		const Vector3& pA0 = shapeA.PointPosition(a0);
		const Vector3& pA1 = shapeA.PointPosition(a1);
		const Vector3& pA0Previous = shapeA.PointPreviousPosition(a0);
		const Vector3& pA1Previous = shapeA.PointPreviousPosition(a1);

		// Where A's segment may be during the step. B's tree leaves cover its own swept segments.
		Math::Bounds query = shapeA.SweptPathBounds(a0);
		Encapsulate(query, shapeA.SweptPathBounds(a1));
		query.min -= reach;
		query.max += reach;

		const float motionA = std::max(shapeA.PointMotion(a0), shapeA.PointMotion(a1));

		const uint32_t particleA0 = shapeA.PointSoftbodyParticle(a0);
		const uint32_t particleA1 = shapeA.PointSoftbodyParticle(a1);

		shapeB.QuerySegments(query, [&](uint32_t segmentB)
			{
				if (skip(segmentA, segmentB))
					return true;

				uint32_t b0, b1;
				shapeB.SegmentEnds(segmentB, b0, b1);

				const Vector3& pB0 = shapeB.PointPosition(b0);
				const Vector3& pB1 = shapeB.PointPosition(b1);
				const float pairReach = reach + motionA + std::max(shapeB.PointMotion(b0), shapeB.PointMotion(b1));

				float s, t;
				Vector3 onA, onB;
				const float distanceSqr = Math::ClosestPointsOfLineSegments(pA0, pA1, pB0, pB1, s, t, onA, onB);

				// At an end of either: the points' contacts.
				if (s < kEnd || s > 1.0f - kEnd || t < kEnd || t > 1.0f - kEnd)
					return true;

				// Their offset now, and at the start of the last substep at the same places along them.
				const Vector3 d = onA - onB;
				const Vector3 onAPrevious = pA0Previous + s * (pA1Previous - pA0Previous);
				const Vector3& pB0Previous = shapeB.PointPreviousPosition(b0);
				const Vector3 onBPrevious = pB0Previous + t * (shapeB.PointPreviousPosition(b1) - pB0Previous);
				const Vector3 dPrevious = onAPrevious - onBPrevious;

				Vector3 normal;
				if (Vector3::Dot(d, dPrevious) < 0.0f)
				{
					// On the other side now. They went through each other only if their relative path came within reach,
					// otherwise one went around the other.
					const Vector3 e = d - dPrevious;
					const float along = std::clamp(-Vector3::Dot(dPrevious, e) / std::max(e.LengthSqr(), 1e-12f), 0.0f, 1.0f);
					if ((dPrevious + along * e).LengthSqr() > pairReach * pairReach)
						return true;

					const float previousLength = dPrevious.Length();
					if (previousLength < 1e-9f)
						return true;

					normal = dPrevious / previousLength;   // Back to the sides they came from
				}
				else
				{
					if (distanceSqr > pairReach * pairReach)
						return true;

					const float length = std::sqrt(distanceSqr);
					if (length < 1e-9f)
						return true;   // The axes meet: no direction to push

					normal = d / length;
				}

				ctx.writer.WriteSegmentSegment(ctx, handleA, segmentA, particleA0, particleA1, s,
					handleB, segmentB, shapeB.PointSoftbodyParticle(b0), shapeB.PointSoftbodyParticle(b1), t, normal, distance);
				return true;
			});
	}

	// Segments (as capsules) of a dynamic shape against segments (as capsules) of another dynamic shape.
	template <typename SegmentsA, typename SegmentsB>
	void CollideSegmentsSegments(const PairContext& ctx, const SegmentsA& shapeA, SoftbodyHandle handleA,
		const SegmentsB& shapeB, SoftbodyHandle handleB)
	{
		using Math::Vector3;

		const float reach = shapeA.GetRadius() + shapeB.GetRadius() + ctx.margin;

		// Only A's segments near B: where the two bounds meet.
		Math::Bounds region = shapeB.GetBounds();
		const Math::Bounds& own = shapeA.GetBounds();
		const float regionGrow = reach + shapeA.GetMaxPointMotion() + shapeB.GetMaxPointMotion();
		region.min -= regionGrow;
		region.max += regionGrow;
		region.min = Vector3(std::max(region.min.x, own.min.x), std::max(region.min.y, own.min.y), std::max(region.min.z, own.min.z));
		region.max = Vector3(std::min(region.max.x, own.max.x), std::min(region.max.y, own.max.y), std::min(region.max.z, own.max.z));

		shapeA.QuerySegments(region, [&](uint32_t segmentA)
			{
				CollideSegmentSegments(ctx, shapeA, handleA, shapeB, handleB, segmentA);
				return true;
			});
	}

	// How many independent pieces of work a shape's self collision splits into.
	template <typename Shape>
	uint32_t SelfCollisionItemCount(const Shape& shape)
	{
		if constexpr (Shape::kHasSegments)
			return shape.PointCount() + shape.SegmentCount();
		else
			return shape.PointCount();
	}

	// One piece of a shape's self collision. Different items can run on different workers.
	// Triangles and particles: one item per point. Segments: the points, then the segments.
	template <typename Shape>
	void CollideSelfItem(const PairContext& ctx, const Shape& shape, SoftbodyHandle handle, const NeighborData& neighbors, uint32_t item)
	{
		if constexpr (Shape::kHasTriangles)
		{
			CollidePointTriangles(ctx, shape, handle, shape, handle, &neighbors, item);
		}
		else if constexpr (Shape::kHasSegments)
		{
			if (item < shape.PointCount())
			{
				CollidePointPoints(ctx, shape, handle, shape, handle, &neighbors, item);
				return;
			}

			const uint32_t segment = item - shape.PointCount();

			// Points against the insides of the segment: not its own ends, nor the particles next to them.
			CollideSegmentPoints(ctx, shape, handle, shape, handle, segment, [&](uint32_t point, uint32_t s)
				{
					uint32_t v0, v1;
					shape.SegmentEnds(s, v0, v1);
					if (point == v0 || point == v1)
						return true;

					const uint32_t particle = shape.PointSoftbodyParticle(point);
					return neighbors.AreNeighbors(particle, shape.PointSoftbodyParticle(v0)) || neighbors.AreNeighbors(particle, shape.PointSoftbodyParticle(v1));
				});

			// Against the other segments: each pair once, and not two that share a particle.
			CollideSegmentSegments(ctx, shape, handle, shape, handle, segment, [&](uint32_t segmentA, uint32_t segmentB)
				{
					if (segmentB <= segmentA)
						return true;

					uint32_t a0, a1, b0, b1;
					shape.SegmentEnds(segmentA, a0, a1);
					shape.SegmentEnds(segmentB, b0, b1);
					return a0 == b0 || a0 == b1 || a1 == b0 || a1 == b1;
				});
		}
		else
		{
			CollidePointPoints(ctx, shape, handle, shape, handle, &neighbors, item);
		}
	}

	// Soft-soft: picks the kernel from what the two shapes are made of.
	template <typename ShapeA, typename ShapeB>
	void CollideSoftSoft(const PairContext& ctx, const ShapeA& shapeA, SoftbodyHandle handleA,
		const ShapeB& shapeB, SoftbodyHandle handleB)
	{
		static_assert(ShapeA::kHasPoints && ShapeB::kHasPoints, "No soft-soft kernel for these shapes yet");

		if constexpr (ShapeA::kHasTriangles && ShapeB::kHasTriangles)
		{
			// Each one's corners against the other's triangles.
			CollidePointsTriangles(ctx, shapeB, handleB, shapeA, handleA);
			CollidePointsTriangles(ctx, shapeA, handleA, shapeB, handleB);
		}
		else if constexpr (ShapeA::kHasTriangles)
		{
			// B's spheres against A's triangles, and A's corners against B's spheres.
			CollidePointsTriangles(ctx, shapeB, handleB, shapeA, handleA);
			CollidePointsPoints(ctx, shapeA, handleA, shapeB, handleB);
		}
		else if constexpr (ShapeB::kHasTriangles)
		{
			CollidePointsTriangles(ctx, shapeA, handleA, shapeB, handleB);
			CollidePointsPoints(ctx, shapeB, handleB, shapeA, handleA);
		}
		else
		{
			// Walk the smaller one, query the larger one's tree.
			if (shapeB.PointCount() <= shapeA.PointCount())
				CollidePointsPoints(ctx, shapeA, handleA, shapeB, handleB);
			else
				CollidePointsPoints(ctx, shapeB, handleB, shapeA, handleA);
		}

		if constexpr (ShapeA::kHasSegments)
			CollidePointsSegments(ctx, shapeB, handleB, shapeA, handleA);
		if constexpr (ShapeB::kHasSegments)
			CollidePointsSegments(ctx, shapeA, handleA, shapeB, handleB);

		if constexpr (ShapeA::kHasSegments && ShapeB::kHasSegments)
		{
			// Walk the shorter one, query the longer one's tree.
			if (shapeA.SegmentCount() <= shapeB.SegmentCount())
				CollideSegmentsSegments(ctx, shapeA, handleA, shapeB, handleB);
			else
				CollideSegmentsSegments(ctx, shapeB, handleB, shapeA, handleA);
		}
	}

	// Soft-rigid: picks the kernel from what the soft shape is made of.
	template <typename SoftShape>
	void CollideSoftRigid(const PairContext& ctx, const SoftShape& soft, SoftbodyHandle softHandle, const Collider& rigid, const Math::Pose& rigidPose)
	{
		if constexpr (SoftShape::kHasTriangles)
		{
			// Vertex contacts first: one per corner with one normal, so a particle shared by several triangles
			// isn't pushed in different directions by each of them. Then the triangles' insides.
			CollidePointsRigid(ctx, soft, softHandle, rigid, rigidPose);
			CollideTrianglesRigid(ctx, soft, softHandle, rigid, rigidPose);
		}
		else if constexpr (SoftShape::kHasSegments)
		{
			// The same for segments: the particles' vertex contacts, then the segments' insides.
			CollidePointsRigid(ctx, soft, softHandle, rigid, rigidPose);
			CollideSegmentsRigid(ctx, soft, softHandle, rigid, rigidPose);
		}
		else if constexpr (SoftShape::kHasPoints)
		{
			CollidePointsRigid(ctx, soft, softHandle, rigid, rigidPose);
		}
		else
		{
			static_assert(sizeof(SoftShape) == 0, "No soft-rigid kernel for this shape yet");
		}
	}

	// Soft-NonConvex mesh: the soft shape's points against the mesh's triangles.
	template <typename SoftShape, typename NonConvexShape>
	void CollideSoftMesh(const PairContext& ctx, const SoftShape& soft, SoftbodyHandle softHandle,
		const Collider& meshCollider, const Math::Pose& meshPose, const NonConvexShape& mesh)
	{
		if constexpr (SoftShape::kHasTriangles)
		{
			CollidePointsMesh(ctx, soft, softHandle, meshCollider, meshPose, mesh);		// Collide all particles against the triangles of the softbody.
			CollideTrianglesMesh(ctx, soft, softHandle, meshCollider, meshPose, mesh);	// Collide convex details (edges) of the static mesh against the softbody triangles.
		}
		else if constexpr (SoftShape::kHasSegments)
		{
			CollidePointsMesh(ctx, soft, softHandle, meshCollider, meshPose, mesh);		// The particles' vertex contacts.
			CollideSegmentsMesh(ctx, soft, softHandle, meshCollider, meshPose, mesh);	// The segments' insides.
		}
		else if constexpr (SoftShape::kHasPoints)
		{
			CollidePointsMesh(ctx, soft, softHandle, meshCollider, meshPose, mesh);
		}
	}
}