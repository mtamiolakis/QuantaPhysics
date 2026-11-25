#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/ConvexHull.h>

#include <cfloat>
#include <cmath>
#include <algorithm>
#include <stdint.h>

namespace Quanta
{
	// Feature queries against a hull, in the hull's space. Shared by the hull tests.
	namespace HullDetail
	{
		using Math::Vector3;

		constexpr float kFaceAlignment = 0.998f;   // A separating normal this close to a face's normal counts as that face
		constexpr float kEdgeBias = 0.005f;        // An edge axis must beat the best face by this much: faces give steadier manifolds

		struct FaceQuery
		{
			int face = -1;
			float separation = -FLT_MAX;
		};

		struct EdgeQuery
		{
			int edge = -1;
			float separation = -FLT_MAX;
			Vector3 axis;   // Unit, out of the hull
		};

		// The face a point is furthest in front of, or least deep behind.
		inline FaceQuery PointFaceQuery(const ConvexHull& hull, const Vector3& p)
		{
			FaceQuery query;
			for (int f = 0; f < hull.FaceCount(); f++)
			{
				const float separation = Vector3::Dot(hull.planes[f].normal, p) - hull.planes[f].offset;
				if (separation > query.separation)
				{
					query.separation = separation;
					query.face = f;
				}
			}
			return query;
		}

		// The face with the largest gap to a segment.
		inline FaceQuery SegmentFaceQuery(const ConvexHull& hull, const Vector3& p0, const Vector3& p1)
		{
			FaceQuery query;
			for (int f = 0; f < hull.FaceCount(); f++)
			{
				const Vector3& n = hull.planes[f].normal;
				const float separation = std::min(Vector3::Dot(n, p0), Vector3::Dot(n, p1)) - hull.planes[f].offset;
				if (separation > query.separation)
				{
					query.separation = separation;
					query.face = f;
				}
			}
			return query;
		}

		// The axes cross(segment, edge), only for edges whose faces' normals lie on both sides of the segment's direction (their Gauss map
		// arc crosses the segment's great circle). Along such an axis the hull's furthest point is the edge itself, so no support search.
		inline EdgeQuery SegmentEdgeQuery(const ConvexHull& hull, const Vector3& p0, const Vector3& p1)
		{
			const Vector3 d = p1 - p0;
			const float dd = d.LengthSqr();

			EdgeQuery query;
			for (int e = 0; e < (int)hull.edges.size(); e += 2)
			{
				const Vector3& n1 = hull.planes[hull.edges[e].face].normal;
				const Vector3& n2 = hull.planes[hull.edges[e + 1].face].normal;

				if (Vector3::Dot(n1, d) * Vector3::Dot(n2, d) >= 0.0f)
					continue;

				const Vector3& start = hull.EdgeStart(e);
				const Vector3 edge = hull.EdgeEnd(e) - start;

				Vector3 axis = Vector3::Cross(d, edge);
				const float axisLengthSqr = axis.LengthSqr();

				// Parallel to the edge: the faces cover it.
				if (axisLengthSqr < 1e-10f * dd * edge.LengthSqr())
					continue;

				axis = axis / std::sqrt(axisLengthSqr);

				// The direction on the arc between the two face normals points out of the hull.
				if (Vector3::Dot(axis, n1 + n2) < 0.0f)
					axis = -axis;

				// The axis is at right angles to the segment, so both ends project to the same value.
				const float separation = Vector3::Dot(axis, p0 - start);
				if (separation > query.separation)
				{
					query.separation = separation;
					query.edge = e;
					query.axis = axis;
				}
			}
			return query;
		}

		// Adds a point from a point on A's surface and one on B's. The manifold's normal must be set first.
		inline void AddPoint(ContactManifold& out, const Vector3& onA, const Vector3& onB, uint16_t featureId)
		{
			ContactManifoldPoint& point = out.points[out.pointCount++];
			point.point = 0.5f * (onA + onB);
			point.depth = Vector3::Dot(onA - onB, out.normal);
			point.featureId = featureId;
		}

		// Clips a capsule's segment to the part over a hull face, and adds a point at each end that reaches the face.
		// The capsule is A, so the normal points into the hull. False if no point was added.
		inline bool ClipSegmentToFace(const ConvexHull& hull, int face, const Vector3& p0, const Vector3& p1, float radius, float margin, ContactManifold& out)
		{
			const ConvexHull::Plane& plane = hull.planes[face];
			const Vector3 d = p1 - p0;

			float from = 0.0f;
			float to = 1.0f;

			// Each edge's side plane, facing out of the face within its plane.
			const uint16_t first = hull.faceEdges[face];
			uint16_t e = first;
			do
			{
				const Vector3& start = hull.EdgeStart(e);
				const Vector3 side = Vector3::Cross(hull.EdgeEnd(e) - start, plane.normal);

				const float s0 = Vector3::Dot(side, p0 - start);
				const float s1 = Vector3::Dot(side, p1 - start);

				if (s0 > 0.0f && s1 > 0.0f)
					return false;

				if (s0 > 0.0f)
					from = std::max(from, s0 / (s0 - s1));
				else if (s1 > 0.0f)
					to = std::min(to, s0 / (s0 - s1));

				e = hull.edges[e].next;
			} while (e != first);

			if (from > to)
				return false;

			out.normal = -plane.normal;

			const float ends[2] = { from, to };
			const int endCount = to - from > 1e-4f ? 2 : 1;

			for (int i = 0; i < endCount; i++)
			{
				const Vector3 onAxis = p0 + ends[i] * d;
				const float gap = Vector3::Dot(plane.normal, onAxis) - plane.offset;

				if (gap > radius + margin)
					continue;

				AddPoint(out, onAxis - radius * plane.normal, onAxis - gap * plane.normal, (uint16_t)(2 + 2 * face + i));
			}

			return out.pointCount > 0;
		}

		// Moves a manifold built in the hull's space to world space.
		inline void ToWorld(ContactManifold& out, const Math::Pose& hullPose)
		{
			out.normal = hullPose.rotation.Rotate(out.normal);
			for (int i = 0; i < out.pointCount; i++)
				out.points[i].point = hullPose.LocalToWorld(out.points[i].point);
		}
	}
}