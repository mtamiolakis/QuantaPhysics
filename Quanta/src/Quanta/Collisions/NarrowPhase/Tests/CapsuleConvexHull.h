#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/NarrowPhase/Tests/HullQueries.h>
#include <Quanta/Collisions/Distance/Gjk.h>
#include <Quanta/Shapes/Capsule.h>
#include <Quanta/Shapes/ConvexHull.h>

namespace Quanta
{
	// Separated or shallow: GJK on the segment, clipped to a face when the normal is that face's. Deep: SAT over the faces and the
	// Gauss map pruned edge axes, then the face clipped, or the closest points of the segment and the edge.
	inline bool Test(const Capsule& a, const Math::Pose& poseA, const ConvexHull& b, const Math::Pose& poseB, float margin, ContactManifold& out)
	{
		using Math::Vector3;
		using namespace HullDetail;

		out.pointCount = 0;

		const float radius = a.radius;

		// In the hull's space.
		const Math::Pose local = poseB.WorldToLocal(poseA);
		const Vector3 p0 = local.LocalToWorld(Vector3(0.0f, -a.halfHeight, 0.0f));
		const Vector3 p1 = local.LocalToWorld(Vector3(0.0f, a.halfHeight, 0.0f));

		const DistanceOutput d = ShapeDistance(MakeProxy(a), local, MakeProxy(b), Math::Pose::Identity());

		if (!d.coresOverlap)
		{
			if (d.distance > margin)
				return false;

			// The face whose normal is the separating direction, if any.
			const Vector3 outward = -d.normal;

			int bestFace = -1;
			float bestAlignment = kFaceAlignment;
			for (int f = 0; f < b.FaceCount(); f++)
			{
				const float alignment = Vector3::Dot(b.planes[f].normal, outward);
				if (alignment > bestAlignment)
				{
					bestAlignment = alignment;
					bestFace = f;
				}
			}

			if (bestFace < 0 || !ClipSegmentToFace(b, bestFace, p0, p1, radius, margin, out))
			{
				out.normal = d.normal;
				AddPoint(out, d.pointA, d.pointB, 0);
			}

			ToWorld(out, poseB);
			return true;
		}

		// The segment goes into the hull: the shallowest way out.
		const FaceQuery face = SegmentFaceQuery(b, p0, p1);
		const EdgeQuery edge = SegmentEdgeQuery(b, p0, p1);

		if (edge.edge >= 0 && edge.separation > face.separation + kEdgeBias)
		{
			float s, t;
			Vector3 onSegment, onEdge;
			Math::ClosestPointsOfLineSegments(p0, p1, b.EdgeStart(edge.edge), b.EdgeEnd(edge.edge), s, t, onSegment, onEdge);

			out.normal = -edge.axis;
			AddPoint(out, onSegment - radius * edge.axis, onEdge, 1);
		}
		else if (!ClipSegmentToFace(b, face.face, p0, p1, radius, margin, out))
		{
			// The segment pokes in beside the face: one point at its deeper end.
			const ConvexHull::Plane& plane = b.planes[face.face];
			const Vector3& deeper = Vector3::Dot(plane.normal, p0) < Vector3::Dot(plane.normal, p1) ? p0 : p1;
			const float gap = Vector3::Dot(plane.normal, deeper) - plane.offset;

			out.normal = -plane.normal;
			AddPoint(out, deeper - radius * plane.normal, deeper - gap * plane.normal, 1);
		}

		ToWorld(out, poseB);
		return true;
	}
}