#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/NarrowPhase/Tests/HullQueries.h>
#include <Quanta/Collisions/Distance/Gjk.h>
#include <Quanta/Shapes/ConvexHull.h>

namespace Quanta
{
	// A particle against a hull, in the hull's space
	inline bool Test(const ConvexHull& hull, const Math::Pose& pose, const Math::Vector3& p, float radius, float margin, ContactPoint& out)
	{
		using Math::Vector3;
		using namespace HullDetail;

		const Vector3 local = pose.WorldToLocal(p);
		const FaceQuery face = PointFaceQuery(hull, local);

		// In front of a face plane by more than the reach: at least that far from the hull.
		if (face.separation > radius + margin)
			return false;

		if (face.separation <= 0.0f)
		{
			// Inside: out through the nearest face.
			const ConvexHull::Plane& plane = hull.planes[face.face];

			out.normal = pose.rotation.Rotate(plane.normal);
			out.point = pose.LocalToWorld(local - face.separation * plane.normal);
			out.depth = radius - face.separation;
			return true;
		}

		const Vector3 origin = Vector3::Zero();
		const DistanceOutput d = ShapeDistance(MakeProxy(hull), Math::Pose::Identity(),
			ShapeProxy::FromInline(&origin, 1, 0.0f), Math::Pose(local, Math::Quaternion::Identity()));

		if (d.distance > radius + margin)
			return false;

		// From the hull towards the particle; the point is on the hull.
		out.normal = pose.rotation.Rotate(d.normal);
		out.point = pose.LocalToWorld(d.pointA);
		out.depth = radius - d.distance;
		return true;
	}
}