#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/NarrowPhase/Tests/HullQueries.h>
#include <Quanta/Collisions/Distance/Gjk.h>
#include <Quanta/Shapes/Sphere.h>
#include <Quanta/Shapes/ConvexHull.h>

namespace Quanta
{
	// GJK from the sphere's centre to the hull. A centre inside the hull goes out through the nearest face.
	inline bool Test(const Sphere& a, const Math::Pose& poseA, const ConvexHull& b, const Math::Pose& poseB, float margin, ContactManifold& out)
	{
		using Math::Vector3;
		using namespace HullDetail;

		out.pointCount = 0;

		// In the hull's space.
		const Vector3 center = poseB.WorldToLocal(poseA.position);
		const DistanceOutput d = ShapeDistance(MakeProxy(a), Math::Pose(center, Math::Quaternion::Identity()), MakeProxy(b), Math::Pose::Identity());

		if (!d.coresOverlap)
		{
			if (d.distance > margin)
				return false;

			out.normal = d.normal;
			AddPoint(out, d.pointA, d.pointB, 0);
		}
		else
		{
			const FaceQuery face = PointFaceQuery(b, center);
			const Vector3& n = b.planes[face.face].normal;

			out.normal = -n;
			AddPoint(out, center - a.radius * n, center - face.separation * n, 0);
		}

		ToWorld(out, poseB);
		return true;
	}
}