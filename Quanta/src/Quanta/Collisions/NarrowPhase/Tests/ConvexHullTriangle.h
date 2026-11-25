#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/Distance/Gjk.h>
#include <Quanta/Shapes/ConvexHull.h>

namespace Quanta
{
	// A hull against a softbody triangle grown by its thickness, in the hull's space.
	inline bool Test(const ConvexHull& hull, const Math::Pose& pose, const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c,
		const Math::Vector3& outward, float thickness, float margin, TriangleContactManifold& out)
	{
		using Math::Vector3;

		out.count = 0;

		const Vector3 v[3] = { pose.WorldToLocal(a), pose.WorldToLocal(b), pose.WorldToLocal(c) };
		const Vector3 n = pose.DirectionWorldToLocal(outward);

		// One-sided: the hull's centre must be on the triangle's outer side.
		if (Vector3::Dot(-v[0], n) <= 0.0f)
			return false;

		const DistanceOutput d = ShapeDistance(MakeProxy(hull), Math::Pose::Identity(), ShapeProxy::FromInline(v, 3, thickness), Math::Pose::Identity());

		Vector3 normal;   // From the hull towards the triangle
		Vector3 onHull;
		float depth;
		int corner = -1;   // The triangle's corner the contact is at, when a hull face is the way out

		if (!d.coresOverlap)
		{
			if (d.distance > margin)
				return false;

			normal = d.normal;
			onHull = d.pointA;
			depth = -d.distance;   // The thickness is in the triangle's radius

			// The triangle is pushed along the normal, so its outer side must face the hull.
			if (Vector3::Dot(normal, n) >= 0.0f)
				return false;
		}
		else
		{
			// Through the triangle: the shallowest way out, along the triangle's normal or a hull face's normal.
			// TODO: hull edge against triangle edge axes, if we see cloth snagging on hull edges.
			onHull = hull.vertices[hull.Support(-n)];
			normal = -n;
			depth = Vector3::Dot(v[0] - onHull, n) + thickness;

			for (int f = 0; f < hull.FaceCount(); f++)
			{
				const ConvexHull::Plane& plane = hull.planes[f];

				// Along this normal the triangle's outer side would go into the hull: not a way out.
				if (Vector3::Dot(plane.normal, n) >= 0.0f)
					continue;

				// The triangle's corner furthest behind the face.
				int deepest = 0;
				for (int j = 1; j < 3; j++)
					if (Vector3::Dot(plane.normal, v[j]) < Vector3::Dot(plane.normal, v[deepest]))
						deepest = j;

				const float behind = plane.offset - Vector3::Dot(plane.normal, v[deepest]);
				if (behind + thickness < depth)
				{
					depth = behind + thickness;
					normal = plane.normal;
					onHull = v[deepest] + behind * plane.normal;
					corner = deepest;
				}
			}
		}

		Vector3 bar(0.0f, 0.0f, 0.0f);
		if (corner >= 0)
			bar[corner] = 1.0f;
		else
			Math::ClosestPointOnTriangle(onHull, v[0], v[1], v[2], bar);

		TriangleContact& contact = out.contacts[out.count++];
		contact.normal = pose.rotation.Rotate(normal);
		contact.point = pose.LocalToWorld(onHull);
		contact.bar = bar;
		contact.depth = depth;
		return true;
	}
}