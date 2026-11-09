#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/Sphere.h>
#include <Quanta/Shapes/Capsule.h>

namespace Quanta
{
	inline bool Test(const Sphere& a, const Math::Pose& poseA, const Capsule& b, const Math::Pose& poseB, float margin, ContactManifold& out)
	{
		// Find the closest point between the sphere center and the line segment of the capsule.
		using Math::Vector3;

		// The capsule's inner segment, in world space.
		const Vector3 segmentStart = poseB.LocalToWorld(Vector3(0.0f, -b.halfHeight, 0.0f));
		const Vector3 segmentEnd = poseB.LocalToWorld(Vector3(0.0f, b.halfHeight, 0.0f));

		// Find the closest point between the sphere center and the line segment of the capsule.
		// A capsule is a sphere swept along its segment, so from here on it is sphere against sphere.
		const Vector3 closest = Math::ClosestPointOnLineSegment(poseA.position, segmentStart, segmentEnd);

		const Vector3 delta = closest - poseA.position;
		const float distanceSqr = delta.LengthSqr();
		const float radiusSum = a.radius + b.radius;

		if (distanceSqr > (radiusSum + margin) * (radiusSum + margin))
			return false;

		const float distance = std::sqrt(distanceSqr);

		// The sphere's center is on the capsule's axis: any direction at a right angle to the axis works.
		out.normal = distance > 1e-6f ? delta / distance : poseB.rotation.Rotate(Vector3(1.0f, 0.0f, 0.0f));

		// Midway between the two surfaces.
		out.points[0].point = poseA.position + (a.radius - 0.5f * (radiusSum - distance)) * out.normal;
		out.points[0].depth = radiusSum - distance;
		out.points[0].featureId = 0;
		out.pointCount = 1;

		return true;
	}
}