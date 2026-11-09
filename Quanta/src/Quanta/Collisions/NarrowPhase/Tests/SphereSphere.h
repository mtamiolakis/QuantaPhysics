#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/Sphere.h>

namespace Quanta
{
	inline bool Test(const Sphere& a, const Math::Pose& poseA, const Sphere& b, const Math::Pose& poseB, float margin, ContactManifold& out)
	{
		using Math::Vector3;

		const Vector3 delta = poseB.position - poseA.position;
		const float distanceSqr = delta.LengthSqr();
		const float radiusSum = a.radius + b.radius;

		if (distanceSqr > (radiusSum + margin) * (radiusSum+margin))
			return false;

		const float distance = std::sqrt(distanceSqr);

		// Centers on top of each other: any direction works.
		out.normal = distance > 1e-6f ? delta / distance : Vector3(0.0f, 1.0f, 0.0f);

		// Midway between the two surfaces.
		out.points[0].point = poseA.position + (a.radius - 0.5f * (radiusSum - distance)) * out.normal;
		out.points[0].depth = radiusSum - distance;
		out.points[0].featureId = 0u;
		out.pointCount = 1;

		return true;
	}
}