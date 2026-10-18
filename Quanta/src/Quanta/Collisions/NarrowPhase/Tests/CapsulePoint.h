#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/Capsule.h>

#include "SpherePoint.h"

namespace Quanta
{
	inline bool Test(const Capsule& capsule, const Math::Pose& pose, const Math::Vector3& p, float radius, float margin, ContactPoint& out)
	{
		// The closest point of the capsule's segment, then the same as a sphere around it.
		const Math::Vector3 half = pose.rotation.Rotate(Math::Vector3(0.0f, capsule.halfHeight, 0.0f));
		const Math::Vector3 onSegment = Math::ClosestPointOnLineSegment(p, pose.position - half, pose.position + half);

		return Test(Sphere{ capsule.radius }, Math::Pose(onSegment, pose.rotation), p, radius, margin, out);
	}
}