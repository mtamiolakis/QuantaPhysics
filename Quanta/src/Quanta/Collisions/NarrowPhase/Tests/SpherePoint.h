#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/Sphere.h>

namespace Quanta
{
	inline bool Test(const Sphere& sphere, const Math::Pose& pose, const Math::Vector3& p, float radius, float margin, ContactPoint& out)
	{
		const Math::Vector3 d = p - pose.position;
		const float distance = d.Length();
		if (distance > sphere.radius + radius + margin)
			return false;

		// At the center there is no direction: push up.
		out.normal = distance > 1e-6f ? d / distance : Math::Vector3(0.0f, 1.0f, 0.0f);
		out.point = pose.position + sphere.radius * out.normal;
		out.depth = sphere.radius + radius - distance;
		return true;
	}
}