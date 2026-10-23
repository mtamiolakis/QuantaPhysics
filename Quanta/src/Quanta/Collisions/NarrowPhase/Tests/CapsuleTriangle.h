#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/Capsule.h>

namespace Quanta
{
	inline bool Test(const Capsule& capsule, const Math::Pose& pose, const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c,
		const Math::Vector3& outward, float thickness, float margin, TriangleContactManifold& out)
	{
		// The point of the capsule's segment closest to the triangle, then the same as a sphere there.
		const Math::Vector3 half = pose.rotation.Rotate(Math::Vector3(0.0f, capsule.halfHeight, 0.0f));
		const Math::Vector3 onSegment = ClosestPointOfSegmentToTriangle(pose.position - half, pose.position + half, a, b, c);

		if (Math::Vector3::Dot(onSegment - a, outward) <= 0.0f)
			return false;

		Math::Vector3 bar;
		const Math::Vector3 onTriangle = Math::ClosestPointOnTriangle(onSegment, a, b, c, bar);

		const Math::Vector3 d = onTriangle - onSegment;
		const float distance = d.Length();
		
		if (distance > capsule.radius + thickness + margin || distance < 1e-6f)
			return false;

		out.count = 1;

		out.contacts[0].normal = d / distance;
		out.contacts[0].depth = capsule.radius + thickness - distance;

		out.contacts[0].point = onSegment + capsule.radius * out.contacts[0].normal;
		out.contacts[0].bar = bar;
		return true;
	}
}