#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/Sphere.h>

namespace Quanta
{
	inline bool Test(const Sphere& sphere, const Math::Pose& pose, const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c,
		const Math::Vector3& outward, float thickness, float margin, TriangleContactManifold& out)
	{
		// If behind the triangle, do nothing
		if (Math::Vector3::Dot(pose.position - a, outward) <= 0.0f)
			return false;
		
		Math::Vector3 bar;
		const Math::Vector3 onTriangle = Math::ClosestPointOnTriangle(pose.position, a, b, c, bar);

		const Math::Vector3 d = onTriangle - pose.position;
		const float distance = d.Length();

		if (distance > sphere.radius + thickness + margin || distance < 1e-6f)
			return false;

		out.count = 1;
		

		out.contacts[0].normal = d / distance;
		out.contacts[0].depth = sphere.radius + thickness - distance;

		out.contacts[0].point = pose.position + sphere.radius * out.contacts[0].normal;
		out.contacts[0].bar = bar;
		return true;
	}
}