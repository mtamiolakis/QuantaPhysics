#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>

namespace Quanta
{
	// A mesh edge (a segment) against a softbody triangle of the given thickness, from the triangle's outward side only.
	// The contact is on the edge, its normal from the edge towards the triangle.
	inline bool TestMeshEdgeTriangle(const Math::Vector3& p0, const Math::Vector3& p1,
		const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, const Math::Vector3& outward,
		float thickness, float margin, TriangleContact& out)
	{
		using Math::Vector3;

		const Vector3 onEdge = Math::ClosestPointOfSegmentToTriangle(p0, p1, a, b, c);
		if (Vector3::Dot(onEdge - a, outward) <= 0.0f)
			return false;

		Vector3 bar;
		const Vector3 onTriangle = Math::ClosestPointOnTriangle(onEdge, a, b, c, bar);

		const Vector3 d = onTriangle - onEdge;
		const float distance = d.Length();
		if (distance > thickness + margin || distance < 1e-6f)
			return false;

		out.normal = d / distance;
		out.depth = thickness - distance;
		out.point = onEdge;
		out.bar = bar;
		return true;
	}
}