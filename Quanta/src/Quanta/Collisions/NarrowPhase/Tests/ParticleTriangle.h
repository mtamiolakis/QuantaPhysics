#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>

namespace Quanta
{
	// A particle at p against triangle abc with outward normal 'outward'. 'thickness' is both sides' thickness together.
	inline bool Test(const Math::Vector3& p, const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c,
		const Math::Vector3& outward, float thickness, float margin, Math::Vector3& outBar, Math::Vector3& outNormal)
	{
		using Math::Vector3;

		// One-sided: the particle must be on the triangle's outer side, or only just behind it (within the thickness).
		// Particles further behind belong to the other side of a thin part: they are someone else's contact.
		const float height = Vector3::Dot(p - a, outward);
		if (height < -thickness || height > thickness + margin)
			return false;

		const Vector3 onTriangle = Math::ClosestPointOnTriangle(p, a, b, c, outBar);
		const Vector3 d = p - onTriangle;
		const float distance = d.Length();
		if (distance > thickness + margin)
			return false;

		// Over the face: push along the face's normal. Past an edge or a corner: away from the closest point,
		// but never into the surface.
		const bool overFace = outBar.x > 0.0f && outBar.y > 0.0f && outBar.z > 0.0f;
		if (!overFace && distance > 1e-6f && Vector3::Dot(d, outward) > 0.0f)
			outNormal = d / distance;
		else
			outNormal = outward;

		return true;
	}
}