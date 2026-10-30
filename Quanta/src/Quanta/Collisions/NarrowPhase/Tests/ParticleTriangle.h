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
		const float distanceSqr = d.LengthSqr();
		const float reach = thickness + margin;
		if (distanceSqr > reach * reach)
			return false;

		// In front: away from the closest point. Over the face that is the face's normal; past an edge or a corner
		// it turns with the rounded edge, so the push always points away from where the triangle is.
		if (height >= 0.0f)
		{
			const float distance = std::sqrt(distanceSqr);
			outNormal = distance > 1e-6f ? d / distance : outward;
			return true;
		}

		// Behind the plane: the particle went through this triangle. Only push it back out when it's behind the face itself;
		// beside an edge it went through a neighbouring triangle, which has its own contact.
		const bool overFace = outBar.x > 0.0f && outBar.y > 0.0f && outBar.z > 0.0f;
		if (!overFace)
			return false;

		outNormal = outward;
		return true;
	}
}