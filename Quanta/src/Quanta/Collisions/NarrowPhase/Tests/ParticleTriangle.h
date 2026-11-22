#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>

#include <algorithm>
#include <cmath>

namespace Quanta
{
	// A particle against triangle abc with outward normal 'outward', at the end of the substep (p, a, b, c) and at its
	// start (pPrevious, aPrevious, ...). 'thickness' is both sides' thickness together.
	inline bool Test(const Math::Vector3& p, const Math::Vector3& pPrevious,
		const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, const Math::Vector3& outward,
		const Math::Vector3& aPrevious, const Math::Vector3& bPrevious, const Math::Vector3& cPrevious, const Math::Vector3& previousOutward,
		float thickness, float margin, Math::Vector3& outBar, Math::Vector3& outNormal)
	{
		using Math::Vector3;

		const float reach = thickness + margin;

		const float height = Vector3::Dot(p - a, outward);
		if (height > reach)
			return false;

		// In front: away from the closest point. Over the face that is the face's normal; past an edge or a corner
		// it turns with the rounded edge, so the push always points away from where the triangle is.
		if (height >= 0.0f)
		{
			const Vector3 onTriangle = Math::ClosestPointOnTriangle(p, a, b, c, outBar);
			const Vector3 d = p - onTriangle;
			const float distanceSqr = d.LengthSqr();
			if (distanceSqr > reach * reach)
				return false;

			const float distance = std::sqrt(distanceSqr);
			outNormal = distance > 1e-6f ? d / distance : outward;
			return true;
		}

		// Behind the plane. Only particles that started in front of the skin are this triangle's:
		// ones that started further behind are on the other side of a thin part.
		const float previousHeight = Vector3::Dot(pPrevious - aPrevious, previousOutward);
		if (previousHeight < -thickness)
			return false;

		// Within the skin: pushed back out, when it's behind the face itself (beside an edge it went through a
		// neighbouring triangle, which has its own contact).
		if (height >= -thickness)
		{
			const Vector3 onTriangle = Math::ClosestPointOnTriangle(p, a, b, c, outBar);
			if ((p - onTriangle).LengthSqr() > reach * reach)
				return false;

			const bool overFace = outBar.x > 0.0f && outBar.y > 0.0f && outBar.z > 0.0f;
			if (!overFace)
				return false;

			outNormal = outward;
			return true;
		}

		return false;

		//// Through the skin within the substep: where it crossed the plane, the particle and the triangle both
		//// moved linearly. A crossing within reach of the triangle there went through it, not past its side.
		//const float t = std::clamp(previousHeight / (previousHeight - height), 0.0f, 1.0f);

		//const Vector3 crossing = pPrevious + t * (p - pPrevious);
		//const Vector3 at = aPrevious + t * (a - aPrevious);
		//const Vector3 bt = bPrevious + t * (b - bPrevious);
		//const Vector3 ct = cPrevious + t * (c - cPrevious);

		//const Vector3 onTriangle = Math::ClosestPointOnTriangle(crossing, at, bt, ct, outBar);
		//if ((crossing - onTriangle).LengthSqr() > reach * reach)
		//	return false;

		//outNormal = outward;
		//return true;
	}
}