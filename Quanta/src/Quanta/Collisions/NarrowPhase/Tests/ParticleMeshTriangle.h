#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Tests/TriangleFeature.h>

namespace Quanta
{
	inline bool TestParticleMeshTriangle(const Math::Vector3& p, const Math::Vector3& pPrevious, float radius,
		const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, const Math::Vector3& faceNormal, float margin,
		Math::Vector3& outPoint, Math::Vector3& outNormal, uint16_t& outFeature)
	{
		using Math::Vector3;

		Vector3 bar;
		outPoint = Math::ClosestPointOnTriangle(p, a, b, c, bar);
		outFeature = TriangleFeature::FromBarycentric(bar);

		const float height = Vector3::Dot(p - a, faceNormal);

		if (height >= 0.0f)
		{
			const Vector3 delta = p - outPoint;
			const float distance = delta.Length();
			if (distance > radius + margin)
				return false;

			outNormal = distance > 1e-6f ? delta / distance : faceNormal;
			return true;
		}

		if (Vector3::Dot(pPrevious - a, faceNormal) < 0.0f || outFeature != TriangleFeature::Face)
			return false;

		outNormal = faceNormal;   // The point is its projection onto the face
		return true;
	}
}