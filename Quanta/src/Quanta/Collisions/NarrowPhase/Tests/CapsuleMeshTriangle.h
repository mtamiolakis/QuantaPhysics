#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/NarrowPhase/Tests/TriangleFeature.h>
#include <Quanta/Shapes/Capsule.h>

#include <algorithm>

namespace Quanta
{
	inline bool TestMeshTriangle(const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, const Math::Vector3& faceNormal,
		const Capsule& capsule, const Math::Pose& pose, float margin, ContactManifold& out)
	{
		using Math::Vector3;

		out.pointCount = 0;

		const Vector3 half = pose.rotation.Rotate(Vector3(0.0f, capsule.halfHeight, 0.0f));
		const Vector3 p0 = pose.position - half;
		const Vector3 p1 = pose.position + half;

		const Vector3 onSegment = ClosestPointOfSegmentToTriangle(p0, p1, a, b, c);
		if (Vector3::Dot(onSegment - a, faceNormal) < 0.0f)
			return false;

		Vector3 bar;
		const Vector3 onTriangle = Math::ClosestPointOnTriangle(onSegment, a, b, c, bar);

		const Vector3 delta = onSegment - onTriangle;
		const float distance = delta.Length();
		const float reach = capsule.radius + margin;
		if (distance > reach)
			return false;

		float t0 = 0.0f;
		float t1 = 1.0f;
		const Vector3 corners[3] = { a, b, c };

		for (int e = 0; e < 3 && t0 <= t1; e++)
		{
			const Vector3& v0 = corners[e];
			const Vector3 inward = Vector3::Cross(faceNormal, corners[(e + 1) % 3] - v0);

			const float d0 = Vector3::Dot(p0 - v0, inward);
			const float d1 = Vector3::Dot(p1 - v0, inward);

			if (d0 < 0.0f && d1 < 0.0f)
				t0 = 1.0f, t1 = 0.0f;
			else if (d0 < 0.0f)
				t0 = std::max(t0, d0 / (d0 - d1));
			else if (d1 < 0.0f)
				t1 = std::min(t1, d0 / (d0 - d1));
		}

		if (t0 <= t1)
		{
			const float clippedLength = (t1 - t0) * (p1 - p0).Length();
			const int endCount = clippedLength > 1e-4f ? 2 : 1;
			const float ts[2] = { t0, t1 };

			for (int k = 0; k < endCount; k++)
			{
				const Vector3 axisPoint = p0 + ts[k] * (p1 - p0);
				const float height = Vector3::Dot(axisPoint - a, faceNormal);
				if (height > reach)
					continue;

				const Vector3 onFace = axisPoint - height * faceNormal;

				Vector3 faceBar;
				Math::ClosestPointOnTriangle(onFace, a, b, c, faceBar);

				ContactManifoldPoint& point = out.points[out.pointCount++];
				point.point = onFace + (0.5f * (height - capsule.radius)) * faceNormal;
				point.depth = capsule.radius - height;
				point.featureId = (uint16_t)(TriangleFeature::FromBarycentric(faceBar) | (k << 3)); // Shape feature is shifted 3 bits.
			}

			if (out.pointCount > 0)
			{
				out.normal = faceNormal;
				return true;
			}
		}

		out.normal = distance > 1e-6f ? delta / distance : faceNormal;

		ContactManifoldPoint& point = out.points[0];
		point.point = 0.5f * (onTriangle + onSegment - capsule.radius * out.normal);
		point.depth = capsule.radius - distance;
		point.featureId = TriangleFeature::FromBarycentric(bar);
		out.pointCount = 1;

		return true;
	}
}