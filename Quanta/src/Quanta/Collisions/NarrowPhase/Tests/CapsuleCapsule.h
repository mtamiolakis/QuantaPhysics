#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/Capsule.h>

namespace Quanta
{
	// -------- Capsule - Capsule --------
	// Two capsules are two segments with radii around them: the closest points of the segments decide the contact,
	// like two spheres there. Nearly parallel capsules get a point at each end of their overlap, so one lying on the other doesn't rock.
	inline bool Test(const Capsule& a, const Math::Pose& poseA, const Capsule& b, const Math::Pose& poseB, float margin, ContactManifold& out)
	{
		using Math::Vector3;

		out.pointCount = 0;

		// Each segment as its center and half of it: one rotation per capsule.
		const Vector3 halfA = poseA.rotation.Rotate(Vector3(0.0f, a.halfHeight, 0.0f));
		const Vector3 halfB = poseB.rotation.Rotate(Vector3(0.0f, b.halfHeight, 0.0f));

		const Vector3 a0 = poseA.position - halfA;
		const Vector3 a1 = poseA.position + halfA;
		const Vector3 b0 = poseB.position - halfB;
		const Vector3 b1 = poseB.position + halfB;

		// The closest points of the two segments.
		float s, t;
		Vector3 closestA, closestB;
		const float distanceSqr = Math::ClosestPointsOfLineSegments(a0, a1, b0, b1, s, t, closestA, closestB);

		const float radiusSum = a.radius + b.radius;
		if (distanceSqr > (radiusSum+margin) * (radiusSum+margin))
			return false;

		const float distance = std::sqrt(distanceSqr);

		// The segments touch: any direction at a right angle to A's axis works.
		if (distance > 1e-6f)
		{
			out.normal = (closestB - closestA) / distance;
		}
		else
		{
			const Vector3 side = Vector3::Cross(halfA, std::abs(halfA.x) < 0.57f * halfA.Length() ? Vector3(1, 0, 0) : Vector3(0, 1, 0));
			const float sideLength = side.Length();
			out.normal = sideLength > 1e-9f ? side / sideLength : poseA.rotation.Rotate(Vector3(1, 0, 0));
		}

		// Nearly parallel (within about 2.5 degrees): a point at each end of the part where they overlap.
		const float halfLengthA = a.halfHeight;
		const float halfLengthB = b.halfHeight;
		const float alignment = Vector3::Dot(halfA, halfB);

		if (halfLengthA > 1e-6f && halfLengthB > 1e-6f && std::abs(alignment) > 0.999f * halfLengthA * halfLengthB)
		{
			// Along A's axis, measured from A's center: where B's ends are, and the part both cover.
			const Vector3 axisA = halfA / halfLengthA;
			const float centerB = Vector3::Dot(poseB.position - poseA.position, axisA);
			const float reachB = std::abs(Vector3::Dot(halfB, axisA));

			const float from = std::max(-halfLengthA, centerB - reachB);
			const float to = std::min(halfLengthA, centerB + reachB);

			if (to - from > 1e-4f)
			{
				const Vector3 directionB = b1 - b0;
				const float lengthSqrB = directionB.LengthSqr();
				const float ends[2] = { from, to };

				for (int i = 0; i < 2; i++)
				{
					// The point of A's axis at this end, and the point of B's axis nearest to it.
					const Vector3 onAxisA = poseA.position + ends[i] * axisA;
					const float tb = std::clamp(Vector3::Dot(onAxisA - b0, directionB) / lengthSqrB, 0.0f, 1.0f);
					const Vector3 onAxisB = b0 + tb * directionB;

					const Vector3 onA = onAxisA + a.radius * out.normal;
					const Vector3 onB = onAxisB - b.radius * out.normal;

					// Only where they really overlap.
					const float depth = Vector3::Dot(onA - onB, out.normal);
					if (depth >= -margin)
					{
						ContactManifoldPoint& point = out.points[out.pointCount++];
						point.point = 0.5f * (onA + onB);
						point.depth = depth;
						point.featureId = (uint16_t)(1 + i);
					}
				}

				if (out.pointCount > 0)
					return true;
			}
		}

		// One point, at the closest points of the two surfaces.
		ContactManifoldPoint& point = out.points[out.pointCount++];
		point.point = 0.5f * ((closestA + a.radius * out.normal) + (closestB - b.radius * out.normal));
		point.depth = radiusSum - distance;
		point.featureId = 0u;

		return true;
	}
}