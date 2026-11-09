#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/Sphere.h>
#include <Quanta/Shapes/Box.h>

namespace Quanta
{
	inline bool Test(const Sphere& a, const Math::Pose& poseA, const Box& b, const Math::Pose& poseB, float margin, ContactManifold& out)
	{
		using Math::Vector3;

		// Convert the point in the local space of the box.
		const Vector3 localPoint = poseB.WorldToLocal(poseA.position);

		// Find the closest local point to our sphere
		Vector3 closest(
			std::clamp(localPoint.x, -b.halfExtents.x, b.halfExtents.x),
			std::clamp(localPoint.y, -b.halfExtents.y, b.halfExtents.y),
			std::clamp(localPoint.z, -b.halfExtents.z, b.halfExtents.z));

		const Vector3 delta = localPoint - closest;
		const float distanceSqr = delta.LengthSqr();
		if (distanceSqr > (a.radius + margin) * (a.radius + margin))
			return false;

		// Collides

		Vector3 outward;        // From the box's surface towards the sphere's center, in the box's local space
		float distance;         // From the box's surface to the sphere's center. Negative when the center is inside the box

		if (distanceSqr > 1e-12f)
		{
			// The center is outside the box: the clamped point is the closest point of its surface.
			distance = std::sqrt(distanceSqr);
			outward = delta / distance;
		}
		else
		{
			// The center is inside the box: clamping changed nothing. Push it out through the nearest face.
			const float toFaceX = b.halfExtents.x - std::abs(localPoint.x);
			const float toFaceY = b.halfExtents.y - std::abs(localPoint.y);
			const float toFaceZ = b.halfExtents.z - std::abs(localPoint.z);

			if (toFaceX <= toFaceY && toFaceX <= toFaceZ)
			{
				outward = Vector3(localPoint.x >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f);
				closest.x = outward.x * b.halfExtents.x;
				distance = -toFaceX;
			}
			else if (toFaceY <= toFaceZ)
			{
				outward = Vector3(0.0f, localPoint.y >= 0.0f ? 1.0f : -1.0f, 0.0f);
				closest.y = outward.y * b.halfExtents.y;
				distance = -toFaceY;
			}
			else
			{
				outward = Vector3(0.0f, 0.0f, localPoint.z >= 0.0f ? 1.0f : -1.0f);
				closest.z = outward.z * b.halfExtents.z;
				distance = -toFaceZ;
			}
		}

		// Convert closest point to world space
		closest = poseB.LocalToWorld(closest);

		// The normal goes from the sphere (A) towards the box (B): against the outward direction.
		const Vector3 outwardWorld = poseB.rotation.Rotate(outward);

		out.normal = -outwardWorld;

		// Midway between the sphere's surface (radius back from the center) and the box's surface (distance back from it).
		out.points[0].point = poseA.position - (0.5f * (a.radius + distance)) * outwardWorld;
		out.points[0].depth = a.radius - distance;
		out.points[0].featureId = 0;
		out.pointCount = 1;

		return true;
	}
}