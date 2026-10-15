#pragma once


#include <Quanta/Shapes/Sphere.h>
#include <Quanta/Shapes/Box.h>
#include <Quanta/Shapes/Capsule.h>

#include <Quanta/Collisions/NarrowPhase/Contact.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>

#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/Handles/ShapeHandle.h>

namespace Quanta
{
	// -------- Test Functions for testing collision between two shapes --------
	inline bool Test(const Sphere& a, const Math::Pose& poseA, const Sphere& b, const Math::Pose& poseB, ContactManifold& out)
	{
		using Math::Vector3;

		const Vector3 delta = poseB.position - poseA.position;
		const float distanceSqr = delta.LengthSqr();
		const float radiusSum = a.radius + b.radius;

		if (distanceSqr > radiusSum * radiusSum)
			return false;

		const float distance = std::sqrt(distanceSqr);

		// Centers on top of each other: any direction works.
		out.normal = distance > 1e-6f ? delta / distance : Vector3(0.0f, 1.0f, 0.0f);

		// Midway between the two surfaces.
		out.points[0].point = poseA.position + (a.radius - 0.5f * (radiusSum - distance)) * out.normal;
		out.points[0].depth = radiusSum - distance;
		out.pointCount = 1;

		return true;
	}

	inline bool Test(const Sphere& a, const Math::Pose& poseA, const Capsule& b, const Math::Pose& poseB, ContactManifold& out)
	{
		// Find the closest point between the sphere center and the line segment of the capsule.
		using Math::Vector3;

		// The capsule's inner segment, in world space.
		const Vector3 segmentStart = poseB.LocalToWorld(Vector3(0.0f, -b.halfHeight, 0.0f));
		const Vector3 segmentEnd = poseB.LocalToWorld(Vector3(0.0f, b.halfHeight, 0.0f));

		// Find the closest point between the sphere center and the line segment of the capsule.
		// A capsule is a sphere swept along its segment, so from here on it is sphere against sphere.
		const Vector3 closest = Math::ClosestPointOnLineSegment(poseA.position, segmentStart, segmentEnd);

		const Vector3 delta = closest - poseA.position;
		const float distanceSqr = delta.LengthSqr();
		const float radiusSum = a.radius + b.radius;

		if (distanceSqr > radiusSum * radiusSum)
			return false;

		const float distance = std::sqrt(distanceSqr);

		// The sphere's center is on the capsule's axis: any direction at a right angle to the axis works.
		out.normal = distance > 1e-6f ? delta / distance : poseB.rotation.Rotate(Vector3(1.0f, 0.0f, 0.0f));

		// Midway between the two surfaces.
		out.points[0].point = poseA.position + (a.radius - 0.5f * (radiusSum - distance)) * out.normal;
		out.points[0].depth = radiusSum - distance;
		out.pointCount = 1;

		return true;
	}

	inline bool Test(const Sphere& a, const Math::Pose& poseA, const Box& b, const Math::Pose& poseB, ContactManifold& out)
	{
		using Math::Vector3;

		// Convert the point in the local space of the box.
		const Vector3 localPoint = poseB.WorldToLocal(poseA.position);

		// Find the closest local point to our sphere
		Vector3 closest(
			std::clamp(localPoint.x, -b.extents.x, b.extents.x),
			std::clamp(localPoint.y, -b.extents.y, b.extents.y),
			std::clamp(localPoint.z, -b.extents.z, b.extents.z));

		const Vector3 delta = localPoint - closest;
		const float distanceSqr = delta.LengthSqr();
		if (distanceSqr > a.radius * a.radius)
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
			const float toFaceX = b.extents.x - std::abs(localPoint.x);
			const float toFaceY = b.extents.y - std::abs(localPoint.y);
			const float toFaceZ = b.extents.z - std::abs(localPoint.z);

			if (toFaceX <= toFaceY && toFaceX <= toFaceZ)
			{
				outward = Vector3(localPoint.x >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f);
				closest.x = outward.x * b.extents.x;
				distance = -toFaceX;
			}
			else if (toFaceY <= toFaceZ)
			{
				outward = Vector3(0.0f, localPoint.y >= 0.0f ? 1.0f : -1.0f, 0.0f);
				closest.y = outward.y * b.extents.y;
				distance = -toFaceY;
			}
			else
			{
				outward = Vector3(0.0f, 0.0f, localPoint.z >= 0.0f ? 1.0f : -1.0f);
				closest.z = outward.z * b.extents.z;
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
		out.pointCount = 1;

		return true;
	}

	inline bool Test(const Box& a, const Math::Pose& poseA, const Box& b, const Math::Pose& poseB, ContactManifold& out);
	inline bool Test(const Box& a, const Math::Pose& poseA, const Capsule& b, const Math::Pose& poseB, ContactManifold& out);
	inline bool Test(const Capsule& a, const Math::Pose& poseA, const Capsule& b, const Math::Pose& poseB, ContactManifold& out);


	// Turns a test written for two concrete shape types into the table's signature:
	// it looks up the two shapes, then calls the test.
	template <typename A, typename B, bool (*Test)(const A&, const Math::Pose&, const B&, const Math::Pose&, ContactManifold&)>
	bool TestShapes(const ShapeCollection& shapes, ShapeHandle a, const Math::Pose& poseA, ShapeHandle b, const Math::Pose& poseB, ContactManifold& out)
	{
		return Test(shapes.Get<A>(a), poseA, shapes.Get<B>(b), poseB, out);
	}
}