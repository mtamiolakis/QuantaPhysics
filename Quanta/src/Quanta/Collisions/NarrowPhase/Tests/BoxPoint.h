#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/Box.h>

namespace Quanta
{
	inline bool Test(const Box& box, const Math::Pose& pose, const Math::Vector3& p, float radius, float margin, ContactPoint& out)
	{
		using Math::Vector3;

		// In the box's space, where it is axis aligned around the origin.
		const Vector3 local = pose.WorldToLocal(p);
		const Vector3& e = box.halfExtents;
		const Vector3 clamped(std::clamp(local.x, -e.x, e.x), std::clamp(local.y, -e.y, e.y), std::clamp(local.z, -e.z, e.z));

		const Vector3 outside = local - clamped;
		const float distance = outside.Length();

		if (distance > 1e-6f)
		{
			// Outside: the closest point of the box is the clamped one.
			if (distance > radius + margin)
				return false;

			out.normal = pose.rotation.Rotate(outside / distance);
			out.point = pose.LocalToWorld(clamped);
			out.depth = radius - distance;
			return true;
		}

		// Inside: out through the nearest face.
		const float toFace[3] = { e.x - std::abs(local.x), e.y - std::abs(local.y), e.z - std::abs(local.z) };
		int axis = 0;
		if (toFace[1] < toFace[axis]) axis = 1;
		if (toFace[2] < toFace[axis]) axis = 2;

		const float coordinate = axis == 0 ? local.x : (axis == 1 ? local.y : local.z);
		const float side = coordinate >= 0.0f ? 1.0f : -1.0f;

		Vector3 localNormal = Vector3::Zero();
		Vector3 onFace = local;
		if (axis == 0) { localNormal.x = side; onFace.x = side * e.x; }
		if (axis == 1) { localNormal.y = side; onFace.y = side * e.y; }
		if (axis == 2) { localNormal.z = side; onFace.z = side * e.z; }

		out.normal = pose.rotation.Rotate(localNormal);
		out.point = pose.LocalToWorld(onFace);
		out.depth = radius + toFace[axis];
		return true;
	}
}