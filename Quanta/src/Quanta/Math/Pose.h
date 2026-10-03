#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Vector3.h>
#include <Quanta/Math/Quaternion.h>

namespace Quanta::Math
{
	struct QUANTA_API Pose
	{
	public:
		Vector3 position;
		Quaternion rotation;

		Pose() :
			position(), rotation() {}

		Pose(const Vector3& pos, const Quaternion& rot) :
			position(pos), rotation(rot) {}

		static Pose Identity()
		{
			return Pose(Vector3::Zero(), Quaternion::Identity());
		}

		// Transforms a point from local space to world space.
		Vector3 TransformPoint(const Vector3& point) const
		{
			const Vector3 rotated = rotation.Rotate(point);
			return Vector3(rotated.x + position.x, rotated.y + position.y, rotated.z + position.z);
		}
	};
}