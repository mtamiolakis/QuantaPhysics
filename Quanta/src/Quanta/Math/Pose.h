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
	};
}