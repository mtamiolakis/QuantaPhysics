#pragma once

#include <Quanta/Math/Math.h>

namespace Quanta
{
	struct InertiaTensor
	{
		Math::Vector3 inertiaTensor;
		Math::Quaternion inertiaTensorRotation;
	};
}