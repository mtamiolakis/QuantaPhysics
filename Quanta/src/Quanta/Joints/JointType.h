#pragma once

#include <cstdint>

namespace Quanta
{
	enum class JointType : uint16_t
	{
		LinkSoftWorld,
		LinkSoftSoft,
		LinkRigidWorld,
		LinkRigidRigid,
		LinkSoftRigid,
		FixedJoint,
		BallJoint,
		HingeJoint,
		SliderJoint
	};
}