#pragma once

#include <cstdint>

namespace Quanta
{
	enum class JointType : uint16_t
	{
		DistanceRigidRigid,         // rigidbody to rigidbody, or to the world
		DistanceParticleRigid,      // particle to rigidbody, or to the world
		DistanceParticleParticle,
		FixedJoint,
		BallJoint,
		HingeJoint,
		SliderJoint
	};
}
