#pragma once

#include <cstdint>

namespace Quanta
{
	/** @brief The type of a joint. Distance joints have one type for each kind of ends. */
	enum class JointType : uint16_t
	{
		DistanceRigidRigid,			///< A distance joint from a rigidbody to a rigidbody or the world.
		DistanceParticleRigid,		///< A distance joint from a particle to a rigidbody or the world.
		DistanceParticleParticle,	///< A distance joint between two particles.
		FixedJoint,					///< A fixed joint.
		BallJoint,					///< A ball joint.
		HingeJoint,					///< A hinge joint.
		SliderJoint					///< A slider joint.
	};
}
