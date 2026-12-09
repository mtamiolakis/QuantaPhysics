#pragma once

#include <cfloat>
#include <cstdint>

namespace Quanta
{
	/**
	 * @brief One side of a joint's range: a stop the joint can't move past.
	 * @ingroup Joints
	 */
	struct JointLimit
	{
		bool enabled = false;		///< Whether the limit acts.
		float restitution = 0.0f;	///< How much the joint bounces off the limit, from 0 (no bounce) to 1.
		float limit = 0.0f;			///< The angle in radians, or the distance, where the stop is.
		float compliance = 0.0f;	///< The stop's inverse stiffness. 0 is a hard stop while higher values make it softer.
	};

	/**
	 * @brief The force and torque at which a joint reports a break. Never by default.
	 * @ingroup Joints
	 */
	struct JointBreakLimits
	{
		float force = FLT_MAX;		///< The force above which the joint reports a break.
		float torque = FLT_MAX;		///< The torque above which the joint reports a break.
	};

	/**
	 * @brief Drives a hinge or slider joint along its axis.
	 * @ingroup Joints
	 */
	struct JointMotor
	{
		/** @brief What the motor drives. */
		enum class Mode : uint8_t
		{
			Off,		///< No motor.
			Velocity,	///< Drives the joint at the target speed.
			Position	///< Drives the joint toward the target angle or position.
		};

		Mode mode = Mode::Off;		///< What the motor drives.
		float target = 0.0f;		///< The target speed (radians or distance per second), or the target angle (radians) or position.
		float maxForce = FLT_MAX;	///< The most force, or torque for a hinge, the motor applies. A weaker motor gives way under load.
		float compliance = 0.0f;	///< Position mode: the inverse stiffness. 0 holds the target exactly while higher values act like a spring, damped by the joint's `freeDamping`.
	};
}