#pragma once

#include <float.h>
#include <stdint.h>

namespace Quanta
{
	struct JointLimit
	{
		bool enabled = false;
		float restitution = 0.0f;
		float limit = 0.0f;
		float compliance = 0.0f;	// The limit compliance.
	};

	// The force (N) and torque (N m) at which a joint reports a break. Never by default.
	struct JointBreakLimits
	{
		float force = FLT_MAX;
		float torque = FLT_MAX;
	};

	struct JointMotor
	{
		enum class Mode : uint8_t { Off, Velocity, Position };

		Mode mode = Mode::Off;
		float target = 0.0f;		// target velocity (rad/s or m/s) or target position (rad or m)
		float maxForce = FLT_MAX;	// the most force (or torque) the motor may apply: a weak motor gives way
		float compliance = 0.0f;	// Position mode: 0 holds exactly, higher acts like a spring toward the target
		float damping = 0.0f;		// The motor damping (Used in position mode)
	};
}