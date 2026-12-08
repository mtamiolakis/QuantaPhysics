#pragma once

#include "DebugColors.h"

#include <cstdint>

namespace Quanta
{
	enum class DebugView : uint8_t
	{
		Colliders,          // Dynamic, static, kinematic, trigger and softbody colliders
		Activity,           // Awake, sleep candidate and sleeping bodies
		Velocity,           // Bodies and particles by speed, up to maxSpeed
		Mass,               // Bodies and particles by mass, up to maxMass
		Bounds,             // Colliders, with the broad phase bounds on top
		Material,           // A color per surface material
		SoftbodyMaterial,   // Softbody constraints, a color per soft material
		Layer,              // A color per collision layer
		Body,				// A color per body
		Joints				// Joints
	};

	struct DebugDrawSettings
	{
		DebugView view = DebugView::Colliders;
		DebugColors colors;

		float maxSpeed = 10.0f;     // m/s, the hottest color in the Velocity view
		float maxMass = 10.0f;      // kg, the hottest color in the Mass view
		float jointSize = 0.3f;     // m, the radius of joint limit arcs and the length of joint axes
	};
}
