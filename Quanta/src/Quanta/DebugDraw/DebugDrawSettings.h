#pragma once

#include "DebugColors.h"

#include <cstdint>

namespace Quanta
{
	/**
	 * @brief What PhysicsWorld::DebugDraw shows, and how it colors it.
	 * @ingroup Debugging
	 */
	enum class DebugView : uint8_t
	{
		Colliders,          ///< The colliders, colored by kind: dynamic, static, kinematic, trigger or softbody.
		Activity,           ///< The bodies, colored by whether they're awake, about to sleep, or asleep.
		Velocity,           ///< The bodies and particles, colored by speed up to DebugDrawSettings::maxSpeed.
		Mass,               ///< The bodies and particles, colored by mass up to DebugDrawSettings::maxMass.
		Bounds,             ///< The colliders, with their broad phase bounds on top.
		Material,           ///< The colliders, with a color per surface material.
		SoftbodyMaterial,   ///< The softbody constraints, with a color per soft material.
		Layer,              ///< The colliders, with a color per collision layer.
		Body,				///< The colliders, with a color per body.
		Joints				///< The joints: their anchors, axes, limits and motors.
	};

	/**
	 * @brief Settings for PhysicsWorld::DebugDraw.
	 * @ingroup Debugging
	 */
	struct DebugDrawSettings
	{
		DebugView view = DebugView::Colliders;	///< What to draw.
		DebugColors colors;						///< The colors.

		float maxSpeed = 10.0f;     ///< The speed drawn in the hottest color, in the Velocity view.
		float maxMass = 10.0f;      ///< The mass drawn in the hottest color, in the Mass view.
		float jointSize = 0.3f;     ///< The radius of the joint limit arcs and the length of the joint axes.
	};
}
