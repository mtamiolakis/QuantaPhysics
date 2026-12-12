#pragma once

#include "Color.h"

#include <cstdint>

namespace Quanta
{
	/**
	 * @brief The colors of the debug views. Part of DebugDrawSettings.
	 * @ingroup Debugging
	 */
	struct DebugColors
	{
		static constexpr int kMaxCategories = 16;	///< The most colors `categories` can hold.

		Color dynamicBody = Color(255, 170, 60);	///< Dynamic rigidbodies, in the Colliders and Bounds views.
		Color staticBody = Color(128, 128, 128);	///< Static colliders, in every view that colors bodies.
		Color kinematicBody = Color(80, 160, 255);	///< Kinematic rigidbodies, in the Colliders and Bounds views.
		Color trigger = Color(60, 220, 120);		///< Triggers, in the Colliders and Bounds views.
		Color softbody = Color(220, 80, 220);		///< Softbodies, in the Colliders and Bounds views.
		Color bounds = Color(255, 255, 0);			///< The broad phase bounds, in the Bounds view.

		Color awake = Color(255, 170, 60);			///< Awake bodies, in the Activity view.
		Color sleepCandidate = Color(230, 220, 80);	///< Bodies slow enough to fall asleep soon, in the Activity view.
		Color sleeping = Color(90, 110, 160);		///< Sleeping bodies, in the Activity view.

		Color cold = Color(40, 80, 255);			///< The low end of the Velocity and Mass views.
		Color hot = Color(255, 40, 40);				///< The high end of the Velocity and Mass views.

		Color neutral = Color(110, 110, 110);		///< The colliders behind what the SoftbodyMaterial and Joints views show.

		Color jointLink = Color(255, 255, 255);		///< The lines from the bodies to the joint's anchors.
		Color jointAxis = Color(60, 200, 255);		///< The joint's axes.
		Color jointLimit = Color(255, 140, 40);		///< The joint's limits.
		Color jointCurrent = Color(80, 230, 120);	///< The joint's current angle or position.
		Color jointMotor = Color(230, 60, 230);		///< The target of a position motor.

		Color categories[kMaxCategories] = {};		///< The colors for views with a color per item, like Material, Layer and Body.
		int categoryCount = 0;						///< How many of `categories` to use. 0 generates colors instead.

		/** @brief Gets the color for an item in views with a color per item: from `categories`, or generated if there are none. */
		Color Category(uint32_t index) const
		{
			return categoryCount > 0 ? categories[index % (uint32_t)categoryCount] : Color::FromIndex(index);
		}

		/** @brief Blends from `cold` at `t` = 0 to `hot` at `t` = 1, clamped. */
		Color Heat(float t) const
		{
			return Color::Lerp(cold, hot, t < 0.0f ? 0.0f : t > 1.0f ? 1.0f : t);
		}
	};
}
