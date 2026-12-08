#pragma once

#include "Color.h"

#include <cstdint>

namespace Quanta
{
	struct DebugColors
	{
		static constexpr int kMaxCategories = 16;

		Color dynamicBody = Color(255, 170, 60);
		Color staticBody = Color(128, 128, 128);
		Color kinematicBody = Color(80, 160, 255);
		Color trigger = Color(60, 220, 120);
		Color softbody = Color(220, 80, 220);
		Color bounds = Color(255, 255, 0);

		Color awake = Color(255, 170, 60);
		Color sleepCandidate = Color(230, 220, 80);
		Color sleeping = Color(90, 110, 160);

		Color cold = Color(40, 80, 255);
		Color hot = Color(255, 40, 40);

		Color neutral = Color(110, 110, 110);

		Color jointLink = Color(255, 255, 255);
		Color jointAxis = Color(60, 200, 255);
		Color jointLimit = Color(255, 140, 40);
		Color jointCurrent = Color(80, 230, 120);
		Color jointMotor = Color(230, 60, 230);

		// Per index colors. categoryCount 0: generated hues.
		Color categories[kMaxCategories] = {};
		int categoryCount = 0;

		Color Category(uint32_t index) const
		{
			return categoryCount > 0 ? categories[index % (uint32_t)categoryCount] : Color::FromIndex(index);
		}

		// From cold at t = 0 to hot at t = 1, clamped.
		Color Heat(float t) const
		{
			return Color::Lerp(cold, hot, t < 0.0f ? 0.0f : t > 1.0f ? 1.0f : t);
		}
	};
}
