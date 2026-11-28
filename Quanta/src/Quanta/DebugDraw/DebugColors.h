#pragma once

#include "Color.h"

#include <cstdint>

namespace Quanta
{
	// The colors the debug view draws with
	struct DebugColors
	{
		static constexpr int kMaxCategories = 16;

		// Shapes, by owner state
		Color staticBody = Color(128, 128, 128);
		Color kinematicBody = Color(80, 160, 255);
		Color awakeBody = Color(255, 170, 60);
		Color sleepingBody = Color(110, 90, 70);
		Color sleepCandidate = Color(200, 140, 90);
		Color trigger = Color(60, 220, 120, 160);
		Color softbody = Color(220, 80, 220);

		// Heat maps (speed, mass): cold at the low end, hot at the high end
		Color heatCold = Color(40, 80, 255);
		Color heatHot = Color(255, 40, 40);

		// Per index colors (island, body, layer, material, constraint colour). categoryCount 0: generated hues.
		Color categories[kMaxCategories] = {};
		int categoryCount = 0;

		// Overlays
		Color bounds = Color(255, 255, 0, 160);
		Color contactPoint = Color(255, 40, 40);
		Color contactNormal = Color(255, 255, 255);
		Color contactImpulse = Color(255, 200, 0);
		Color velocity = Color(0, 255, 255);
		Color joint = Color(120, 255, 120);
		Color jointLimit = Color(255, 120, 120);
		Color softParticle = Color(255, 255, 255);
		Color softConstraint = Color(160, 160, 255);

		Color axisX = Color(255, 60, 60);
		Color axisY = Color(60, 255, 60);
		Color axisZ = Color(60, 60, 255);

		static DebugColors Default() { return DebugColors(); }

		// The color for an index in the per index modes.
		Color Category(uint32_t index) const
		{
			return categoryCount > 0 ? categories[index % (uint32_t)categoryCount] : Color::FromIndex(index);
		}

		// The heat map color for 't' in 0 - 1, clamped.
		Color Heat(float t) const
		{
			return Color::Lerp(heatCold, heatHot, t < 0.0f ? 0.0f : t > 1.0f ? 1.0f : t);
		}
	};
}