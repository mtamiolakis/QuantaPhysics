#pragma once

#include <Quanta/Shapes/ShapeType.h>

namespace Quanta
{
	struct CapsuleDescription
	{
		static constexpr ShapeType Type = ShapeType::Capsule;

		float radius;
		float height;

		// Unit capsule (0.5m radius, 1.0m height)
		CapsuleDescription()
			: radius(0.5f), height(1.0f)
		{}

		CapsuleDescription(float radius, float height)
			: radius(radius), height(height)
		{}
	};
}