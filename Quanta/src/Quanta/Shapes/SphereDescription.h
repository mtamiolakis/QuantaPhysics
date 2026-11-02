#pragma once

#include <Quanta/Shapes/ShapeType.h>

namespace Quanta
{
	struct SphereDescription
	{
		static constexpr ShapeType Type = ShapeType::Sphere;

		float radius;

		// Default unit sphere (0.5f radius)
		SphereDescription()
			: radius(0.5f)
		{}

		SphereDescription(float radius)
			: radius(radius)
		{}
	};
}