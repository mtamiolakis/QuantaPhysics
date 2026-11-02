#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Shapes/ShapeType.h>

namespace Quanta
{
	struct BoxDescription
	{
		static constexpr ShapeType Type = ShapeType::Box;

		Math::Vector3 extents;

		// Default 1x1x1 cube
		BoxDescription()
			: extents(Math::Vector3::FromNumber(1.0f))
		{}

		BoxDescription(const Math::Vector3& size)
			: extents(size)
		{}

		BoxDescription(float x, float y, float z)
			: extents(x, y, z)
		{}
	};
}