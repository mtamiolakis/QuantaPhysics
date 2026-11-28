#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>
#include "Color.h"

namespace Quanta
{
	// Implemented by the app to draw the world's debug view. Triangles are wound counter-clockwise seen from outside.
	class QUANTA_API DebugRenderer
	{
	public:
		virtual ~DebugRenderer() = default;

		virtual void DrawLine(const Math::Vector3& a, const Math::Vector3& b, Color color) = 0;
		virtual void DrawTriangle(const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, Color color) = 0;
	};
}
