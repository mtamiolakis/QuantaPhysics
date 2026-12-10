#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>
#include "Color.h"

namespace Quanta
{
	/**
	 * @brief Draws what PhysicsWorld::DebugDraw sends it. Implement it with your renderer.
	 *
	 * Positions are in world space.
	 * @ingroup Debugging
	 */
	class QUANTA_API DebugRenderer
	{
	public:
		virtual ~DebugRenderer() = default;

		/** @brief Draws a line from `a` to `b`. */
		virtual void DrawLine(const Math::Vector3& a, const Math::Vector3& b, Color color) = 0;

		/** @brief Draws a filled triangle, wound counter-clockwise seen from outside. */
		virtual void DrawTriangle(const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, Color color) = 0;
	};
}
