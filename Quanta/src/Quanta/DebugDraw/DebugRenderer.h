#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>
#include "Color.h"

namespace Quanta
{
	// Implemented by the app to draw the world's debug view.
	// Only DrawLine and DrawTriangle are required: the rest fall back to these two.
	// Override them to use the renderer's default, optimized shapes.
	class QUANTA_API DebugRenderer
	{
	public:
		virtual ~DebugRenderer() = default;

		// ------ Required ------
		virtual void DrawLine(const Math::Vector3& a, const Math::Vector3& b, Color color) = 0;
		virtual void DrawTriangle(const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, Color color) = 0;

		// ------ Optional, drawn with lines/triangles by default ------
		virtual void DrawPoint(const Math::Vector3& position, float size, Color color);
		virtual void DrawArrow(const Math::Vector3& from, const Math::Vector3& to, Color color);
		virtual void DrawTransform(const Math::Pose& pose, float size, Color x, Color y, Color z);

		virtual void DrawSphere(const Math::Vector3& center, float radius, Color color);
		virtual void DrawBox(const Math::Pose& pose, const Math::Vector3& halfExtents, Color color);
		virtual void DrawCapsule(const Math::Vector3& a, const Math::Vector3& b, float radius, Color color);
		virtual void DrawBounds(const Math::Bounds& bounds, Color color);

		// Text at a world position.
		virtual void DrawLabel(const Math::Vector3& position, const char* text, Color color) {}

	protected:
		static constexpr int kCircleSegments = 16;

		// A circle in the plane of the unit vectors u and v.
		void DrawCircle(const Math::Vector3& center, const Math::Vector3& u, const Math::Vector3& v, float radius, Color color);
	};
}