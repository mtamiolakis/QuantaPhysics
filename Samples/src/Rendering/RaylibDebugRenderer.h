#pragma once

#include <Quanta.h>

#include <raylib.h>
#include <rlgl.h>

#include <algorithm>
#include <vector>

namespace QuantaRenderer
{
	// Draws the physics world's debug view with raylib, triangles shaded by a fixed light. Use inside BeginMode3D.
	class RaylibDebugRenderer final : public Quanta::DebugRenderer
	{
	public:
		void DrawLine(const Quanta::Math::Vector3& a, const Quanta::Math::Vector3& b, Quanta::Color color) override
		{
			if (linesOnTop)
				queuedLines.push_back({ a, b, color });
			else
				DrawLine3D(ToRaylib(a), ToRaylib(b), ToRaylib(color));
		}

		// Lines are queued and drawn by FlushLinesOnTop without the depth test, so they show through the colliders.
		void SetLinesOnTop(bool onTop) { linesOnTop = onTop; }

		// Draws the queued lines over everything drawn so far. Call inside BeginMode3D, after the world's DebugDraw.
		void FlushLinesOnTop()
		{
			if (queuedLines.empty())
				return;

			rlDrawRenderBatchActive();   // The triangles drawn so far keep the depth test
			rlDisableDepthTest();

			for (const QueuedLine& line : queuedLines)
				DrawLine3D(ToRaylib(line.a), ToRaylib(line.b), ToRaylib(line.color));

			rlDrawRenderBatchActive();
			rlEnableDepthTest();
			queuedLines.clear();
		}

		void DrawTriangle(const Quanta::Math::Vector3& a, const Quanta::Math::Vector3& b, const Quanta::Math::Vector3& c, Quanta::Color color) override
		{
			const Quanta::Math::Vector3 normal = Quanta::Math::Vector3::Cross(b - a, c - a);
			const float length = normal.Length();
			const float light = length > 0.0f ? Quanta::Math::Vector3::Dot(normal, kToLight) / length : 0.0f;

			// Both windings: raylib culls back faces.
			DrawTriangle3D(ToRaylib(a), ToRaylib(b), ToRaylib(c), ToRaylib(color.Scaled(Shade(light))));
			DrawTriangle3D(ToRaylib(a), ToRaylib(c), ToRaylib(b), ToRaylib(color.Scaled(Shade(-light))));
		}

	private:
		struct QueuedLine
		{
			Quanta::Math::Vector3 a, b;
			Quanta::Color color;
		};

		std::vector<QueuedLine> queuedLines;
		bool linesOnTop = false;

		static inline const Quanta::Math::Vector3 kToLight = Quanta::Math::Vector3(0.4f, 1.0f, 0.6f).Normalized();

		static float Shade(float light) { return 0.4f + 0.6f * std::max(light, 0.0f); }

		static ::Vector3 ToRaylib(const Quanta::Math::Vector3& v) { return { v.x, v.y, v.z }; }
		static ::Color ToRaylib(Quanta::Color c) { return { c.r, c.g, c.b, c.a }; }
	};
}
