#pragma once

#include <Quanta.h>

#include <raylib.h>

#include <algorithm>

namespace QuantaRenderer
{
	// Draws the physics world's debug view with raylib, triangles shaded by a fixed light. Use inside BeginMode3D.
	class RaylibDebugRenderer final : public Quanta::DebugRenderer
	{
	public:
		void DrawLine(const Quanta::Math::Vector3& a, const Quanta::Math::Vector3& b, Quanta::Color color) override
		{
			DrawLine3D(ToRaylib(a), ToRaylib(b), ToRaylib(color));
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
		static inline const Quanta::Math::Vector3 kToLight = Quanta::Math::Vector3(0.4f, 1.0f, 0.6f).Normalized();

		static float Shade(float light) { return 0.4f + 0.6f * std::max(light, 0.0f); }

		static ::Vector3 ToRaylib(const Quanta::Math::Vector3& v) { return { v.x, v.y, v.z }; }
		static ::Color ToRaylib(Quanta::Color c) { return { c.r, c.g, c.b, c.a }; }
	};
}
