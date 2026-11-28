#include <qtpch.h>

#include "DebugRenderer.h"

#include <cmath>

namespace Quanta
{
	using Math::Vector3;

	namespace
	{
		// Two unit vectors perpendicular to the unit vector n and to each other.
		void Perpendiculars(const Vector3& n, Vector3& u, Vector3& v)
		{
			const Vector3 helper = std::abs(n.x) < 0.9f ? Vector3(1.0f, 0.0f, 0.0f) : Vector3(0.0f, 1.0f, 0.0f);
			u = Vector3::Cross(n, helper).Normalized();
			v = Vector3::Cross(n, u);
		}
	}

	void DebugRenderer::DrawCircle(const Vector3& center, const Vector3& u, const Vector3& v, float radius, Color color)
	{
		Vector3 previous = center + radius * u;
		for (int i = 1; i <= kCircleSegments; i++)
		{
			const float angle = 2.0f * Math::kPi * (float)i / (float)kCircleSegments;
			const Vector3 next = center + radius * (std::cos(angle) * u + std::sin(angle) * v);
			DrawLine(previous, next, color);
			previous = next;
		}
	}

	void DebugRenderer::DrawPoint(const Vector3& p, float size, Color color)
	{
		const float h = 0.5f * size;
		DrawLine(p - Vector3(h, 0.0f, 0.0f), p + Vector3(h, 0.0f, 0.0f), color);
		DrawLine(p - Vector3(0.0f, h, 0.0f), p + Vector3(0.0f, h, 0.0f), color);
		DrawLine(p - Vector3(0.0f, 0.0f, h), p + Vector3(0.0f, 0.0f, h), color);
	}

	void DebugRenderer::DrawArrow(const Vector3& from, const Vector3& to, Color color)
	{
		DrawLine(from, to, color);

		const Vector3 d = to - from;
		const float length = d.Length();
		if (length < 1e-6f)
			return;

		const Vector3 n = d / length;
		Vector3 u, v;
		Perpendiculars(n, u, v);

		// A head a fifth of the length, as four lines back from the tip.
		const float head = 0.2f * length;
		const Vector3 base = to - head * n;
		DrawLine(to, base + 0.4f * head * u, color);
		DrawLine(to, base - 0.4f * head * u, color);
		DrawLine(to, base + 0.4f * head * v, color);
		DrawLine(to, base - 0.4f * head * v, color);
	}

	void DebugRenderer::DrawTransform(const Math::Pose& pose, float size, Color x, Color y, Color z)
	{
		DrawLine(pose.position, pose.LocalToWorld(Vector3(size, 0.0f, 0.0f)), x);
		DrawLine(pose.position, pose.LocalToWorld(Vector3(0.0f, size, 0.0f)), y);
		DrawLine(pose.position, pose.LocalToWorld(Vector3(0.0f, 0.0f, size)), z);
	}

	void DebugRenderer::DrawSphere(const Vector3& center, float radius, Color color)
	{
		DrawCircle(center, Vector3(1.0f, 0.0f, 0.0f), Vector3(0.0f, 1.0f, 0.0f), radius, color);
		DrawCircle(center, Vector3(0.0f, 1.0f, 0.0f), Vector3(0.0f, 0.0f, 1.0f), radius, color);
		DrawCircle(center, Vector3(0.0f, 0.0f, 1.0f), Vector3(1.0f, 0.0f, 0.0f), radius, color);
	}

	void DebugRenderer::DrawBox(const Math::Pose& pose, const Vector3& h, Color color)
	{
		Vector3 corners[8];
		for (int i = 0; i < 8; i++)
			corners[i] = pose.LocalToWorld(Vector3((i & 1) ? h.x : -h.x, (i & 2) ? h.y : -h.y, (i & 4) ? h.z : -h.z));

		// The 12 edges join corners whose indices differ in one bit.
		for (int i = 0; i < 8; i++)
			for (int bit = 1; bit < 8; bit <<= 1)
				if ((i & bit) == 0)
					DrawLine(corners[i], corners[i | bit], color);
	}

	void DebugRenderer::DrawCapsule(const Vector3& a, const Vector3& b, float radius, Color color)
	{
		const Vector3 d = b - a;
		const float length = d.Length();
		if (length < 1e-6f)
		{
			DrawSphere(a, radius, color);
			return;
		}

		const Vector3 n = d / length;
		Vector3 u, v;
		Perpendiculars(n, u, v);

		// A ring at each end and four lines along the sides.
		DrawCircle(a, u, v, radius, color);
		DrawCircle(b, u, v, radius, color);
		DrawLine(a + radius * u, b + radius * u, color);
		DrawLine(a - radius * u, b - radius * u, color);
		DrawLine(a + radius * v, b + radius * v, color);
		DrawLine(a - radius * v, b - radius * v, color);

		// The caps: two half circles over each end, across u and across v.
		constexpr int kHalf = kCircleSegments / 2;
		const Vector3 sides[2] = { u, v };
		for (const Vector3& side : sides)
		{
			Vector3 previousA = a + radius * side;
			Vector3 previousB = b + radius * side;
			for (int i = 1; i <= kHalf; i++)
			{
				const float angle = Math::kPi * (float)i / (float)kHalf;
				const Vector3 across = (radius * std::cos(angle)) * side;
				const Vector3 out = (radius * std::sin(angle)) * n;

				const Vector3 nextA = a + across - out;
				const Vector3 nextB = b + across + out;
				DrawLine(previousA, nextA, color);
				DrawLine(previousB, nextB, color);
				previousA = nextA;
				previousB = nextB;
			}
		}
	}

	void DebugRenderer::DrawBounds(const Math::Bounds& bounds, Color color)
	{
		const Vector3 center = 0.5f * (bounds.min + bounds.max);
		const Vector3 halfExtents = 0.5f * (bounds.max - bounds.min);
		DrawBox(Math::Pose(center, Math::Quaternion::Identity()), halfExtents, color);
	}
}