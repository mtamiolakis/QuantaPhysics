#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Diagnostics/Assert.h>

#include <Quanta/Shapes/Sphere.h>
#include <Quanta/Shapes/Box.h>
#include <Quanta/Shapes/Capsule.h>
#include <Quanta/Shapes/ConvexHull.h>

namespace Quanta
{
	// A convex shape for GJK: the hull of some points, grown by a radius. 
	// Small shapes keep their points inline, so a proxy copies safely.
	struct ShapeProxy
	{
		static constexpr int kInlineCount = 8;

		const Math::Vector3* external = nullptr;   // Points owned by a shape, or null to use the inline ones
		Math::Vector3 inlinePoints[kInlineCount];
		int count = 0;
		float radius = 0.0f;

		const Math::Vector3* Points() const { return external != nullptr ? external : inlinePoints; }

		// The point furthest along a direction in the proxy's space.
		// TODO: hill climb over the hull's edges for large hulls if we detect spikes in the profiler.
		int Support(const Math::Vector3& direction) const
		{
			const Math::Vector3* points = Points();

			int best = 0;
			float bestDot = Math::Vector3::Dot(points[0], direction);

			for (int i = 1; i < count; i++)
			{
				const float d = Math::Vector3::Dot(points[i], direction);
				if (d > bestDot)
				{
					bestDot = d;
					best = i;
				}
			}

			return best;
		}

		// Copies up to kInlineCount points.
		static ShapeProxy FromInline(const Math::Vector3* points, int count, float radius)
		{
			QT_ASSERT(count >= 1 && count <= kInlineCount, "An inline shape proxy holds 1 to 8 points");

			ShapeProxy proxy;
			for (int i = 0; i < count; i++)
				proxy.inlinePoints[i] = points[i];

			proxy.count = count;
			proxy.radius = radius;
			return proxy;
		}

		// Uses points the proxy doesn't own: they must outlive it.
		static ShapeProxy FromExternal(const Math::Vector3* points, int count, float radius)
		{
			QT_ASSERT(count >= 1, "A shape proxy needs at least one point");

			ShapeProxy proxy;
			proxy.external = points;
			proxy.count = count;
			proxy.radius = radius;
			return proxy;
		}
	};

	inline ShapeProxy MakeProxy(const Sphere& sphere)
	{
		const Math::Vector3 center = Math::Vector3::Zero();
		return ShapeProxy::FromInline(&center, 1, sphere.radius);
	}

	inline ShapeProxy MakeProxy(const Capsule& capsule)
	{
		const Math::Vector3 ends[2] = { Math::Vector3(0.0f, -capsule.halfHeight, 0.0f), Math::Vector3(0.0f, capsule.halfHeight, 0.0f) };
		return ShapeProxy::FromInline(ends, 2, capsule.radius);
	}

	inline ShapeProxy MakeProxy(const Box& box)
	{
		const Math::Vector3& e = box.halfExtents;

		Math::Vector3 corners[8];
		for (int i = 0; i < 8; i++)
			corners[i] = Math::Vector3((i & 1) ? e.x : -e.x, (i & 2) ? e.y : -e.y, (i & 4) ? e.z : -e.z);

		return ShapeProxy::FromInline(corners, 8, 0.0f);
	}

	inline ShapeProxy MakeProxy(const ConvexHull& hull)
	{
		return ShapeProxy::FromExternal(hull.vertices.data(), (int)hull.vertices.size(), 0.0f);
	}
}