#pragma once

#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Math/Math.h>

#include <algorithm>
#include <cfloat>
#include <cmath>

namespace Quanta
{
	// Gathers the contacts of one shape against many triangles, then keeps the 4 that hold it best
	class MeshManifoldBuilder
	{
	public:
		void Add(const NonConvexManifoldPoint& point)
		{
			// The same contact from two triangles on their shared edge or corner, we keep the deeper
			for (int i = 0; i < count; i++)
			{
				NonConvexManifoldPoint& other = points[i];
				if ((other.point - point.point).LengthSqr() < kMergeDistanceSqr && Math::Vector3::Dot(other.normal, point.normal) > kMergeNormalDot)
				{
					if (point.depth > other.depth)
						other = point;
					return;
				}
			}

			if (count < kCapacity)
			{
				points[count++] = point;
				return;
			}

			// Full: it replaces the shallowest, if it's deeper.
			int shallowest = 0;
			for (int i = 1; i < count; i++)
				if (points[i].depth < points[shallowest].depth)
					shallowest = i;

			if (point.depth > points[shallowest].depth)
				points[shallowest] = point;
		}

		int Count() const { return count; }

		// Farthest point sampling. The first point is the deepest touching one, with a slight preference for points further along a
		// fixed axis, so near ties go the same way every step. Each next point is the one farthest from all kept points, where a
		// different normal also counts as far, and shallow or speculative points count less.
		// Partly inspired by bepuphysics2's nonconvex manifold reduction.
		void Reduce(NonConvexManifold& out) const
		{
			using Math::Vector3;

			if (count <= 4)
			{
				for (int i = 0; i < count; i++)
					out.points[i] = points[i];
				out.pointCount = count;
				return;
			}

			// The manifold's size, to make distances relative: the largest offset from the centroid.
			Vector3 centroid = Vector3::Zero();
			for (int i = 0; i < count; i++)
				centroid += points[i].point;
			centroid = centroid / (float)count;

			float radiusSqr = 0.0f;
			for (int i = 0; i < count; i++)
				radiusSqr = std::max(radiusSqr, (points[i].point - centroid).LengthSqr());
			const float inverseRadiusSqr = radiusSqr > 0.0f ? 1.0f / radiusSqr : 0.0f;

			// The first point: the deepest touching one. Speculative points only when nothing touches.
			const Vector3 tieAxis(0.26726124f, 0.53452248f, 0.80178373f);   // (1, 2, 3), unit: skewed, so it's never along a common normal
			int first = -1;
			float bestScore = -FLT_MAX;
			for (int i = 0; i < count; i++)
			{
				if (points[i].depth < 0.0f)
					continue;

				const float score = points[i].depth + kTieSlope * Vector3::Dot(points[i].point - centroid, tieAxis);
				if (score > bestScore)
				{
					bestScore = score;
					first = i;
				}
			}

			if (first < 0)
			{
				first = 0;
				for (int i = 1; i < count; i++)
					if (points[i].depth > points[first].depth)
						first = i;
			}

			int kept[4];
			int keptCount = 0;
			kept[keptCount++] = first;

			// Per point: its smallest separation from the kept points so far. Negative once it's kept.
			float nearest[kCapacity];
			for (int i = 0; i < count; i++)
				nearest[i] = FLT_MAX;
			nearest[first] = -1.0f;

			while (keptCount < 4)
			{
				const NonConvexManifoldPoint& last = points[kept[keptCount - 1]];

				int next = -1;
				float bestValue = kMinSeparation;
				for (int i = 0; i < count; i++)
				{
					if (nearest[i] < 0.0f)
						continue;

					// Relative squared distance, plus how far the normals turn: 1 at right angles.
					const float separation = (points[i].point - last.point).LengthSqr() * inverseRadiusSqr
						+ kNormalWeight * (1.0f - Vector3::Dot(points[i].normal, last.normal));
					nearest[i] = std::min(nearest[i], separation);

					const float value = nearest[i] * DepthWeight(points[i].depth);
					if (value > bestValue)
					{
						bestValue = value;
						next = i;
					}
				}

				if (next < 0)
					break;

				kept[keptCount++] = next;
				nearest[next] = -1.0f;
			}

			for (int k = 0; k < keptCount; k++)
				out.points[k] = points[kept[k]];
			out.pointCount = keptCount;
		}

	private:
		// 1 at the surface, more for deeper points, falling to kMinDepthWeight for points kDepthFalloff or more apart.
		static float DepthWeight(float depth)
		{
			return std::max(kMinDepthWeight, 1.0f + depth / kDepthFalloff);
		}

		static constexpr int kCapacity = 32;
		static constexpr float kMergeDistanceSqr = 0.001f * 0.001f;   // 1 mm
		static constexpr float kMergeNormalDot = 0.99f;

		static constexpr float kTieSlope = 0.01f;         // Depth bonus per metre along the tie axis: 1 cm across a metre
		static constexpr float kNormalWeight = 1.0f;      // A right angle between normals counts as much as the manifold's radius
		static constexpr float kDepthFalloff = 0.005f;    // 5 mm
		static constexpr float kMinDepthWeight = 0.05f;   // Speculative points are never ruled out entirely
		static constexpr float kMinSeparation = 1e-6f;    // Relative: closer than this to a kept point adds nothing

		NonConvexManifoldPoint points[kCapacity];
		int count = 0;
	};
}