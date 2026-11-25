#pragma once

#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Math/Math.h>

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

		// The deepest point, the one farthest from it, the one spanning the largest triangle with those two,
		// then the one that adds the most area, the widest support with the deepest point always in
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

			int kept[4];
			int keptCount = 0;

			auto isKept = [&](int i)
				{
					for (int k = 0; k < keptCount; k++)
						if (kept[k] == i)
							return true;
					return false;
				};

			// The best point by score, or -1 when none scores above the threshold
			auto pick = [&](auto&& score, float threshold)
				{
					int best = -1;
					float bestScore = threshold;
					for (int i = 0; i < count; i++)
					{
						if (isKept(i))
							continue;
						const float s = score(points[i].point);
						if (s > bestScore)
						{
							bestScore = s;
							best = i;
						}
					}
					return best;
				};

			int deepest = 0;
			for (int i = 1; i < count; i++)
				if (points[i].depth > points[deepest].depth)
					deepest = i;
			kept[keptCount++] = deepest;

			const Vector3 p0 = points[deepest].point;

			const int i1 = pick([&](const Vector3& p) { return (p - p0).LengthSqr(); }, kMergeDistanceSqr);
			if (i1 >= 0)
			{
				kept[keptCount++] = i1;
				const Vector3 p1 = points[i1].point;

				const int i2 = pick([&](const Vector3& p) { return Vector3::Cross(p1 - p0, p - p0).LengthSqr(); }, 1e-12f);
				if (i2 >= 0)
				{
					kept[keptCount++] = i2;
					const Vector3 p2 = points[i2].point;

					// Inside the triangle the three sub-areas add up to its own area
					const float area = Vector3::Cross(p1 - p0, p2 - p0).Length();
					const int i3 = pick([&](const Vector3& p)
						{
							return Vector3::Cross(p1 - p0, p - p0).Length() + Vector3::Cross(p2 - p1, p - p1).Length() + Vector3::Cross(p0 - p2, p - p2).Length();
						}, area + 1e-6f);

					if (i3 >= 0)
						kept[keptCount++] = i3;
				}
			}

			for (int k = 0; k < keptCount; k++)
				out.points[k] = points[kept[k]];
			out.pointCount = keptCount;
		}

	private:
		static constexpr int kCapacity = 32;
		static constexpr float kMergeDistanceSqr = 0.001f * 0.001f;   // 1 mm
		static constexpr float kMergeNormalDot = 0.99f;

		NonConvexManifoldPoint points[kCapacity];
		int count = 0;
	};
}