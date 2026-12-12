#include "qtpch.h"
#include "SubmergedVolume.h"

#include <Quanta/Shapes/ShapeCollection.h>

#include <cmath>

namespace Quanta
{
	namespace
	{
		using Math::Vector3;

		// Sums tetrahedra into a volume and its center.
		struct VolumeSum
		{
			float volume = 0.0f;
			Vector3 moment = Vector3::Zero();   // Volume-weighted centers

			void Add(const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& d, float sign = 1.0f)
			{
				const float v = sign * std::abs(Vector3::Dot(b - a, Vector3::Cross(c - a, d - a))) / 6.0f;
				volume += v;
				moment = moment + (0.25f * v) * (a + b + c + d);
			}
		};

		// The part of a tetrahedron below the surface. 'height' is each corner's signed distance above it.
		void AddClippedTetrahedron(const Vector3 p[4], const float height[4], VolumeSum& sum)
		{
			int below[4], above[4];
			int belowCount = 0, aboveCount = 0;
			for (int i = 0; i < 4; i++)
			{
				if (height[i] < 0.0f)
					below[belowCount++] = i;
				else
					above[aboveCount++] = i;
			}

			// Where the edge from i to j crosses the surface.
			auto cut = [&](int i, int j) { return p[i] + (height[i] / (height[i] - height[j])) * (p[j] - p[i]); };

			switch (belowCount)
			{
			case 0:
				return;
			case 1:
			{
				const int b = below[0];
				sum.Add(p[b], cut(b, above[0]), cut(b, above[1]), cut(b, above[2]));
				return;
			}
			case 2:
			{
				// A prism between the two wet corners' cut triangles, as three tetrahedra.
				const int b0 = below[0], b1 = below[1], a0 = above[0], a1 = above[1];
				const Vector3 A = p[b0], B = cut(b0, a0), C = cut(b0, a1);
				const Vector3 D = p[b1], E = cut(b1, a0), F = cut(b1, a1);
				sum.Add(A, B, C, D);
				sum.Add(B, C, D, E);
				sum.Add(C, D, E, F);
				return;
			}
			case 3:
			{
				// The whole tetrahedron less its dry tip.
				const int a = above[0];
				sum.Add(p[0], p[1], p[2], p[3]);
				sum.Add(p[a], cut(a, below[0]), cut(a, below[1]), cut(a, below[2]), -1.0f);
				return;
			}
			default:
				sum.Add(p[0], p[1], p[2], p[3]);
				return;
			}
		}
	}

	SubmergedVolume ComputeSubmergedSphere(float radius, const Vector3& center, const Vector3& surfacePoint, const Vector3& surfaceNormal)
	{
		const float total = (4.0f / 3.0f) * Math::kPi * radius * radius * radius;
		const float height = Vector3::Dot(center - surfacePoint, surfaceNormal);

		SubmergedVolume result;
		if (height >= radius)
			return result;

		if (height <= -radius)
			return { total, 1.0f, center };

		// A spherical cap of depth h, its center 3(2r - h)^2 / (4(3r - h)) below the sphere's center.
		const float h = radius - height;
		result.volume = (Math::kPi / 3.0f) * h * h * (3.0f * radius - h);
		result.fraction = result.volume / total;
		result.center = center - (0.75f * (2.0f * radius - h) * (2.0f * radius - h) / (3.0f * radius - h)) * surfaceNormal;
		return result;
	}

	SubmergedVolume ComputeSubmergedVolume(const ShapeCollection& shapes, ShapeHandle shape, const Math::Pose& worldPose,
		const Vector3& surfacePoint, const Vector3& surfaceNormal)
	{
		if (shape.GetShapeType() == ShapeType::Sphere)
			return ComputeSubmergedSphere(shapes.Get<Sphere>(shape).radius, worldPose.position, surfacePoint, surfaceNormal);

		// The bounds' corners: bit 0 picks +x, bit 1 +y, bit 2 +z.
		const Math::Bounds local = shapes.ComputeBounds(shape, Math::Pose::Identity());
		const Vector3 c = local.Center();
		const Vector3 e = local.HalfExtents();

		Vector3 corners[8];
		float heights[8];
		int lowest = 0;
		for (int i = 0; i < 8; i++)
		{
			const Vector3 offset((i & 1) ? e.x : -e.x, (i & 2) ? e.y : -e.y, (i & 4) ? e.z : -e.z);
			corners[i] = worldPose.LocalToWorld(c + offset);
			heights[i] = Vector3::Dot(corners[i] - surfacePoint, surfaceNormal);
			if (heights[i] < heights[lowest])
				lowest = i;
		}

		SubmergedVolume result;
		if (heights[lowest] >= 0.0f)
			return result;

		// Tetrahedra from the lowest corner to every face it isn't on fill the box; each is cut at the surface.
		static constexpr int kFaces[6][4] = { { 0, 2, 6, 4 },{ 1, 3, 7, 5 },{ 0, 1, 5, 4 },{ 2, 3, 7, 6 },{ 0, 1, 3, 2 },{ 4, 5, 7, 6 } };

		VolumeSum sum;
		for (const auto& face : kFaces)
		{
			if (face[0] == lowest || face[1] == lowest || face[2] == lowest || face[3] == lowest)
				continue;

			for (const int t : { 1, 2 })
			{
				const int ids[4] = { lowest, face[0], face[t], face[t + 1] };
				const Vector3 p[4] = { corners[ids[0]], corners[ids[1]], corners[ids[2]], corners[ids[3]] };
				const float h[4] = { heights[ids[0]], heights[ids[1]], heights[ids[2]], heights[ids[3]] };
				AddClippedTetrahedron(p, h, sum);
			}
		}

		const float boxVolume = 8.0f * e.x * e.y * e.z;
		if (sum.volume <= 0.0f || boxVolume <= 0.0f)
			return result;

		// Hulls and capsules fill only part of their bounds.
		result.fraction = std::min(sum.volume / boxVolume, 1.0f);
		result.volume = result.fraction * shapes.ComputeVolume(shape);
		result.center = sum.moment * (1.0f / sum.volume);
		return result;
	}

	SubmergedVolume ComputeFullVolume(const ShapeCollection& shapes, ShapeHandle shape, const Math::Pose& worldPose)
	{
		const Math::Bounds local = shapes.ComputeBounds(shape, Math::Pose::Identity());
		return { shapes.ComputeVolume(shape), 1.0f, worldPose.LocalToWorld(local.Center()) };
	}
}