#pragma once

#include <Quanta/Shapes/BoxDescription.h>

#include <Quanta/Math/Math.h>

#include <Quanta/Shapes/ShapeType.h>
#include <Quanta/Shapes/ShapeCategory.h>
#include <Quanta/Shapes/AngularExpansion.h>

#include <Quanta/Math/Geometry.h>
#include <Quanta/Shapes/RayShapeHit.h>

#include <algorithm>
#include <cmath>
#include <utility>

namespace Quanta
{
	struct Box
	{
		static constexpr ShapeType Type = ShapeType::Box;
		static constexpr ShapeCategory Category = ShapeCategory::Convex;

		Math::Vector3 halfExtents; // Half of the width, height, length
		float maxRadius = 0.0f;    // The corners' distance from the center
		float innerRadius = 0.0f;  // The nearest face's distance from the center

		Box() = default;

		Box(const BoxDescription& desc)
			: halfExtents(0.5f * desc.extents),
			maxRadius(halfExtents.Length()),
			innerRadius(std::min(halfExtents.x, std::min(halfExtents.y, halfExtents.z)))
		{}

		BoxDescription ToDescription() const
		{
			return BoxDescription(2.0f * halfExtents);
		}

		// Computes the bounds.
		Math::Bounds ComputeBounds(const Math::Pose& worldPose) const
		{
			const Math::Vector3 ax = worldPose.rotation.Rotate(Math::Vector3(halfExtents.x, 0.0f, 0.0f));
			const Math::Vector3 ay = worldPose.rotation.Rotate(Math::Vector3(0.0f, halfExtents.y, 0.0f));
			const Math::Vector3 az = worldPose.rotation.Rotate(Math::Vector3(0.0f, 0.0f, halfExtents.z));

			const Math::Vector3 r(
				std::abs(ax.x) + std::abs(ay.x) + std::abs(az.x),
				std::abs(ax.y) + std::abs(ay.y) + std::abs(az.y),
				std::abs(ax.z) + std::abs(ay.z) + std::abs(az.z));

			return Math::Bounds::FromMinMax(worldPose.position - r, worldPose.position + r);
		}

		void ExpandBoundsForRotation(Math::Bounds& bounds, float turn) const
		{
			ExpandBounds(bounds, AngularBoundsExpansion(turn, maxRadius, maxRadius - innerRadius));
		}

		// Computes the inertia tensor for a mass of 1.
		Math::Matrix3x3 ComputeUnitInertiaTensor() const
		{
			const float xSqr = halfExtents.x * halfExtents.x;
			const float ySqr = halfExtents.y * halfExtents.y;
			const float zSqr = halfExtents.z * halfExtents.z;

			return Math::Matrix3x3::Diagonal(Math::Vector3((ySqr + zSqr) / 3.0f, (xSqr + zSqr) / 3.0f, (xSqr + ySqr) / 3.0f));
		}

		float ComputeVolume() const
		{
			return 8.0f * halfExtents.x * halfExtents.y * halfExtents.z;
		}

		bool Raycast(const Math::Ray& r, const Math::Pose& worldPose, RayShapeHit& outHit) const
		{
			// Slab test from Ericson, Real-Time Collision Detection, 5.3.3, in the box's local space:
			// there the box is axis-aligned and centered on the origin, spanning -extents..extents.
			using namespace Quanta::Math;

			const Vector3 origin = worldPose.WorldToLocal(r.origin);
			const Vector3 direction = worldPose.rotation.Conjugate().Rotate(r.direction);

			constexpr float kEpsilon = 1e-8f;

			float tMin = 0.0f;       
			float tMax = r.distance;
			int enterAxis = -1;      
			float enterSign = 0.0f;

			for (int i = 0; i < 3; i++)
			{
				if (std::abs(direction[i]) < kEpsilon)
				{
					// Parallel to this slab: no hit unless the origin is between its two planes.
					if (origin[i] < -halfExtents[i] || origin[i] > halfExtents[i])
						return false;
					continue;
				}

				const float invD = 1.0f / direction[i];
				float t1 = (-halfExtents[i] - origin[i]) * invD;
				float t2 = (halfExtents[i] - origin[i]) * invD; 
				float sign = -1.0f;                         

				if (t1 > t2)
				{
					std::swap(t1, t2);
					sign = 1.0f;
				}

				if (t1 > tMin)
				{
					tMin = t1;
					enterAxis = i;
					enterSign = sign;
				}
				tMax = std::min(tMax, t2);

				if (tMin > tMax)
					return false;
			}

			// No slab moved tMin past 0: the ray starts inside the box. Ignored, as in the sphere test.
			if (enterAxis < 0)
				return false;

			Vector3 localNormal = Vector3::Zero();
			localNormal[enterAxis] = enterSign;

			outHit.distance = tMin;
			outHit.worldPosition = r.origin + tMin * r.direction;
			outHit.worldNormal = worldPose.rotation.Rotate(localNormal);
			return true;
		}
	};
}