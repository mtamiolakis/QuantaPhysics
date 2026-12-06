#pragma once

#include <Quanta/Shapes/CapsuleDescription.h>

#include <Quanta/Math/Math.h>

#include <Quanta/Shapes/ShapeType.h>
#include <Quanta/Shapes/ShapeCategory.h>
#include <Quanta/Shapes/AngularExpansion.h>

#include <Quanta/Math/Geometry.h>
#include <Quanta/Queries/RaycastResult.h>

namespace Quanta
{
	struct Capsule
	{
		static constexpr ShapeType Type = ShapeType::Capsule;
		static constexpr ShapeCategory Category = ShapeCategory::Convex;

		float radius;
		float halfHeight;

		Capsule() = default;

		Capsule(const CapsuleDescription& desc)
			: radius(desc.radius), halfHeight(desc.height * 0.5f)
		{}

		CapsuleDescription ToDescription() const
		{
			return CapsuleDescription(radius, 2.0f * halfHeight);
		}

		// Computes the bounds.
		Math::Bounds ComputeBounds(const Math::Pose& worldPose) const
		{
			const Math::Vector3 axis = worldPose.rotation.Rotate(Math::Vector3(0.0f, halfHeight, 0.0f));

			const Math::Vector3 r(
				std::abs(axis.x) + radius,
				std::abs(axis.y) + radius,
				std::abs(axis.z) + radius);

			return Math::Bounds::FromMinMax(worldPose.position - r, worldPose.position + r);
		}

		void ExpandBoundsForRotation(Math::Bounds& bounds, float turn) const
		{
			ExpandBounds(bounds, AngularBoundsExpansion(turn, halfHeight + radius, halfHeight));
		}

		// Computes the inertia tensor for a mass of 1.
		Math::Matrix3x3 ComputeUnitInertiaTensor() const
		{
			const float r2 = radius * radius;
			const float h = 2.0f * halfHeight;   // Length of the cylindrical part

			// Split the unit mass between the cylinder and the two hemispheres (one full sphere), by volume.
			// Cylinder volume: pi * r^2 * h. Sphere volume: pi * r^2 * (4/3) * r. The pi * r^2 cancels.
			const float sphereLength = (4.0f / 3.0f) * radius;
			const float cylinderMass = h / (h + sphereLength);
			const float sphereMass = 1.0f - cylinderMass;

			// Around the capsule's axis (Y).
			const float axial = cylinderMass * (0.5f * r2) + sphereMass * (0.4f * r2);

			// Around the two axes perpendicular to it (X and Z).
			// The hemispheres' term includes the shift from their own centers of mass to the capsule's center.
			const float transverse =
				cylinderMass * (0.25f * r2 + h * h / 12.0f) +
				sphereMass * (0.4f * r2 + 0.25f * h * h + 0.375f * h * radius);

			return Math::Matrix3x3::Diagonal(Math::Vector3(transverse, axial, transverse));
		}

		float ComputeVolume() const
		{
			return Quanta::Math::kPi * radius * radius * (2.0f * halfHeight) + (4.0f / 3.0f) * Quanta::Math::kPi * radius * radius * radius;
		}

		bool Raycast(const Math::Ray& r, const Math::Pose& worldPose, RayShapeHit& outHit) const
		{
			// In the capsule's local space: its axis is y, from -halfHeight to +halfHeight,
			// with a sphere of 'radius' on each end and a cylinder between them.
			using namespace Quanta::Math;

			const Vector3 o = worldPose.WorldToLocal(r.origin);
			const Vector3 d = worldPose.rotation.Conjugate().Rotate(r.direction);
			const float r2 = radius * radius;

			// Starting inside: ignored, as in the sphere and box tests.
			// The nearest point of the axis segment to the origin, and the distance to it.
			{
				const float y = std::clamp(o.y, -halfHeight, halfHeight);
				const float dy = o.y - y;
				if (o.x * o.x + dy * dy + o.z * o.z <= r2)
					return false;
			}

			float bestT = r.distance;
			Vector3 bestNormal;
			bool found = false;

			// 1. The side: the ray against the infinite cylinder x^2 + z^2 = radius^2, kept if it lands between the caps.
			const float a = d.x * d.x + d.z * d.z;    // 0 when the ray runs along the axis: then only the caps can be hit
			if (a > 1e-8f)
			{
				const float b = o.x * d.x + o.z * d.z;
				const float c = o.x * o.x + o.z * o.z - r2;
				const float discr = b * b - a * c;

				if (discr >= 0.0f)
				{
					const float t = (-b - std::sqrt(discr)) / a;   // the nearer of the two crossings
					const float y = o.y + t * d.y;

					if (t >= 0.0f && t <= bestT && y >= -halfHeight && y <= halfHeight)
					{
						bestT = t;
						bestNormal = Vector3(o.x + t * d.x, 0.0f, o.z + t * d.z) * (1.0f / radius);
						found = true;
					}
				}
			}

			// 2. The caps: the ray against both end spheres. Only needed if the side wasn't hit:
			//    entering through the side between the caps means the side hit is the entry point.
			if (!found)
			{
				for (int end = -1; end <= 1; end += 2)
				{
					const Vector3 center(0.0f, end * halfHeight, 0.0f);

					const Vector3 m = o - center;
					const float b = Vector3::Dot(m, d);
					const float c = m.LengthSqr() - r2;

					if (c > 0.0f && b > 0.0f)
						continue;   // outside this sphere and pointing away

					const float discr = b * b - c;
					if (discr < 0.0f)
						continue;

					const float t = -b - std::sqrt(discr);
					if (t < 0.0f || t > bestT)
						continue;

					bestT = t;
					bestNormal = (o + t * d - center) * (1.0f / radius);
					found = true;
				}
			}

			if (!found)
				return false;

			outHit.distance = bestT;
			outHit.worldPosition = r.origin + bestT * r.direction;
			outHit.worldNormal = worldPose.rotation.Rotate(bestNormal);
			return true;
		}
	};
}