#pragma once

#include <Quanta/Shapes/SphereDescription.h>

#include <Quanta/Math/Math.h>

#include <Quanta/Shapes/ShapeType.h>
#include <Quanta/Shapes/ShapeCategory.h>

#include <Quanta/Math/Geometry.h>
#include <Quanta/Shapes/RayShapeHit.h>
#include <Quanta/Shapes/AngularExpansion.h>

#include <cmath>

namespace Quanta
{
	struct Sphere
	{
		static constexpr ShapeType Type = ShapeType::Sphere;
		static constexpr ShapeCategory Category = ShapeCategory::Convex;

		float radius;

		Sphere() = default;

		Sphere(const SphereDescription& desc)
			: radius(desc.radius)
		{}

		SphereDescription ToDescription() const
		{
			return SphereDescription(radius);
		}

		// Computes the bounds.
		Math::Bounds ComputeBounds(const Math::Pose& worldPose) const
		{
			return Math::Bounds::FromMinMax(worldPose.position - Math::Vector3(radius, radius, radius), worldPose.position + Math::Vector3(radius, radius, radius));
		}

		void ExpandBoundsForRotation(Math::Bounds& bounds, float angle) const {}

		// Computes the inertia tensor for a mass of 1.
		Math::Matrix3x3 ComputeUnitInertiaTensor() const
		{
			return 	Math::Matrix3x3::Diagonal(Math::Vector3::FromNumber(0.4f * radius * radius));
		}

		float ComputeVolume() const
		{
			return (4.0f / 3.0f)* Quanta::Math::kPi* radius* radius* radius;
		}

		bool Raycast(const Math::Ray& r, const Math::Pose& worldPose, RayShapeHit& outHit) const
		{
			// From Ericson, Real-Time Collision Detection

			using namespace Quanta::Math;
			
			const Vector3 m = r.origin - worldPose.position;

			const float b = Vector3::Dot(m, r.direction);

			const float c = m.LengthSqr() - radius * radius;

			if (c > 0.0f && b > 0.0f)
				return false;

			const float discr = b * b - c;

			if (discr < 0.0f)
				return false;

			// Ray intersects sphere.

			float t = -b - std::sqrt(discr);

			if (t < 0.0f) t = 0.0f; // Ray inside the sphere

			if (t > r.distance)
				return false;

			outHit.distance = t;
			outHit.worldPosition = r.origin + t * r.direction;
			outHit.worldNormal = (outHit.worldPosition - worldPose.position) * (1.0f / radius);
			return true;
		}
	};
}