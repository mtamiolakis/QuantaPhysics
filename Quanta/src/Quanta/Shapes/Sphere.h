#pragma once

#include <Quanta/Math/Math.h>

#include <Quanta/Shapes/ShapeType.h>

namespace Quanta
{
	struct SphereDescription
	{

	};

	struct Sphere
	{
		static constexpr ShapeType Type = ShapeType::Sphere;

		float radius;

		Sphere() = default;

		Sphere(const float radius)
			: radius(radius)
		{}

		// Computes the bounds.
		Math::Bounds ComputeBounds(const Math::Pose& worldPose) const
		{
			return Math::Bounds::FromMinMax(worldPose.position - Math::Vector3(radius, radius, radius), worldPose.position + Math::Vector3(radius, radius, radius));
		}

		// Computes the inertia tensor for a mass of 1.
		Math::Vector3 ComputeUnitInertiaTensor() const
		{
			return 	Math::Vector3::FromNumber(0.4f * radius * radius);
		}
	};
}