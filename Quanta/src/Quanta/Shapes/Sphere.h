#pragma once

#include <Quanta/Math/Math.h>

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
		Math::Bounds ComputeBounds() const
		{
			return Math::Bounds::FromMinMax({ -radius, -radius, -radius }, { radius, radius, radius });
		}

		// Computes the inertia tensor for a mass of 1.
		Math::Vector3 ComputeUnitInertiaTensor() const
		{
			return 	Math::Vector3::FromNumber(0.4f * radius * radius);
		}
	};

	struct SphereWide
	{
		std::vector<float> radius;

		SphereWide()
			: radius({})
		{

		}

		SphereWide(int allocationSize)
			:radius()
		{
			radius.reserve(allocationSize);
		}
	};
}