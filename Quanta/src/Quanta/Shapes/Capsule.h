#pragma once

#include <Quanta/Math/Math.h>

#include <Quanta/Shapes/ShapeType.h>

namespace Quanta
{
	struct CapsuleDescription
	{

	};

	struct Capsule
	{
		static constexpr ShapeType Type = ShapeType::Capsule;

		float radius;
		float halfHeight;

		Capsule() = default;

		Capsule(const float radius, const float height)
			: radius(radius), halfHeight(height/2.0f)
		{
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

		// Computes the inertia tensor for a mass of 1.
		Math::Vector3 ComputeUnitInertiaTensor() const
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

			return Math::Vector3(transverse, axial, transverse);
		}
	};
}