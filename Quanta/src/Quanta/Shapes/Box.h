#pragma once

#include <Quanta/Math/Math.h>

#include <Quanta/Shapes/ShapeType.h>

namespace Quanta
{
	struct BoxDescription
	{

	};

	struct Box
	{
		static constexpr ShapeType Type = ShapeType::Box;

		Math::Vector3 extents; // Half of the width, height, length

		Box() = default;

		Box(const Math::Vector3& extents)
			: extents(extents)
		{}

		static Box FromSize(const Math::Vector3& size)
		{
			return Box(0.5f * size);
		}

		Math::Vector3 Size() const
		{
			return 2.0f * extents;
		}

		// Computes the bounds.
		Math::Bounds ComputeBounds(const Math::Pose& worldPose) const
		{
			const Math::Vector3 ax = worldPose.rotation.Rotate(Math::Vector3(extents.x, 0.0f, 0.0f));
			const Math::Vector3 ay = worldPose.rotation.Rotate(Math::Vector3(0.0f, extents.y, 0.0f));
			const Math::Vector3 az = worldPose.rotation.Rotate(Math::Vector3(0.0f, 0.0f, extents.z));

			const Math::Vector3 r(
				std::abs(ax.x) + std::abs(ay.x) + std::abs(az.x),
				std::abs(ax.y) + std::abs(ay.y) + std::abs(az.y),
				std::abs(ax.z) + std::abs(ay.z) + std::abs(az.z));

			return Math::Bounds::FromMinMax(worldPose.position - r, worldPose.position + r);
		}

		// Computes the inertia tensor for a mass of 1.
		Math::Vector3 ComputeUnitInertiaTensor() const
		{
			const float xSqr = extents.x * extents.x;
			const float ySqr = extents.y * extents.y;
			const float zSqr = extents.z * extents.z;

			return Math::Vector3((ySqr + zSqr) / 3.0f, (xSqr + zSqr) / 3.0f, (xSqr + ySqr) / 3.0f);
		}
	};
}