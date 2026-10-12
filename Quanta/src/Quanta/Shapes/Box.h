#pragma once

#include <Quanta/Math/Math.h>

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

		static Box FromSize(Math::Vector3& size)
		{
			return Box(0.5f * size);
		}

		// Computes the bounds.
		Math::Bounds ComputeBounds() const
		{
			return Math::Bounds::FromMinMax(-extents, extents);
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

	struct BoxWide
	{
	};
}