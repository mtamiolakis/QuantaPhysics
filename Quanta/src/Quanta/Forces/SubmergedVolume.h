#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/ShapeHandle.h>

namespace Quanta
{
	class ShapeCollection;

	// The part of a collider below a fluid's surface.
	struct SubmergedVolume
	{
		float volume = 0.0f;                              // m^3
		float fraction = 0.0f;                            // Of the whole shape, 0..1
		Math::Vector3 center = Math::Vector3::Zero();     // Centre of buoyancy, world space
	};

	// Exact: a spherical cap and its centre.
	SubmergedVolume ComputeSubmergedSphere(float radius, const Math::Vector3& center, const Math::Vector3& surfacePoint, const Math::Vector3& surfaceNormal);

	// Exact for spheres and boxes. Other convex shapes use their bounds turned with them, scaled to the shape's volume.
	// The surface's normal points out of the fluid.
	SubmergedVolume ComputeSubmergedVolume(const ShapeCollection& shapes, ShapeHandle shape, const Math::Pose& worldPose,
		const Math::Vector3& surfacePoint, const Math::Vector3& surfaceNormal);

	// The whole shape, for fluids without a surface.
	SubmergedVolume ComputeFullVolume(const ShapeCollection& shapes, ShapeHandle shape, const Math::Pose& worldPose);
}