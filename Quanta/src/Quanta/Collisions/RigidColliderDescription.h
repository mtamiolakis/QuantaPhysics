#pragma once

#include <Quanta/Math/Math.h>

#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/SurfaceMaterialHandle.h>

namespace Quanta
{
	struct RigidColliderDescription
	{
		friend class ColliderCollection;

	private:
		OwnerHandle owner;

		ShapeHandle shape;
		Math::Pose pose;

		SurfaceMaterialHandle surfaceMaterial = 0;
	public:
		// Creates a static collider.
		RigidColliderDescription(const ShapeHandle shape, const Math::Pose& worldPose)
			: RigidColliderDescription(shape, worldPose, 0)
		{}

		// Creates a static collider.
		RigidColliderDescription(const ShapeHandle shape, const Math::Pose& worldPose, SurfaceMaterialHandle surfaceMaterial)
			: owner(OwnerType::None, 0), shape(shape), pose(worldPose), surfaceMaterial(surfaceMaterial)
		{}

		/// <summary>
		/// Creates a collider for a rigidbody.
		/// </summary>
		/// <param name="body">The rigidbody handle.</param>
		/// <param name="shape">The collider shape.</param>
		/// <param name="localPose">The local pose of the collider relative to the rigidbody's pose.</param>
		RigidColliderDescription(const RigidbodyHandle body, const ShapeHandle shape, const Math::Pose& localPose)
			: RigidColliderDescription(body, shape, localPose, 0)
		{}

		/// <summary>
		/// Creates a collider for a rigidbody.
		/// </summary>
		/// <param name="body">The rigidbody handle.</param>
		/// <param name="shape">The collider shape.</param>
		/// <param name="localPose">The local pose of the collider relative to the rigidbody's pose.</param>
		/// <param name="surfaceMaterial">The surface material of the collider.</param>
		RigidColliderDescription(const RigidbodyHandle body, const ShapeHandle shape, const Math::Pose& localPose, SurfaceMaterialHandle surfaceMaterial)
			: owner(OwnerType::Rigidbody, body), shape(shape), pose(localPose), surfaceMaterial(surfaceMaterial)
		{}

		// TODO: Add options for layers, properties, etc.
	};
}