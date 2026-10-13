#pragma once

#include <Quanta/Math/Math.h>

#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>

namespace Quanta
{
	struct ColliderDescription
	{
		friend class ColliderCollection;

	private:
		OwnerHandle owner;

		ShapeHandle shape;
		Math::Pose pose;
	public:
		// Creates a static collider.
		ColliderDescription(const ShapeHandle shape, const Math::Pose& worldPose)
			: owner(OwnerType::None, 0), shape(shape), pose(worldPose)
		{}

		/// <summary>
		/// Creates a collider for a rigidbody.
		/// </summary>
		/// <param name="body">The rigidbody handle.</param>
		/// <param name="shape">The collider shape.</param>
		/// <param name="localPose">The local pose of the collider relative to the rigidbody's pose.</param>
		ColliderDescription(const RigidbodyHandle body, const ShapeHandle shape, const Math::Pose& localPose)
			: owner(OwnerType::Rigidbody, body), shape(shape), pose(localPose)
		{}

		/// <summary>
		/// Creates a collider for a softbody.
		/// </summary>
		/// <param name="body">The softbody handle.</param>
		ColliderDescription(const SoftbodyHandle body)
			: owner(OwnerType::Softbody, body)
		{}

		// TODO: Add options for layers, properties, etc.
	};
}