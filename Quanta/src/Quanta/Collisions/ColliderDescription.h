#pragma once

#include <Quanta/Math/Math.h>

#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/SurfaceMaterialHandle.h>
#include <Quanta/Diagnostics/Assert.h>

namespace Quanta
{
	struct ColliderDescription
	{
		friend class ColliderCollection;
		friend class PhysicsWorld;

	private:
		OwnerHandle owner;

		ShapeHandle shape;
		Math::Pose pose;

		// Collision Options
		uint8_t layer;
		bool isTrigger;
		bool enableContactEvents = false;

		SurfaceMaterialHandle surfaceMaterial = 0;
	public:
		// Creates a static collider.
		ColliderDescription(const ShapeHandle shape, const Math::Pose& worldPose, SurfaceMaterialHandle surfaceMaterial, int layer, bool isTrigger)
			: owner(OwnerType::None, 0), shape(shape), pose(worldPose), surfaceMaterial(surfaceMaterial), layer(0u), isTrigger(isTrigger)
		{
			SetLayer(layer);
		}
		
		// Creates a static collider.
		ColliderDescription(const ShapeHandle shape, const Math::Pose& worldPose, SurfaceMaterialHandle surfaceMaterial)
			: ColliderDescription(shape, worldPose, surfaceMaterial, 0u, false)
		{}
		
		// Creates a static collider.
		ColliderDescription(const ShapeHandle shape, const Math::Pose& worldPose)
			: ColliderDescription(shape, worldPose, 0)
		{}

		/// <summary>
		/// Creates a collider for a rigidbody.
		/// </summary>
		/// <param name="body">The rigidbody handle.</param>
		/// <param name="shape">The collider shape.</param>
		/// <param name="localPose">The local pose of the collider relative to the rigidbody's pose.</param>
		/// <param name="surfaceMaterial">The surface material of the collider.</param>
		/// <param name="layer">The collision layer.</param>
		/// <param name="isTrigger">If set the object will only receive contact events, but will not collide.</param>
		ColliderDescription(const RigidbodyHandle body, const ShapeHandle shape, const Math::Pose& localPose, SurfaceMaterialHandle surfaceMaterial, int layer, bool isTrigger)
			: owner(OwnerType::Rigidbody, body), shape(shape), pose(localPose), surfaceMaterial(surfaceMaterial), layer(0u), isTrigger(isTrigger)
		{
			SetLayer(layer);
		}

		/// <summary>
		/// Creates a collider for a rigidbody.
		/// </summary>
		/// <param name="body">The rigidbody handle.</param>
		/// <param name="shape">The collider shape.</param>
		/// <param name="localPose">The local pose of the collider relative to the rigidbody's pose.</param>
		/// <param name="surfaceMaterial">The surface material of the collider.</param>
		ColliderDescription(const RigidbodyHandle body, const ShapeHandle shape, const Math::Pose& localPose, SurfaceMaterialHandle surfaceMaterial)
			: ColliderDescription(body, shape, localPose, surfaceMaterial, 0u, false)
		{}

		/// <summary>
		/// Creates a collider for a rigidbody.
		/// </summary>
		/// <param name="body">The rigidbody handle.</param>
		/// <param name="shape">The collider shape.</param>
		/// <param name="localPose">The local pose of the collider relative to the rigidbody's pose.</param>
		ColliderDescription(const RigidbodyHandle body, const ShapeHandle shape, const Math::Pose& localPose)
			: ColliderDescription(body, shape, localPose, 0)
		{}

		ColliderDescription(const SoftbodyHandle body, const ShapeHandle shape, SurfaceMaterialHandle surfaceMaterial, int layer, bool isTrigger)
			: owner(OwnerType::Softbody, body), shape(shape), pose(Math::Pose::Identity()), surfaceMaterial(surfaceMaterial), layer(0u), isTrigger(isTrigger)
		{
			SetLayer(layer);
		}

		ColliderDescription(const SoftbodyHandle body, const ShapeHandle shape, SurfaceMaterialHandle surfaceMaterial)
			: ColliderDescription(body, shape, surfaceMaterial, 0u, false)
		{}

		ColliderDescription(const SoftbodyHandle body, const ShapeHandle shape)
			: ColliderDescription(body, shape, 0)
		{}

		void SetLayer(int layer)
		{
			QT_ASSERT(layer >= 0 && layer < 32, "The layer must be in [0, 31]");

			this->layer = (uint8_t)layer;
		}

		int GetLayer()
		{
			return (int)this->layer;
		}

		void SetTrigger(bool isTrigger)
		{
			this->isTrigger = isTrigger;
		}

		bool IsTrigger() const
		{
			return this->isTrigger;
		}

		// Should this collider generate begin/end contact events?
		// A contact is reported if either collider has enabled contact events.
		void SetContactEventsEnabled(bool enable)
		{
			enableContactEvents = enable;
		}
	};
}