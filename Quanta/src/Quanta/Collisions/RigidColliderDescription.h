#pragma once

#include <Quanta/Math/Math.h>

#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/SurfaceMaterialHandle.h>
#include <assert.h>

namespace Quanta
{
	struct RigidColliderDescription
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

		SurfaceMaterialHandle surfaceMaterial = 0;
	public:
		// Creates a static collider.
		RigidColliderDescription(const ShapeHandle shape, const Math::Pose& worldPose, SurfaceMaterialHandle surfaceMaterial, int layer, bool isTrigger)
			: owner(OwnerType::None, 0), shape(shape), pose(worldPose), surfaceMaterial(surfaceMaterial), layer(0u), isTrigger(isTrigger)
		{
			SetLayer(layer);
		}
		
		// Creates a static collider.
		RigidColliderDescription(const ShapeHandle shape, const Math::Pose& worldPose, SurfaceMaterialHandle surfaceMaterial)
			: RigidColliderDescription(shape, worldPose, surfaceMaterial, 0u, false)
		{}
		
		// Creates a static collider.
		RigidColliderDescription(const ShapeHandle shape, const Math::Pose& worldPose)
			: RigidColliderDescription(shape, worldPose, 0)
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
		RigidColliderDescription(const RigidbodyHandle body, const ShapeHandle shape, const Math::Pose& localPose, SurfaceMaterialHandle surfaceMaterial, int layer, bool isTrigger)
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
		RigidColliderDescription(const RigidbodyHandle body, const ShapeHandle shape, const Math::Pose& localPose, SurfaceMaterialHandle surfaceMaterial)
			: RigidColliderDescription(body, shape, localPose, surfaceMaterial, 0u, false)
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

		void SetLayer(int layer)
		{
			assert(layer >= 0 && layer < 32);

			this->layer = (uint8_t)layer;
		}

		int GetLayer()
		{
			return (int)this->layer;
		}

		void SetIsTrigger(bool isTrigger)
		{
			this->isTrigger = isTrigger;
		}

		bool GetIsTrigger()
		{
			return this->isTrigger;
		}
	};
}