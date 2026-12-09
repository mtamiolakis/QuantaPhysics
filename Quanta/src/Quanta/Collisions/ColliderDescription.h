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
	/**
	 * @brief The settings a collider is created with. Pass it to PhysicsWorld::AddCollider.
	 *
	 * A collider attaches a shape to a rigidbody, a softbody, or the world (a static collider).
	 * Unless set otherwise, it uses the default surface material, is on layer 0 and doesn't report contact events.
	 * @ingroup Colliders
	 */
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
		/**
		 * @brief Creates a static collider, fixed in the world.
		 * @param shape The collider's shape.
		 * @param worldPose Where the collider is, in world space.
		 * @param surfaceMaterial The surface material. 0 is the default material.
		 * @param layer The collision layer, from 0 to 31.
		 * @param isTrigger If `true`, it reports trigger events instead of colliding.
		 */
		ColliderDescription(const ShapeHandle shape, const Math::Pose& worldPose, SurfaceMaterialHandle surfaceMaterial, int layer, bool isTrigger)
			: owner(OwnerType::None, 0), shape(shape), pose(worldPose), surfaceMaterial(surfaceMaterial), layer(0u), isTrigger(isTrigger)
		{
			SetLayer(layer);
		}
		
		/**
		 * @brief Creates a static collider, fixed in the world, on layer 0.
		 * @param shape The collider's shape.
		 * @param worldPose Where the collider is, in world space.
		 * @param surfaceMaterial The surface material. 0 is the default material.
		 */
		ColliderDescription(const ShapeHandle shape, const Math::Pose& worldPose, SurfaceMaterialHandle surfaceMaterial)
			: ColliderDescription(shape, worldPose, surfaceMaterial, 0u, false)
		{}
		
		/**
		 * @brief Creates a static collider, fixed in the world, with the default material on layer 0.
		 * @param shape The collider's shape.
		 * @param worldPose Where the collider is, in world space.
		 */
		ColliderDescription(const ShapeHandle shape, const Math::Pose& worldPose)
			: ColliderDescription(shape, worldPose, 0)
		{}

		/**
		 * @brief Creates a collider attached to a rigidbody.
		 * @param body The rigidbody.
		 * @param shape The collider's shape.
		 * @param localPose Where the collider is, relative to the body's origin.
		 * @param surfaceMaterial The surface material. 0 is the default material.
		 * @param layer The collision layer, from 0 to 31.
		 * @param isTrigger If `true`, it reports trigger events instead of colliding.
		 */
		ColliderDescription(const RigidbodyHandle body, const ShapeHandle shape, const Math::Pose& localPose, SurfaceMaterialHandle surfaceMaterial, int layer, bool isTrigger)
			: owner(OwnerType::Rigidbody, body), shape(shape), pose(localPose), surfaceMaterial(surfaceMaterial), layer(0u), isTrigger(isTrigger)
		{
			SetLayer(layer);
		}

		/**
		 * @brief Creates a collider attached to a rigidbody, on layer 0.
		 * @param body The rigidbody.
		 * @param shape The collider's shape.
		 * @param localPose Where the collider is, relative to the body's origin.
		 * @param surfaceMaterial The surface material. 0 is the default material.
		 */
		ColliderDescription(const RigidbodyHandle body, const ShapeHandle shape, const Math::Pose& localPose, SurfaceMaterialHandle surfaceMaterial)
			: ColliderDescription(body, shape, localPose, surfaceMaterial, 0u, false)
		{}

		/**
		 * @brief Creates a collider attached to a rigidbody, with the default material on layer 0.
		 * @param body The rigidbody.
		 * @param shape The collider's shape.
		 * @param localPose Where the collider is, relative to the body's origin.
		 */
		ColliderDescription(const RigidbodyHandle body, const ShapeHandle shape, const Math::Pose& localPose)
			: ColliderDescription(body, shape, localPose, 0)
		{}

		/**
		 * @brief Creates a collider attached to a softbody.
		 * @param body The softbody.
		 * @param shape A softbody particles, segments or triangles shape. It follows the body's particles, so it has no pose.
		 * @param surfaceMaterial The surface material. 0 is the default material.
		 * @param layer The collision layer, from 0 to 31.
		 * @param isTrigger If `true`, it reports trigger events instead of colliding.
		 */
		ColliderDescription(const SoftbodyHandle body, const ShapeHandle shape, SurfaceMaterialHandle surfaceMaterial, int layer, bool isTrigger)
			: owner(OwnerType::Softbody, body), shape(shape), pose(Math::Pose::Identity()), surfaceMaterial(surfaceMaterial), layer(0u), isTrigger(isTrigger)
		{
			SetLayer(layer);
		}

		/**
		 * @brief Creates a collider attached to a softbody, on layer 0.
		 * @param body The softbody.
		 * @param shape A softbody particles, segments or triangles shape.
		 * @param surfaceMaterial The surface material. 0 is the default material.
		 */
		ColliderDescription(const SoftbodyHandle body, const ShapeHandle shape, SurfaceMaterialHandle surfaceMaterial)
			: ColliderDescription(body, shape, surfaceMaterial, 0u, false)
		{}

		/**
		 * @brief Creates a collider attached to a softbody, with the default material on layer 0.
		 * @param body The softbody.
		 * @param shape A softbody particles, segments or triangles shape.
		 */
		ColliderDescription(const SoftbodyHandle body, const ShapeHandle shape)
			: ColliderDescription(body, shape, 0)
		{}

		/**
		 * @brief Sets the collision layer. The collision matrix and layer masks decide which layers interact.
		 * @param layer The layer, from 0 to 31.
		 */
		void SetLayer(int layer)
		{
			QT_ASSERT(layer >= 0 && layer < 32, "The layer must be in [0, 31]");

			this->layer = (uint8_t)layer;
		}

		/** @brief Gets the collision layer. */
		int GetLayer()
		{
			return (int)this->layer;
		}

		/**
		 * @brief Makes the collider a trigger or a solid collider.
		 * @param isTrigger If `true`, it reports trigger events instead of colliding.
		 */
		void SetTrigger(bool isTrigger)
		{
			this->isTrigger = isTrigger;
		}

		/** @brief Returns whether the collider is a trigger. */
		bool IsTrigger() const
		{
			return this->isTrigger;
		}

		/**
		 * @brief Turns contact events on or off. Off by default.
		 *
		 * A contact's begin and end events are reported if either of its colliders has them on.
		 *
		 * @param enable `true` to report the collider's contact events.
		 */
		void SetContactEventsEnabled(bool enable)
		{
			enableContactEvents = enable;
		}
	};
}