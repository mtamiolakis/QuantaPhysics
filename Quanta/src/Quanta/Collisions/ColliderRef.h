#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>

#include <Quanta/Collisions/OwnerType.h>
#include <Quanta/Collisions/ShapeFeature.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Handles/SurfaceMaterialHandle.h>

namespace Quanta
{
	class PhysicsWorld;
	struct FluidFlow;
	struct Explosion;

	/**
	 * @brief Reads and changes a collider in a world. Get one from PhysicsWorld::GetColliderRef.
	 *
	 * A ref pairs the collider's handle with its world. It's cheap to copy and doesn't own the collider.
	 * When the collider doesn't exist, getters return a default value and setters do nothing.
	 * @ingroup Colliders
	 */
	class QUANTA_API ColliderRef
	{
	private:
		ColliderHandle handle;
		PhysicsWorld* physicsWorld;

		Math::Pose MassToBody(RigidbodyHandle body, const Math::Pose& massFrame) const;

		Math::Pose BodyToMass(RigidbodyHandle body, const Math::Pose& bodyFrame) const;

		void WakeAffectedBodies() const;

	public:
		/**
		 * @brief Creates a ref to the collider. Prefer PhysicsWorld::GetColliderRef.
		 * @param handle The collider's handle.
		 * @param physicsWorld The world the collider is in.
		 */
		ColliderRef(ColliderHandle handle, PhysicsWorld* physicsWorld);

		/** @brief Returns whether the ref points to an existing collider. */
		bool IsValid() const;

		/** @brief Gets the collider's handle. */
		ColliderHandle GetHandle() const;

		/** @brief Gets the collider's shape handle. */
		ShapeHandle GetShape() const;

		/**
		 * @brief Gives the collider another shape. Wakes the bodies it affects.
		 *
		 * If this is a rigidbody collider the automatic mass properties of it are recomputed.
		 *
		 * @param shape The new shape. A softbody collider needs an unused softbody shape made for its body,
		 *              and a trigger needs a sphere, capsule or box.
		 */
		void SetShape(ShapeHandle shape) const;

		/** @brief Gets what the collider is attached to: a rigidbody, a softbody, or nothing for a static collider. */
		OwnerType GetOwnerType() const;

		/** @brief Gets the rigidbody the collider is attached to, or an invalid handle if it isn't attached to one. */
		RigidbodyHandle GetRigidbody() const;

		/** @brief Gets the softbody the collider is attached to, or an invalid handle if it isn't attached to one. */
		SoftbodyHandle GetSoftbody() const;

		/** @brief Gets the collider's pose relative to its rigidbody's origin. A static collider returns its world pose. */
		Math::Pose GetLocalPose() const;

		/**
		 * @brief Moves the collider. Wakes the bodies it affects.
		 *
		 * On a rigidbody, the pose is relative to the body's origin and its automatic mass properties are recomputed.
		 * On a static collider, it's the world pose. Softbody colliders follow their softbody directly, so this setting is ignored.
		 *
		 * @param pose The new pose.
		 */
		void SetLocalPose(const Math::Pose& pose) const;

		/** @brief Gets the collider's pose in world space. */
		Math::Pose GetWorldPose() const;

		/** @brief Gets the collider's bounds in the broad phase, in world space. They're grown to cover its motion in the step. */
		Math::Bounds GetBounds() const;

		/** @brief Gets the collision layer. */
		int GetLayer() const;

		/**
		 * @brief Sets the collision layer. Wakes the bodies it affects.
		 * @param layer The layer, from 0 to 31.
		 */
		void SetLayer(int layer) const;
		
		/** @brief Returns whether the collider is a trigger. */
		bool IsTrigger() const;

		/**
		 * @brief Makes the collider a trigger or a solid collider. Wakes the bodies it affects.
		 *
		 * Triggers don't count towards a rigidbody's automatic mass properties, so they're recomputed.
		 *
		 * @param trigger If `true`, it reports trigger events instead of colliding. Triggers need a sphere, capsule or box shape.
		 */
		void SetTrigger(bool trigger) const;

		/** @brief Returns whether the collider reports contact events. */
		bool AreContactEventsEnabled() const;

		/**
		 * @brief Turns contact events on or off.
		 *
		 * A contact's begin and end events are reported if either of its colliders has them on.
		 *
		 * @param enable `true` to report the collider's contact events.
		 */
		void SetContactEventsEnabled(bool enable) const;
		
		/** @brief Gets the collider's surface material. */
		SurfaceMaterialHandle GetSurfaceMaterial() const;

		/**
		 * @brief Sets the collider's surface material. Wakes the bodies it affects.
		 * @param material The material. Must exist.
		 */
		void SetSurfaceMaterial(SurfaceMaterialHandle material) const;

		/**
		 * @brief Applies a fluid's drag and lift to the collider's body during the next step.
		 *
		 * Ignored for static colliders and triggers.
		 *
		 * @param flow The fluid.
		 * @param wake If `false`, a sleeping body stays asleep and the call is ignored.
		 */
		void ApplyFluidForce(const FluidFlow& flow, bool wake = true) const;

		/**
		 * @brief Pushes the collider's body as if the explosion went off, waking it.
		 * @param explosion The explosion.
		 */
		void ApplyExplosion(const Explosion& explosion) const;
	};

}