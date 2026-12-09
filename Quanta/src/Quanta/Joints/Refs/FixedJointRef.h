#pragma once

#include <QUANTA_API.h>
#include <Quanta/Joints/Refs/JointRefBase.h>
#include <Quanta/Joints/JointType.h>

namespace Quanta
{
	struct FixedJoint;

	/**
	 * @brief Reads and changes a fixed joint in a world. Get one from PhysicsWorld::GetFixedJointRef.
	 *
	 * The joint holds the two frames together, in position and rotation.
	 * A ref pairs the joint's handle with its world. It's cheap to copy and doesn't own the joint.
	 * When the joint doesn't exist, getters return a default value (zero, identity or `false`) and setters do nothing.
	 */
	class QUANTA_API FixedJointRef : public JointRefBase
	{
	public:
		/**
		 * @brief Creates a ref to the joint. Prefer PhysicsWorld::GetFixedJointRef.
		 * @param handle The joint's handle.
		 * @param physicsWorld The world the joint is in.
		 */
		FixedJointRef(JointHandle handle, PhysicsWorld* physicsWorld);

		/** @brief Returns whether the ref points to an existing fixed joint. */
		bool IsValid() const override;

		/** @brief Gets the joint's type. */
		JointType GetType() const override;

		// ---- Connection ----

		/** @brief Gets the main body. */
		RigidbodyHandle GetBody() const;

		/** @brief Gets the connected body, or an invalid handle for the world. */
		RigidbodyHandle GetConnectedBody() const;

		/** @brief Gets the main body's frame, relative to its origin. */
		Math::Pose GetAnchor() const;

		/** @brief Gets the connected body's frame, relative to its origin, or the world frame in world space. */
		Math::Pose GetConnectedAnchor() const;

		/**
		 * @brief Sets the main body's frame. The joint holds the bodies so that the frames meet.
		 * @param anchor The frame, relative to the body's origin.
		 */
		void SetAnchor(const Math::Pose& anchor) const;

		/**
		 * @brief Sets the connected body's frame, or the world frame. The joint holds the bodies so that the frames meet.
		 * @param anchor The frame, relative to the connected body's origin, or in world space for the world.
		 */
		void SetConnectedAnchor(const Math::Pose& anchor) const;

		// ---- Parameters ----

		/** @brief Gets the inverse stiffness. */
		float GetCompliance() const;

		/**
		 * @brief Sets the inverse stiffness.
		 * @param compliance The compliance. Must be non-negative. 0 is rigid.
		 */
		void SetCompliance(float compliance) const;

		/** @brief Gets the damping of the anchors' relative motion. */
		float GetLinearDamping() const;

		/** @brief Sets the damping of the anchors' relative motion. */
		void SetLinearDamping(float damping) const;

		/** @brief Gets the damping of the bodies' relative rotation. */
		float GetAngularDamping() const;

		/** @brief Sets the damping of the bodies' relative rotation. */
		void SetAngularDamping(float damping) const;

		/** @brief Sets whether the two bodies collide with each other while joined. */
		void SetCollisionEnabled(bool enabled) const;

		// ---- State read-outs ----

		/** @brief Gets the connected frame's rotation relative to the main frame. Identity when the joint holds. */
		Math::Quaternion GetRelativeRotation() const;

		/** @brief Gets the distance between the anchors. 0 when the joint holds. */
		float GetSeparation() const;

		/** @brief Gets the angle between the two frames, in radians. 0 when the joint holds. */
		float GetRotationError() const;

	private:
		static constexpr JointType kJointType = JointType::FixedJoint;

		FixedJoint& GetInternalJoint() const;
		void GetFrames(Math::Quaternion& qA, Math::Quaternion& qB) const;

		void WakeAffectedBodies() const;
	};
}
