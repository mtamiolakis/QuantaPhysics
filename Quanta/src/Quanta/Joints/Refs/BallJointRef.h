#pragma once

#include <QUANTA_API.h>
#include <Quanta/Joints/Refs/JointRefBase.h>
#include <Quanta/Joints/JointType.h>
#include <Quanta/Joints/JointCommon.h>
#include <Quanta/Joints/Descriptions/BallJointDescription.h>

namespace Quanta
{
	struct BallJoint;

	/**
	 * @brief Reads and changes a ball joint in a world. Get one from PhysicsWorld::GetBallJointRef.
	 *
	 * The frames' x axis is the twist axis: twist turns about it, and swing tilts it. Angles are in radians, the connected frame's relative to the main frame.
	 * A ref pairs the joint's handle with its world. It's cheap to copy and doesn't own the joint.
	 * When the joint doesn't exist, getters return a default value (zero, identity or `false`) and setters do nothing.
	 * @ingroup JointRefs
	 */
	class QUANTA_API BallJointRef : public JointRefBase
	{
	public:
		/**
		 * @brief Creates a ref to the joint. Prefer PhysicsWorld::GetBallJointRef.
		 * @param handle The joint's handle.
		 * @param physicsWorld The world the joint is in.
		 */
		BallJointRef(JointHandle handle, PhysicsWorld* physicsWorld);

		/** @brief Returns whether the ref points to an existing ball joint. */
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
		 * @brief Sets the main body's frame. Moving a frame moves the limits' neutral pose with it.
		 * @param anchor The frame, relative to the body's origin.
		 */
		void SetAnchor(const Math::Pose& anchor) const;

		/**
		 * @brief Sets the connected body's frame, or the world frame. Moving a frame moves the limits' neutral pose with it.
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

		/** @brief Gets the damping of the motion the joint forbids. */
		float GetDamping() const;

		/**
		 * @brief Sets the damping of the motion the joint forbids: the anchors coming apart.
		 * @param damping The damping. Must be non-negative.
		 */
		void SetDamping(float damping) const;

		/** @brief Gets the damping of the motion the joint allows. */
		float GetFreeDamping() const;

		/**
		 * @brief Sets the damping of the bodies' relative rotation (swing and twist), including at the limits.
		 * @param damping The damping. Must be non-negative.
		 */
		void SetFreeDamping(float damping) const;

		/** @brief Sets whether the two bodies collide with each other while joined. */
		void SetCollisionEnabled(bool enabled) const;

		// ---- Swing limits ----

		/** @brief Gets how the swing limits about y and z combine. */
		BallJointDescription::SwingShape GetSwingShape() const;

		/** @brief Sets how the swing limits about y and z combine. */
		void SetSwingShape(BallJointDescription::SwingShape shape) const;

		/**
		 * @brief Limits the swing to a round cone.
		 * @param halfAngle How far the x axes may tilt apart in any direction, in radians.
		 * @param compliance The limit's inverse stiffness. 0 is a hard stop.
		 * @param restitution How much the joint bounces off the limit, from 0 to 1.
		 */
		void SetSwingLimit(float halfAngle, float compliance = 0.0f, float restitution = 0.0f) const;

		/**
		 * @brief Limits the swing with separate bounds in each direction.
		 * @param yMin The lower swing limit about y, in radians.
		 * @param yMax The upper swing limit about y, in radians.
		 * @param zMin The lower swing limit about z, in radians.
		 * @param zMax The upper swing limit about z, in radians.
		 * @param compliance The limits' inverse stiffness. 0 is a hard stop.
		 * @param restitution How much the joint bounces off the limits, from 0 to 1.
		 */
		void SetSwingLimits(float yMin, float yMax, float zMin, float zMax, float compliance = 0.0f, float restitution = 0.0f) const;

		/** @brief Removes all four swing limits. */
		void DisableSwingLimits() const;

		/** @brief Gets the lower swing limit about y. */
		JointLimit GetMinSwingY() const;

		/** @brief Sets the lower swing limit about y on its own. */
		void SetMinSwingY(const JointLimit& limit) const;

		/** @brief Gets the upper swing limit about y. */
		JointLimit GetMaxSwingY() const;

		/** @brief Sets the upper swing limit about y on its own. */
		void SetMaxSwingY(const JointLimit& limit) const;

		/** @brief Gets the lower swing limit about z. */
		JointLimit GetMinSwingZ() const;

		/** @brief Sets the lower swing limit about z on its own. */
		void SetMinSwingZ(const JointLimit& limit) const;

		/** @brief Gets the upper swing limit about z. */
		JointLimit GetMaxSwingZ() const;

		/** @brief Sets the upper swing limit about z on its own. */
		void SetMaxSwingZ(const JointLimit& limit) const;

		// ---- Twist limits ----

		/**
		 * @brief Limits the twist about the x axis on both sides.
		 * @param min The lowest twist, in radians.
		 * @param max The highest twist, in radians.
		 * @param compliance The limits' inverse stiffness. 0 is a hard stop.
		 * @param restitution How much the joint bounces off the limits, from 0 to 1.
		 */
		void SetTwistLimit(float min, float max, float compliance = 0.0f, float restitution = 0.0f) const;

		/** @brief Removes both twist limits. */
		void DisableTwistLimit() const;

		/** @brief Gets the lower twist limit. */
		JointLimit GetMinTwist() const;

		/** @brief Sets the lower twist limit on its own. */
		void SetMinTwist(const JointLimit& limit) const;

		/** @brief Gets the upper twist limit. */
		JointLimit GetMaxTwist() const;

		/** @brief Sets the upper twist limit on its own. */
		void SetMaxTwist(const JointLimit& limit) const;

		// ---- State read-outs ----

		/** @brief Gets the connected frame's rotation relative to the main frame: the swing times the twist. */
		Math::Quaternion GetRelativeRotation() const;

		/** @brief Gets the twist about the x axis, in radians. */
		float GetTwistAngle() const;

		/** @brief Gets the swing as (0, about y, about z), in radians: what the swing limits compare against. */
		Math::Vector3 GetSwingAngles() const;

		/** @brief Gets the total tilt of the x axis, in radians, whatever its direction. */
		float GetSwingAngle() const;

		/** @brief Gets the connected body's angular velocity relative to the main body, in the main frame, in radians per second. */
		Math::Vector3 GetRelativeAngularVelocity() const;

		/** @brief Gets the distance between the anchors. 0 when the joint holds. */
		float GetSeparation() const;

		// ---- Limit status ----

		/** @brief Returns `true` if the swing is at an enabled swing limit, `false` otherwise. */
		bool IsAtSwingLimit() const;

		/** @brief Returns `true` if the twist is at an enabled twist limit, `false` otherwise. */
		bool IsAtTwistLimit() const;

	private:
		static constexpr JointType kJointType = JointType::BallJoint;

		BallJoint& GetInternalJoint() const;
		void GetFrames(Math::Quaternion& qA, Math::Quaternion& qB) const;

		void WakeAffectedBodies() const;
	};
}
