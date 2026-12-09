#pragma once

#include <QUANTA_API.h>
#include <Quanta/Joints/Refs/JointRefBase.h>
#include <Quanta/Joints/JointType.h>
#include <Quanta/Joints/JointCommon.h>

#include <cfloat>

namespace Quanta
{
	struct HingeJoint;

	/**
	 * @brief Reads and changes a hinge joint in a world. Get one from PhysicsWorld::GetHingeJointRef.
	 *
	 * The frames' x axis is the hinge axis, and their y axes mark angle 0. Angles are the connected frame's relative to the main frame.
	 * A ref pairs the joint's handle with its world. It's cheap to copy and doesn't own the joint.
	 * When the joint doesn't exist, getters return a default value (zero, identity or `false`) and setters do nothing.
	 * @ingroup JointRefs
	 */
	class QUANTA_API HingeJointRef : public JointRefBase
	{
	public:
		/**
		 * @brief Creates a ref to the joint. Prefer PhysicsWorld::GetHingeJointRef.
		 * @param handle The joint's handle.
		 * @param physicsWorld The world the joint is in.
		 */
		HingeJointRef(JointHandle handle, PhysicsWorld* physicsWorld);

		/** @brief Returns whether the ref points to an existing hinge joint. */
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
		 * @brief Sets the main body's frame. Moving a frame moves the axis and angle 0 with it.
		 * @param anchor The frame, relative to the body's origin.
		 */
		void SetAnchor(const Math::Pose& anchor) const;

		/**
		 * @brief Sets the connected body's frame, or the world frame. Moving a frame moves the axis and angle 0 with it.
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
		 * @brief Sets the damping of the motion the joint forbids: the anchors coming apart and rotation off the axis.
		 * @param damping The damping. Must be non-negative.
		 */
		void SetDamping(float damping) const;

		/** @brief Gets the damping of the motion the joint allows. */
		float GetFreeDamping() const;

		/**
		 * @brief Sets the damping of the turning about the axis, including at the limits.
		 * @param damping The damping. Must be non-negative.
		 */
		void SetFreeDamping(float damping) const;

		/** @brief Sets whether the two bodies collide with each other while joined. */
		void SetCollisionEnabled(bool enabled) const;

		// ---- Limits ----

		/**
		 * @brief Limits the angle on both sides.
		 * @param min The lowest angle in radians.
		 * @param max The highest angle in radians.
		 * @param compliance The stops' inverse stiffness. 0 is a hard stop.
		 * @param restitution How much the joint bounces off the stops, from 0 to 1.
		 */
		void SetLimits(float min, float max, float compliance = 0.0f, float restitution = 0.0f) const;

		/** @brief Removes both limits. */
		void DisableLimits() const;

		/** @brief Gets the lower limit. */
		JointLimit GetMinLimit() const;

		/** @brief Sets the lower limit on its own, for a stop on one side only. */
		void SetMinLimit(const JointLimit& limit) const;

		/** @brief Gets the upper limit. */
		JointLimit GetMaxLimit() const;

		/** @brief Sets the upper limit on its own, for a stop on one side only. */
		void SetMaxLimit(const JointLimit& limit) const;

		// ---- Motor ----

		/** @brief Gets the motor. */
		JointMotor GetMotor() const;

		/** @brief Sets the motor. */
		void SetMotor(const JointMotor& motor) const;

		/**
		 * @brief Turns the joint toward an angle.
		 * @param angle The target angle, in radians.
		 * @param maxTorque The most torque the motor applies.
		 * @param compliance The inverse stiffness. 0 holds the target exactly; higher values act like a spring.
		 */
		void SetMotorPosition(float angle, float maxTorque = FLT_MAX, float compliance = 0.0f) const;

		/**
		 * @brief Turns the joint at a constant speed.
		 * @param speed The target speed, in radians per second.
		 * @param maxTorque The most torque the motor applies.
		 */
		void SetMotorVelocity(float speed, float maxTorque = FLT_MAX) const;

		/** @brief Turns the motor off. */
		void DisableMotor() const;

		// ---- State read-outs ----

		/** @brief Gets the angle about the hinge axis, in radians. */
		float GetAngle() const;

		/** @brief Gets the connected body's angular velocity about the hinge axis, relative to the main body, in radians per second. */
		float GetAngularVelocity() const;

		/** @brief Gets the distance between the anchors. 0 when the joint holds. */
		float GetSeparation() const;

		/** @brief Gets the angle between the frames' hinge axes, in radians. 0 when the joint holds. */
		float GetAxisMisalignment() const;

		// ---- Limit status ----

		/** @brief Returns `true` if the lower limit is enabled and the angle is at or below it, `false` otherwise. */
		bool IsAtMinLimit() const;

		/** @brief Returns `true` if the upper limit is enabled and the angle is at or above it, `false` otherwise. */
		bool IsAtMaxLimit() const;

	private:
		static constexpr JointType kJointType = JointType::HingeJoint;

		HingeJoint& GetInternalJoint() const;
		void GetFrames(Math::Quaternion& qA, Math::Quaternion& qB) const;

		void WakeAffectedBodies() const;
	};
}
