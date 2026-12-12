#pragma once

#include <QUANTA_API.h>
#include <Quanta/Joints/Refs/JointRefBase.h>
#include <Quanta/Joints/JointType.h>
#include <Quanta/Joints/JointCommon.h>

#include <cfloat>

namespace Quanta
{
	struct SliderJoint;

	/**
	 * @brief Reads and changes a slider joint in a world. Get one from PhysicsWorld::GetSliderJointRef.
	 *
	 * The frames' x axis is the slide axis, and the position along it is 0 where the anchors meet. Positions are the connected anchor's along the main frame's axis.
	 * A ref pairs the joint's handle with its world. It's cheap to copy and doesn't own the joint.
	 * When the joint doesn't exist, getters return a default value (zero, identity or `false`) and setters do nothing.
	 * @ingroup JointRefs
	 */
	class QUANTA_API SliderJointRef : public JointRefBase
	{
	public:
		/**
		 * @brief Creates a ref to the joint. Prefer PhysicsWorld::GetSliderJointRef.
		 * @param handle The joint's handle.
		 * @param physicsWorld The world the joint is in.
		 */
		SliderJointRef(JointHandle handle, PhysicsWorld* physicsWorld);

		/** @brief Returns whether the ref points to an existing slider joint. */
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
		 * @brief Sets the main body's frame. Moving a frame moves the axis and position 0 with it.
		 * @param anchor The frame, relative to the body's origin.
		 */
		void SetAnchor(const Math::Pose& anchor) const;

		/**
		 * @brief Sets the connected body's frame, or the world frame. Moving a frame moves the axis and position 0 with it.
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
		 * @brief Sets the damping of the motion the joint forbids: sideways motion and all rotation.
		 * @param damping The damping. Must be non-negative.
		 */
		void SetDamping(float damping) const;

		/** @brief Gets the damping of the motion the joint allows. */
		float GetFreeDamping() const;

		/**
		 * @brief Sets the damping of the sliding along the axis, including at the limits.
		 * @param damping The damping. Must be non-negative.
		 */
		void SetFreeDamping(float damping) const;

		/** @brief Sets whether the two bodies collide with each other while joined. */
		void SetCollisionEnabled(bool enabled) const;

		// ---- Limits ----

		/**
		 * @brief Limits the position on both sides.
		 * @param min The lowest position.
		 * @param max The highest position.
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
		 * @brief Moves the joint toward a position along the axis.
		 * @param position The target position.
		 * @param maxForce The most force the motor applies.
		 * @param compliance The inverse stiffness. 0 holds the target exactly; higher values act like a spring.
		 */
		void SetMotorPosition(float position, float maxForce = FLT_MAX, float compliance = 0.0f) const;

		/**
		 * @brief Moves the joint along the axis at a constant speed.
		 * @param speed The target speed, in distance per second.
		 * @param maxForce The most force the motor applies.
		 */
		void SetMotorVelocity(float speed, float maxForce = FLT_MAX) const;

		/** @brief Turns the motor off. */
		void DisableMotor() const;

		// ---- State read-outs ----

		/** @brief Gets the connected anchor's position along the slide axis. */
		float GetPosition() const;

		/** @brief Gets the anchors' relative velocity along the slide axis. */
		float GetVelocity() const;

		/** @brief Gets how far the connected anchor is off the slide axis. 0 when the joint holds. */
		float GetSidewaysError() const;

		/** @brief Gets the angle between the two frames, in radians. 0 when the joint holds. */
		float GetRotationError() const;

		// ---- Limit status ----

		/** @brief Returns `true` if the lower limit is enabled and the position is at or below it, `false` otherwise. */
		bool IsAtMinLimit() const;

		/** @brief Returns `true` if the upper limit is enabled and the position is at or above it, `false` otherwise. */
		bool IsAtMaxLimit() const;

	private:
		static constexpr JointType kJointType = JointType::SliderJoint;

		SliderJoint& GetInternalJoint() const;

		// The anchors in the world, and the slide axis (from A's frame, like the solver).
		void GetAnchors(Math::Vector3& pA, Math::Vector3& pB, Math::Vector3& axis) const;

		void WakeAffectedBodies() const;
	};
}
