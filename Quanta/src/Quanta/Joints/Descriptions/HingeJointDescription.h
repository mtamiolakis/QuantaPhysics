#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Joints/JointCommon.h>
#include <Quanta/Handles/RigidbodyHandle.h>

namespace Quanta
{
	/**
	 * @brief Describes a hinge joint: the bodies turn about one shared axis, like a door.
	 *
	 * The frames' x axis is the hinge axis, and their y axes mark angle 0.
	 * Pass it to PhysicsWorld::AddHingeJoint.
	 * @ingroup JointDescriptions
	 */
	struct HingeJointDescription
	{
	private:
		RigidbodyHandle body = -1;
		Math::Pose anchor = Math::Pose::Identity();
		RigidbodyHandle connectedBody = -1;
		Math::Pose connectedAnchor = Math::Pose::Identity();

		float compliance = 0.0f;

	public:
		float damping = 0.02f;			///< Damps the motion the joint forbids: the anchors coming apart and rotation off the axis. Works with `compliance`.
		float freeDamping = 0.0f;		///< Damps the turning about the axis, including at the limits.
		bool enableCollision = false;	///< Whether the two bodies collide with each other while joined.

		float breakForce = FLT_MAX;		///< The force above which the joint reports a break. Never by default.
		float breakTorque = FLT_MAX;	///< The torque above which the joint reports a break. Never by default.

		JointLimit minLimit = {};	///< The lower angle limit, in radians.
		JointLimit maxLimit = {};	///< The upper angle limit, in radians.

		JointMotor motor = {};	///< The motor that turns the joint about its axis. Off by default.

		/**
		 * @brief Describes a joint between a body and the world.
		 * @param body The body.
		 * @param anchor The body's frame, relative to its origin.
		 * @param connectedAnchor The frame in the world, in world space.
		 * @param compliance The inverse stiffness. 0 is rigid.
		 */
		HingeJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const Math::Pose& connectedAnchor, float compliance = 0.0f)
			: body(body), anchor(anchor), connectedAnchor(connectedAnchor), compliance(compliance)
		{}

		/**
		 * @brief Describes a joint between two bodies.
		 * @param body The main body.
		 * @param anchor The main body's frame, relative to its origin.
		 * @param connectedBody The connected body.
		 * @param connectedAnchor The connected body's frame, relative to its origin.
		 * @param compliance The inverse stiffness. 0 is rigid.
		 */
		HingeJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const RigidbodyHandle connectedBody, const Math::Pose& connectedAnchor, float compliance = 0.0f)
			: body(body), anchor(anchor), connectedBody(connectedBody), connectedAnchor(connectedAnchor), compliance(compliance)
		{}

		/**
		 * @brief Limits the angle about the axis.
		 * @param min The lowest angle, in radians.
		 * @param max The highest angle, in radians.
		 * @param limitCompliance The stops' inverse stiffness. 0 is a hard stop.
		 * @param restitution How much the joint bounces off the stops, from 0 to 1.
		 */
		void SetLimits(float min, float max, float limitCompliance = 0.0f, float restitution = 0.0f)
		{
			minLimit = { true, restitution, min, limitCompliance };
			maxLimit = { true, restitution, max, limitCompliance };
		}

		/**
		 * @brief Turns the joint toward an angle.
		 * @param angle The target angle, in radians.
		 * @param maxTorque The most torque the motor applies.
		 * @param motorCompliance The inverse stiffness. 0 holds the target exactly; higher values act like a spring.
		 */
		void SetMotorPosition(float angle, float maxTorque = FLT_MAX, float motorCompliance = 0.0f)
		{
			motor = { JointMotor::Mode::Position, angle, maxTorque, motorCompliance };
		}

		/**
		 * @brief Turns the joint at a constant speed.
		 * @param speed The target speed, in radians per second.
		 * @param maxTorque The most torque the motor applies.
		 */
		void SetMotorVelocity(float speed, float maxTorque = FLT_MAX)
		{
			motor = { JointMotor::Mode::Velocity, speed, maxTorque, 0.0f };
		}

		/** @brief Turns the motor off. */
		void DisableMotor()
		{
			motor.mode = JointMotor::Mode::Off;
		}

		/** @brief Gets the main body. */
		RigidbodyHandle GetBody() const { return body; }

		/** @brief Gets the main body's frame, relative to its origin. */
		const Math::Pose& GetAnchor() const { return anchor; }

		/** @brief Gets the connected body, or an invalid handle for the world. */
		RigidbodyHandle GetConnectedBody() const { return connectedBody; }

		/** @brief Gets the connected body's frame, relative to its origin, or the world frame in world space. */
		const Math::Pose& GetConnectedAnchor() const { return connectedAnchor; }

		/** @brief Gets the inverse stiffness. */
		float GetCompliance() const { return compliance; }
	};
}