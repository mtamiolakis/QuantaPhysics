#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Joints/JointCommon.h>
#include <Quanta/Handles/RigidbodyHandle.h>

namespace Quanta
{
	/**
	 * @brief Describes a slider joint: the bodies slide along one shared axis without turning, like a drawer.
	 *
	 * The frames' x axis is the slide axis, and the position along it is 0 where the anchors meet.
	 * Pass it to PhysicsWorld::AddSliderJoint.
	 * @ingroup JointDescriptions
	 */
	struct SliderJointDescription
	{
	private:
		RigidbodyHandle body = -1;
		Math::Pose anchor = Math::Pose::Identity();
		RigidbodyHandle connectedBody = -1;
		Math::Pose connectedAnchor = Math::Pose::Identity();

		float compliance = 0.0f;

	public:
		float damping = 0.02f;			///< Damps the motion the joint forbids: sideways motion and all rotation. Works with `compliance`.
		float freeDamping = 0.0f;		///< Damps the sliding along the axis, including at the limits.
		bool enableCollision = false;	///< Whether the two bodies collide with each other while joined.

		float breakForce = FLT_MAX;		///< The force above which the joint reports a break. Never by default.
		float breakTorque = FLT_MAX;	///< The torque above which the joint reports a break. Never by default.

		JointLimit minLimit = {};	///< The lower position limit along the axis.
		JointLimit maxLimit = {};	///< The upper position limit along the axis.

		JointMotor motor = {};	///< The motor that moves the joint along its axis. Off by default.

		/**
		 * @brief Describes a joint between a body and the world.
		 * @param body The body.
		 * @param anchor The body's frame, relative to its origin.
		 * @param connectedAnchor The frame in the world, in world space.
		 * @param compliance The inverse stiffness. 0 is rigid.
		 */
		SliderJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const Math::Pose& connectedAnchor, float compliance = 0.0f)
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
		SliderJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const RigidbodyHandle connectedBody, const Math::Pose& connectedAnchor, float compliance = 0.0f)
			: body(body), anchor(anchor), connectedBody(connectedBody), connectedAnchor(connectedAnchor), compliance(compliance)
		{}

		/**
		 * @brief Limits the position along the axis.
		 * @param min The lowest position.
		 * @param max The highest position.
		 * @param limitCompliance The stops' inverse stiffness. 0 is a hard stop.
		 * @param restitution How much the joint bounces off the stops, from 0 to 1.
		 */
		void SetLimits(float min, float max, float limitCompliance = 0.0f, float restitution = 0.0f)
		{
			minLimit = { true, restitution, min, limitCompliance };
			maxLimit = { true, restitution, max, limitCompliance };
		}

		/**
		 * @brief Moves the joint toward a position along the axis.
		 * @param position The target position.
		 * @param maxForce The most force the motor applies.
		 * @param motorCompliance The inverse stiffness. 0 holds the target exactly; higher values act like a spring.
		 */
		void SetMotorPosition(float position, float maxForce = FLT_MAX, float motorCompliance = 0.0f)
		{
			motor = { JointMotor::Mode::Position, position, maxForce, motorCompliance };
		}

		/**
		 * @brief Moves the joint along the axis at a constant speed.
		 * @param speed The target speed, in distance per second.
		 * @param maxForce The most force the motor applies.
		 */
		void SetMotorVelocity(float speed, float maxForce = FLT_MAX)
		{
			motor = { JointMotor::Mode::Velocity, speed, maxForce, 0.0f };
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