#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Joints/JointCommon.h>
#include <Quanta/Handles/RigidbodyHandle.h>

namespace Quanta
{
	struct HingeJointDescription
	{
	private:
		RigidbodyHandle body = -1;
		Math::Pose anchor = Math::Pose::Identity();
		RigidbodyHandle connectedBody = -1;
		Math::Pose connectedAnchor = Math::Pose::Identity();

		float compliance = 0.0f;

	public:
		float linearDamping = 0.02f;
		float angularDamping = 0.02f;
		bool enableCollision = false;

		// The joint reports a break above this force (N) or torque (N m). Never by default.
		float breakForce = FLT_MAX;
		float breakTorque = FLT_MAX;

		// Angle limits about the axis, in radians, B relative to A.
		JointLimit minLimit = {};
		JointLimit maxLimit = {};

		JointMotor motor = {};

		// The body turns about the world at the anchor (relative to the body's origin).
		HingeJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const Math::Pose& connectedAnchor, float compliance = 0.0f)
			: body(body), anchor(anchor), connectedAnchor(connectedAnchor), compliance(compliance)
		{}

		// Two bodies joined at their anchors (each relative to its own body's origin).
		HingeJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const RigidbodyHandle connectedBody, const Math::Pose& connectedAnchor, float compliance = 0.0f)
			: body(body), anchor(anchor), connectedBody(connectedBody), connectedAnchor(connectedAnchor), compliance(compliance)
		{}

		// Limits the angle to [min, max] radians.
		void SetLimits(float min, float max, float limitCompliance = 0.0f, float restitution = 0.0f)
		{
			minLimit = { true, restitution, min, limitCompliance };
			maxLimit = { true, restitution, max, limitCompliance };
		}

		// Turns toward 'angle' radians. 'maxTorque' caps how hard; 'motorCompliance' > 0 makes it a spring.
		void SetMotorPosition(float angle, float maxTorque = FLT_MAX, float motorCompliance = 0.0f)
		{
			motor = { JointMotor::Mode::Position, angle, maxTorque, motorCompliance };
		}

		// Turns at 'speed' radians per second, with at most 'maxTorque'.
		void SetMotorVelocity(float speed, float maxTorque = FLT_MAX)
		{
			motor = { JointMotor::Mode::Velocity, speed, maxTorque, 0.0f };
		}

		void DisableMotor()
		{
			motor.mode = JointMotor::Mode::Off;
		}

		RigidbodyHandle GetBody() const { return body; }
		const Math::Pose& GetAnchor() const { return anchor; }
		RigidbodyHandle GetConnectedBody() const { return connectedBody; }
		const Math::Pose& GetConnectedAnchor() const { return connectedAnchor; }
		float GetCompliance() const { return compliance; }
	};
}