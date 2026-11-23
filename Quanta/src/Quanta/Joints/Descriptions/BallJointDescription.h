#pragma once

#include <stdint.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/RigidbodyHandle.h>

#include <Quanta/Joints/JointCommon.h>

namespace Quanta
{
	struct BallJointDescription
	{
	public:
		// How the swing bounds around y and z combine.
		enum class SwingShape : uint8_t
		{
			Cone,
			Pyramid    // A rectangle of allowed directions, with corners.
		};

	private:
		RigidbodyHandle body = -1;
		Math::Pose anchor = Math::Pose::Identity();
		RigidbodyHandle connectedBody = -1;                     // -1: the world
		Math::Pose connectedAnchor = Math::Pose::Identity();

		float compliance = 0.0f;                                // Positional compliance

	public:
		bool enableCollision = false; // Should the two bodies of the constraint collide?

		// The joint reports a break above this force (N) or torque (N m). Never by default.
		float breakForce = FLT_MAX;
		float breakTorque = FLT_MAX;

		// Optional limits, all off by default (a free ball joint). Angles in radians, min sides negative.
		// Swing around y tilts the x axis toward z, swing around z tilts it toward y.
		SwingShape swingShape = SwingShape::Cone;
		JointLimit swingYMin = {};
		JointLimit swingYMax = {};
		JointLimit swingZMin = {};
		JointLimit swingZMax = {};

		// Twist: rotation about the x axis.
		JointLimit twistMin = {};
		JointLimit twistMax = {};

		// The body hangs from the local anchor 'anchor' connected to the world anchor 'connectedAnchor'
		BallJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const Math::Pose& connectedAnchor, float compliance = 0.0f)
			: body(body), anchor(anchor), connectedAnchor(connectedAnchor), compliance(compliance)
		{}

		// Two bodies joined at their anchors (each relative to its own body's origin).
		BallJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const RigidbodyHandle connectedBody, const Math::Pose& connectedAnchor, float compliance = 0.0f)
			: body(body), anchor(anchor), connectedBody(connectedBody), connectedAnchor(connectedAnchor), compliance(compliance)
		{}

		// A round cone: the x axes may tilt apart by up to 'halfAngle' in any direction.
		void SetSwingLimit(float halfAngle, float limitCompliance = 0.0f, float restitution = 0.0f)
		{
			SetSwingLimits(-halfAngle, halfAngle, -halfAngle, halfAngle, limitCompliance, restitution);
		}

		// Any cone: separate bounds in each direction (e.g. a shoulder lifts the arm far forward but little backward).
		void SetSwingLimits(float yMin, float yMax, float zMin, float zMax, float limitCompliance = 0.0f, float restitution = 0.0f)
		{
			swingYMin = { true, restitution, yMin, limitCompliance };
			swingYMax = { true, restitution, yMax, limitCompliance };
			swingZMin = { true, restitution, zMin, limitCompliance };
			swingZMax = { true, restitution, zMax, limitCompliance };
		}

		// Limits the twist about the x axis to [min, max].
		void SetTwistLimit(float min, float max, float limitCompliance = 0.0f, float restitution = 0.0f)
		{
			twistMin = { true, restitution, min, limitCompliance };
			twistMax = { true, restitution, max, limitCompliance };
		}

		RigidbodyHandle GetBody() const { return body; }
		const Math::Pose& GetAnchor() const { return anchor; }
		RigidbodyHandle GetConnectedBody() const { return connectedBody; }
		const Math::Pose& GetConnectedAnchor() const { return connectedAnchor; }
		float GetCompliance() const { return compliance; }
	};
}