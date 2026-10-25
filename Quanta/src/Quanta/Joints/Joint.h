#pragma once

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Math/Math.h>
#include <Quanta/Joints/JointDescription.h>

namespace Quanta
{
	enum class JointType : uint16_t
	{
		LinkSoftWorld,
		LinkSoftSoft,
		LinkRigidWorld,
		LinkRigidRigid,
		LinkSoftRigid,
		FixedJoint,
		BallJoint,
		HingeJoint,
		SliderJoint
	};

	struct LinkJoint_SoftWorld
	{
		SoftbodyHandle body;
		int pIndex;

		Math::Vector3 worldAnchor;

		float length;
		float compliance;
		float damping = 0.0f;
	};

	struct LinkJoint_SoftSoft
	{
		SoftbodyHandle bodyA;
		int pIndexA;

		SoftbodyHandle bodyB;
		int pIndexB;

		float length;
		float compliance;
		float damping = 0.0f;
	};

	struct LinkJoint_RigidWorld
	{
		RigidbodyHandle body;
		Math::Vector3 anchor; // Local, in body's mass frame

		Math::Vector3 worldAnchor;

		float length;
		float compliance;
		float damping = 0.0f;
	};

	struct LinkJoint_RigidRigid
	{
		RigidbodyHandle bodyA;
		Math::Vector3 localAnchorA;  // Local, in body's mass frame

		RigidbodyHandle bodyB;
		Math::Vector3 localAnchorB;  // Local, in body's mass frame

		float length;
		float compliance;
		float damping = 0.0f;
	};

	struct LinkJoint_SoftRigid
	{
		SoftbodyHandle sb;
		int pIndexSb;

		RigidbodyHandle rb;
		Math::Vector3 localAnchorRb;  // Local, in body's mass frame

		float length;
		float compliance;
		float damping = 0.0f;
	};

	struct FixedJoint
	{
		RigidbodyHandle bodyA;
		Math::Pose localAnchorA;  // Local, in body's mass frame

		RigidbodyHandle bodyB;
		Math::Pose localAnchorB;  // Local, in body's mass frame

		float compliance;

		float linearDamping;
		float angularDamping;
	};

	struct BallJoint
	{
		RigidbodyHandle bodyA;
		Math::Pose localAnchorA;  // Local, in body's mass frame. x: the swing/twist axis

		RigidbodyHandle bodyB;
		Math::Pose localAnchorB;  // Local, in body's mass frame

		float compliance;

		BallJointDescription::SwingShape swingShape;
		JointLimit swingYMin, swingYMax, swingZMin, swingZMax;
		JointLimit twistMin, twistMax;

		float linearDamping = 0.0f;
	};

	struct HingeJoint
	{
		RigidbodyHandle bodyA;
		Math::Pose localAnchorA;  // Local, in body's mass frame. x: the hinge axis, y: angle 0

		RigidbodyHandle bodyB;
		Math::Pose localAnchorB;  // Local, in body's mass frame

		float compliance;
		float linearDamping;
		float angularDamping;

		JointLimit minLimit, maxLimit;
		JointMotor motor;

		static float HingeAngle(const Math::Quaternion& qA, const Math::Quaternion& qB, Math::Vector3& outAxis)
		{
			using Math::Vector3;

			outAxis = qA.Rotate(Vector3(1.0f, 0.0f, 0.0f));
			const Vector3 refA = qA.Rotate(Vector3(0.0f, 1.0f, 0.0f));
			const Vector3 refB = qB.Rotate(Vector3(0.0f, 1.0f, 0.0f));

			return std::atan2(Vector3::Dot(Vector3::Cross(refA, refB), outAxis), Vector3::Dot(refA, refB));
		}
	};

	struct SliderJoint
	{
		RigidbodyHandle bodyA;
		Math::Pose localAnchorA;  // Local, in body's mass frame. x: the slide axis

		RigidbodyHandle bodyB;
		Math::Pose localAnchorB;  // Local, in body's mass frame

		float compliance;
		float linearDamping;
		float angularDamping;

		JointLimit minLimit, maxLimit;
		JointMotor motor;
	};
}