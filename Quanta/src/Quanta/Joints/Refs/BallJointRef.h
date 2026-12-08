#pragma once

#include <QUANTA_API.h>
#include <Quanta/Joints/Refs/JointRefBase.h>
#include <Quanta/Joints/JointType.h>
#include <Quanta/Joints/JointCommon.h>
#include <Quanta/Joints/Descriptions/BallJointDescription.h>

namespace Quanta
{
	struct BallJoint;

	// Reads and changes a ball joint while it's in the world. Angles in radians, B's frame relative to A's.
	// The frames' x axis is the swing/twist axis: twist turns about it, swing tilts it.
	class QUANTA_API BallJointRef : public JointRefBase
	{
	public:
		BallJointRef(JointHandle handle, PhysicsWorld* physicsWorld);

		// Is the handle valid (the joint exists and is a ball joint)?
		bool IsValid() const override;
		JointType GetType() const override;

		// ---- Connection ----
		RigidbodyHandle GetBody() const;

		// Gets the connected rigidbody.
		// If the joint does not have a connected rigidbody, an invalid handle is returned.
		RigidbodyHandle GetConnectedBody() const;

		// The anchor frames, relative to each body's origin (in the world for a world side).
		// Moving a frame moves the limits' neutral pose with it.
		Math::Pose GetAnchor() const;
		Math::Pose GetConnectedAnchor() const;
		void SetAnchor(const Math::Pose& anchor) const;
		void SetConnectedAnchor(const Math::Pose& anchor) const;

		// ---- Parameters ----
		float GetCompliance() const;
		void SetCompliance(float compliance) const;
		float GetLinearDamping() const;
		void SetLinearDamping(float damping) const;

		// false: the two bodies don't collide while joined.
		void SetCollisionEnabled(bool enabled) const;

		// ---- Swing limits ----
		BallJointDescription::SwingShape GetSwingShape() const;
		void SetSwingShape(BallJointDescription::SwingShape shape) const;

		// Set swing limit a round cone
		void SetSwingLimit(float halfAngle, float compliance = 0.0f, float restitution = 0.0f) const;

		void SetSwingLimits(float yMin, float yMax, float zMin, float zMax, float compliance = 0.0f, float restitution = 0.0f) const;

		void DisableSwingLimits() const;

		// Each side on its own (e.g. only limit swinging forward).
		JointLimit GetSwingYMin() const;
		void SetSwingYMin(const JointLimit& limit) const;
		JointLimit GetSwingYMax() const;
		void SetSwingYMax(const JointLimit& limit) const;
		JointLimit GetSwingZMin() const;
		void SetSwingZMin(const JointLimit& limit) const;
		JointLimit GetSwingZMax() const;
		void SetSwingZMax(const JointLimit& limit) const;

		// ---- Twist limits ----
		void SetTwistLimit(float min, float max, float compliance = 0.0f, float restitution = 0.0f) const;
		void DisableTwistLimit() const;
		JointLimit GetTwistMin() const;
		void SetTwistMin(const JointLimit& limit) const;
		JointLimit GetTwistMax() const;
		void SetTwistMax(const JointLimit& limit) const;

		// ---- State read-outs ----
		Math::Quaternion GetRelativeRotation() const;        // B's frame in A's frame (= swing * twist)
		float GetTwistAngle() const;                         // about the x axis
		Math::Vector3 GetSwingAngles() const;                // (0, around y, around z): what the swing limits compare against
		float GetSwingAngle() const;                         // the total tilt of the x axis, whatever its direction
		Math::Vector3 GetRelativeAngularVelocity() const;    // B relative to A, in A's frame
		float GetSeparation() const;                         // the distance between the anchors: 0 when the joint holds

		// ---- Limit status ----
		bool IsAtSwingLimit() const;
		bool IsAtTwistLimit() const;

	private:
		static constexpr JointType kJointType = JointType::BallJoint;

		BallJoint& GetInternalJoint() const;
		void GetFrames(Math::Quaternion& qA, Math::Quaternion& qB) const;

		void WakeAffectedBodies() const;
	};
}
