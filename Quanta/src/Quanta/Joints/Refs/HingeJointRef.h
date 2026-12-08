#pragma once

#include <QUANTA_API.h>
#include <Quanta/Joints/Refs/JointRefBase.h>
#include <Quanta/Joints/JointType.h>
#include <Quanta/Joints/JointCommon.h>

#include <cfloat>

namespace Quanta
{
	struct HingeJoint;

	// Reads and changes a hinge joint while it's in the world. Angles in radians, B's frame relative to A's.
	// The frames' x axis is the hinge axis; their y axes mark angle 0.
	class QUANTA_API HingeJointRef : public JointRefBase
	{
	public:
		HingeJointRef(JointHandle handle, PhysicsWorld* physicsWorld);

		// Is the handle valid (the joint exists and is a hinge joint)?
		bool IsValid() const override;
		JointType GetType() const override;

		// ---- Connection ----

		/// <summary>
		/// Gets the main body of the joint.
		/// </summary>
		/// <returns>The main body of the joint.</returns>
		RigidbodyHandle GetBody() const;

		/// <summary>
		/// Gets the connected body of the joint.
		/// </summary>
		/// <returns>The connected body of the joint or an invalid handle of no such body exists.</returns>
		RigidbodyHandle GetConnectedBody() const;

		/// <summary>
		/// Gets the anchor frame
		/// </summary>
		/// <returns>The anchor frame, relative to the main body's origin.</returns>
		Math::Pose GetAnchor() const;

		/// <summary>
		/// Gets the anchor frame of the connected body (relative to its origin).
		/// If no connected body exists, gets the world anchor frame.
		/// </summary>
		/// <returns>
		/// The anchor frame of the connected body, relative to its origin.
		/// If no connected body exists, gets the world anchor frame.
		/// </returns>
		Math::Pose GetConnectedAnchor() const;

		/// <summary>
		/// Sets the anchor frame of the body.
		/// </summary>
		/// <param name="anchor">The anchor frame relative to the body's origin.</param>
		void SetAnchor(const Math::Pose& anchor) const;

		/// <summary>
		/// Sets the world or connected body anchor frame.
		/// </summary>
		/// <param name="anchor">
		/// The anchor frame in world space, if no connected body exists,
		/// or the anchor frame relative the connected body's origin.
		/// </param>
		void SetConnectedAnchor(const Math::Pose& anchor) const;

		// ---- Parameters ----
		float GetCompliance() const;
		void SetCompliance(float compliance) const;
		float GetLinearDamping() const;              // at the point
		void SetLinearDamping(float damping) const;
		float GetAngularDamping() const;             // of the rotation the hinge forbids, not about its axis
		void SetAngularDamping(float damping) const;

		// false: the two bodies don't collide while joined.
		void SetCollisionEnabled(bool enabled) const;

		// ---- Limits ----
		void SetLimits(float min, float max, float compliance = 0.0f, float restitution = 0.0f) const;
		void DisableLimits() const;

		// Each side on its own (e.g. only a stop when opening).
		JointLimit GetMinLimit() const;
		void SetMinLimit(const JointLimit& limit) const;
		JointLimit GetMaxLimit() const;
		void SetMaxLimit(const JointLimit& limit) const;

		// ---- Motor ----
		JointMotor GetMotor() const;
		void SetMotor(const JointMotor& motor) const;

		// Turns toward 'angle'. 'maxTorque' caps how hard; 'compliance' > 0 makes it a spring.
		void SetMotorPosition(float angle, float maxTorque = FLT_MAX, float compliance = 0.0f) const;

		// Turns at 'speed' radians per second, with at most 'maxTorque'.
		void SetMotorVelocity(float speed, float maxTorque = FLT_MAX) const;

		void DisableMotor() const;

		// ---- State read-outs ----
		
		/// <summary>
		/// Gets the Hinge Axis Angle.
		/// </summary>
		/// <returns>The angle in radians.</returns>
		float GetAngle() const;

		/// <summary>
		/// Gets the anuglar velocity about the hinge axis.
		/// </summary>
		/// <returns>The angular velocity.</returns>
		float GetAngularVelocity() const;

		/// <summary>
		/// Gets the distance between the anchors.
		/// </summary>
		/// <returns>The distance between the anchors.</returns>
		float GetSeparation() const;

		/// <summary>
		/// Gets the angle between the frames' axes.
		/// </summary>
		/// <returns>The angle in radians between the frames' axes.</returns>
		float GetAxisMisalignment() const;

		// ---- Limit status ----

		/// <summary>
		/// Gets if the hinge is currently at the min limit.
		/// </summary>
		/// <returns>true if the hinge is currently at the min limit.</returns>
		bool IsAtMinLimit() const;

		/// <summary>
		/// Gets if the hinge is currently at the max limit.
		/// </summary>
		/// <returns>true if the hinge is currently at the max limit.</returns>
		bool IsAtMaxLimit() const;

	private:
		static constexpr JointType kJointType = JointType::HingeJoint;

		HingeJoint& GetInternalJoint() const;
		void GetFrames(Math::Quaternion& qA, Math::Quaternion& qB) const;

		void WakeAffectedBodies() const;
	};
}
