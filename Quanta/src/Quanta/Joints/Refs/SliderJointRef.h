#pragma once

#include <QUANTA_API.h>
#include <Quanta/Joints/Refs/JointRefBase.h>
#include <Quanta/Joints/JointType.h>
#include <Quanta/Joints/JointCommon.h>

#include <cfloat>

namespace Quanta
{
	struct SliderJoint;

	// Reads and changes a slider joint while it's in the world. Distances in metres, B relative to A, along A's slide axis.
	// The frames' x axis is the slide axis; the position along it is 0 when the anchors meet.
	class QUANTA_API SliderJointRef : public JointRefBase
	{
	public:
		SliderJointRef(JointHandle handle, PhysicsWorld* physicsWorld);

		// Is the handle valid (the joint exists and is a slider joint)?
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
		/// <returns>The connected body of the joint or an invalid handle if no such body exists.</returns>
		RigidbodyHandle GetConnectedBody() const;

		/// <summary>
		/// Gets the anchor frame.
		/// </summary>
		/// <returns>The anchor frame, relative to the main body's origin.</returns>
		Math::Pose GetAnchor() const;

		/// <summary>
		/// Gets the anchor frame of the connected body (relative to its origin).
		/// If no connected body exists, gets the world anchor frame.
		/// </summary>
		/// <returns>
		/// The anchor frame of the connected body, relative to its origin.
		/// If no connected body exists, the world anchor frame.
		/// </returns>
		Math::Pose GetConnectedAnchor() const;

		/// <summary>
		/// Sets the anchor frame of the body. Moving a frame moves the slide axis and position 0 with it.
		/// </summary>
		/// <param name="anchor">The anchor frame relative to the body's origin.</param>
		void SetAnchor(const Math::Pose& anchor) const;

		/// <summary>
		/// Sets the world or connected body anchor frame.
		/// </summary>
		/// <param name="anchor">
		/// The anchor frame in world space, if no connected body exists,
		/// or the anchor frame relative to the connected body's origin.
		/// </param>
		void SetConnectedAnchor(const Math::Pose& anchor) const;

		// ---- Parameters ----
		float GetCompliance() const;
		void SetCompliance(float compliance) const;
		float GetLinearDamping() const;              // of the sideways motion the slider forbids, not along its axis
		void SetLinearDamping(float damping) const;
		float GetAngularDamping() const;             // of the rotation (all of it is forbidden)
		void SetAngularDamping(float damping) const;

		// false: the two bodies don't collide while joined.
		void SetCollisionEnabled(bool enabled) const;

		// ---- Limits ----
		void SetLimits(float min, float max, float compliance = 0.0f, float restitution = 0.0f) const;
		void DisableLimits() const;

		// Each side on its own (e.g. only a stop when pushed in).
		JointLimit GetMinLimit() const;
		void SetMinLimit(const JointLimit& limit) const;
		JointLimit GetMaxLimit() const;
		void SetMaxLimit(const JointLimit& limit) const;

		// ---- Motor ----
		JointMotor GetMotor() const;
		void SetMotor(const JointMotor& motor) const;

		// Moves toward 'position' metres. 'maxForce' caps how hard; 'compliance' > 0 makes it a spring.
		void SetMotorPosition(float position, float maxForce = FLT_MAX, float compliance = 0.0f) const;

		// Moves at 'speed' metres per second, with at most 'maxForce'.
		void SetMotorVelocity(float speed, float maxForce = FLT_MAX) const;

		void DisableMotor() const;

		// ---- State read-outs ----

		/// <summary>
		/// Gets the position along the slide axis.
		/// </summary>
		/// <returns>The distance in metres of the connected anchor from the main anchor, along the axis.</returns>
		float GetPosition() const;

		/// <summary>
		/// Gets the velocity along the slide axis.
		/// </summary>
		/// <returns>The relative velocity of the anchors along the axis, in metres per second.</returns>
		float GetVelocity() const;

		/// <summary>
		/// Gets how far the connected anchor is off the slide axis.
		/// </summary>
		/// <returns>The sideways distance in metres: 0 when the joint holds.</returns>
		float GetSidewaysError() const;

		/// <summary>
		/// Gets the angle between the two frames.
		/// </summary>
		/// <returns>The angle in radians: 0 when the joint holds.</returns>
		float GetRotationError() const;

		// ---- Limit status ----

		/// <summary>
		/// Gets if the slider is currently at the min limit.
		/// </summary>
		/// <returns>true if the slider is currently at the min limit.</returns>
		bool IsAtMinLimit() const;

		/// <summary>
		/// Gets if the slider is currently at the max limit.
		/// </summary>
		/// <returns>true if the slider is currently at the max limit.</returns>
		bool IsAtMaxLimit() const;

	private:
		static constexpr JointType kJointType = JointType::SliderJoint;

		SliderJoint& GetInternalJoint() const;

		// The anchors in the world, and the slide axis (from A's frame, like the solver).
		void GetAnchors(Math::Vector3& pA, Math::Vector3& pB, Math::Vector3& axis) const;

		void WakeAffectedBodies() const;
	};
}
