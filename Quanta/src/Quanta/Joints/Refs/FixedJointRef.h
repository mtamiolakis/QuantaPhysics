#pragma once

#include <QUANTA_API.h>
#include <Quanta/Joints/Refs/JointRefBase.h>
#include <Quanta/Joints/JointType.h>

namespace Quanta
{
	struct FixedJoint;

	// Reads and changes a fixed joint while it's in the world: the two frames are held together, in position and rotation.
	class QUANTA_API FixedJointRef : public JointRefBase
	{
	public:
		FixedJointRef(JointHandle handle, PhysicsWorld* physicsWorld);

		// Is the handle valid (the joint exists and is a fixed joint)?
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
		/// Sets the anchor frame of the body. The joint then holds the bodies so that the frames meet.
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
		float GetLinearDamping() const;              // of the anchors' relative motion
		void SetLinearDamping(float damping) const;
		float GetAngularDamping() const;             // of the bodies' relative rotation
		void SetAngularDamping(float damping) const;

		// false: the two bodies don't collide while joined.
		void SetCollisionEnabled(bool enabled) const;

		// ---- State read-outs ----

		/// <summary>
		/// Gets the connected frame's rotation relative to the main frame.
		/// </summary>
		/// <returns>The relative rotation: identity when the joint holds.</returns>
		Math::Quaternion GetRelativeRotation() const;

		/// <summary>
		/// Gets the distance between the anchors.
		/// </summary>
		/// <returns>The distance between the anchors: 0 when the joint holds.</returns>
		float GetSeparation() const;

		/// <summary>
		/// Gets the angle between the two frames.
		/// </summary>
		/// <returns>The angle in radians: 0 when the joint holds.</returns>
		float GetRotationError() const;

	private:
		static constexpr JointType kJointType = JointType::FixedJoint;

		FixedJoint& GetInternalJoint() const;
		void GetFrames(Math::Quaternion& qA, Math::Quaternion& qB) const;

		void WakeAffectedBodies() const;
	};
}
