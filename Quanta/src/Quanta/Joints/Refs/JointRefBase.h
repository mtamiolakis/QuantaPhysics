#pragma once

#include <QUANTA_API.h>

#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Joints/JointType.h>
#include <Quanta/Joints/JointMemoryLocation.h>
#include <Quanta/Math/Math.h>

namespace Quanta
{
	class PhysicsWorld;
	struct RigidbodyState;
	struct RigidbodyVelocity;

	class QUANTA_API JointRefBase
	{
	public:
		virtual ~JointRefBase() = default;

		JointHandle GetHandle() const { return handle; }
		virtual JointType GetType() const = 0;

		// Is the joint still in the world?
		virtual bool IsValid() const;

		// --- Breaking ---

		// The force above which the joint reports a break.
		// Note that the joint only reports the break, the user must handle it (destroy the joint) if needed.
		float GetBreakForce() const;
		void SetBreakForce(float force) const;

		// The torque above which the joint reports a break.
		// Note that the joint only reports the break, the user must handle it (destroy the joint) if needed.
		float GetBreakTorque() const;
		void SetBreakTorque(float torque) const;

		// The force the joint applied to its first side, averaged over the last step. Zero while it sleeps.
		Math::Vector3 GetReactionForce() const;

		// The torque the joint applied to its first side, averaged over the last step. Zero while it sleeps.
		Math::Vector3 GetReactionTorque() const;

	protected:
		JointRefBase(JointHandle handle, PhysicsWorld* physicsWorld);

		JointHandle handle;
		PhysicsWorld* physicsWorld;

		// --- Joint Internal Helpers ---
		const JointMemoryLocation& GetMemoryLocation() const;

		// --- Rigidbody helpers ---
		// nullptr for the world (an invalid handle) or a removed body.
		const RigidbodyState* GetRigidbodyState(RigidbodyHandle body) const;
		const RigidbodyVelocity* GetRigidbodyVelocity(RigidbodyHandle body) const;

		// Frames are stored in the body's mass frame; users give and get them relative to the body's origin.
		Math::Pose MassToBody(RigidbodyHandle body, const Math::Pose& massFrame) const;
		Math::Pose BodyToMass(RigidbodyHandle body, const Math::Pose& bodyFrame) const;

		// The collision filter owner of a joint side: none for the world (an invalid handle).
		static OwnerHandle OwnerOf(RigidbodyHandle body);

		// Ignores (or stops ignoring) collisions between the two bodies while the joint exists.
		void SetIgnoreJointColliders(OwnerHandle bodyA, OwnerHandle bodyB, bool ignore) const;
	};
}
