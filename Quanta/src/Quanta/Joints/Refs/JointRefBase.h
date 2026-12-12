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

	/**
	 * @brief The parts every joint ref shares: the handle, breaking and the reaction force.
	 *
	 * Changing a joint through a ref wakes its bodies, except for its damping and break limits.
	 * @ingroup JointRefs
	 */
	class QUANTA_API JointRefBase
	{
	public:
		virtual ~JointRefBase() = default;

		/** @brief Gets the joint's handle. */
		JointHandle GetHandle() const { return handle; }

		/** @brief Gets the joint's type. */
		virtual JointType GetType() const = 0;

		/** @brief Returns whether the ref points to an existing joint of its type. */
		virtual bool IsValid() const;

		// --- Breaking ---

		/** @brief Gets the force above which the joint reports a break. */
		float GetBreakForce() const;

		/**
		 * @brief Sets the force above which the joint reports a break.
		 *
		 * The joint isn't removed when it breaks. Remove it on its break event if needed.
		 *
		 * @param force The force. Must be non-negative. `FLT_MAX` never breaks.
		 * @see PhysicsWorld::GetJointEvents
		 */
		void SetBreakForce(float force) const;

		/** @brief Gets the torque above which the joint reports a break. */
		float GetBreakTorque() const;

		/**
		 * @brief Sets the torque above which the joint reports a break.
		 *
		 * The joint isn't removed when it breaks. Remove it on its break event if needed.
		 *
		 * @param torque The torque. Must be non-negative. `FLT_MAX` never breaks.
		 * @see PhysicsWorld::GetJointEvents
		 */
		void SetBreakTorque(float torque) const;

		/** @brief Gets the force the joint applied to its main body, averaged over the last step, in world space. Zero while it sleeps. */
		Math::Vector3 GetReactionForce() const;

		/** @brief Gets the torque the joint applied to its main body, averaged over the last step, in world space. Zero while it sleeps. */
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
