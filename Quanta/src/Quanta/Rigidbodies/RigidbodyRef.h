#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Collections/Span.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Rigidbodies/InertiaTensor.h>
#include <Quanta/Rigidbodies/CollisionDetectionMode.h>
#include <Quanta/Rigidbodies/MotionLocks.h>

namespace Quanta
{
	class PhysicsWorld;
	struct ColliderHandle;
	struct JointHandle;
	struct FluidFlow;
	struct RigidbodyForces;

	/**
	 * @brief Reads and changes a rigidbody in a world. Get one from PhysicsWorld::GetRigidbodyRef.
	 *
	 * A ref pairs the body's handle with its world. It's cheap to copy and doesn't own the body.
	 * When the body doesn't exist, getters return a default value (zero, identity or `false`) and setters do nothing.
	 * @ingroup Rigidbodies
	 */
	class QUANTA_API RigidbodyRef
	{
	private:
		RigidbodyHandle handle;
		PhysicsWorld* physicsWorld;

		// Updates the colliders' poses
		void UpdateBodyColliders() const;

		// Recomputes whatever is automatic from the colliders, then writes the mass and inertia into the solver's state.
		void UpdateMassProperties() const;

		// The forces to add to, or nullptr when the call should be ignored: kinematic, or asleep without 'wake'.
		RigidbodyForces* GetForcesToAdd(bool wake) const;

	public:
		/** @brief Creates an invalid ref. */
		RigidbodyRef();

		/**
		 * @brief Creates a ref to the rigidbody. Prefer PhysicsWorld::GetRigidbodyRef.
		 * @param handle The rigidbody's handle.
		 * @param physicsWorld The world the rigidbody is in.
		 */
		RigidbodyRef(RigidbodyHandle handle, PhysicsWorld* physicsWorld);

		/** @brief Returns whether the ref points to an existing rigidbody. */
		bool IsValid() const;

		/** @brief Gets the rigidbody's handle. */
		RigidbodyHandle GetHandle() const;

		/** @brief Returns whether the body is kinematic. */
		bool IsKinematic() const;

		/**
		 * @brief Makes the body kinematic or dynamic. Wakes it.
		 *
		 * A kinematic body isn't moved by gravity, forces or collisions, only by its velocity or by moving it directly.
		 * Making a body kinematic stops it in place. Its mass is kept for when it's made dynamic again.
		 *
		 * @param enabled `true` for kinematic, `false` for dynamic.
		 */
		void SetKinematic(bool enabled) const;

		/**
		 * @brief Sets the velocities that move a kinematic body to the target pose over the next step. Wakes it.
		 *
		 * The velocities are kept afterwards, so call it every step while the body should follow a path.
		 *
		 * @param target Where the body's origin should be after the step, in world space.
		 * @param dt The next step's time, in seconds. Must be positive.
		 * @pre The body is kinematic.
		 */
		void MoveKinematic(const Math::Pose& target, float dt) const;

		/** @brief Gets the body's mass. Kinematic bodies return the mass they'd have as dynamic bodies. */
		float GetMass() const;

		/**
		 * @brief Sets the body's mass. Wakes it.
		 *
		 * An automatic inertia scales with the mass. A custom inertia is kept as set.
		 *
		 * @param mass The mass. Must be positive.
		 */
		void SetMass(float mass) const;

		// ---- Center of mass ----

		/** @brief Gets the center of mass, relative to the body's origin. */
		Math::Vector3 GetCenterOfMass() const;

		/** @brief Gets the center of mass in world space. */
		Math::Vector3 GetWorldCenterOfMass() const;

		/** @brief Returns whether the center of mass is computed from the colliders. */
		bool HasAutomaticCenterOfMass() const;

		/**
		 * @brief Turns the automatic center of mass on or off.
		 * @param enabled `true` to compute it from the colliders now and whenever they change.
		 *                `false` to keep the current center as a custom one.
		 */
		void SetAutomaticCenterOfMass(bool enabled) const;

		/**
		 * @brief Sets a custom center of mass and turns the automatic one off.
		 *
		 * An automatic inertia is recomputed around the new center. A custom inertia is kept as set.
		 *
		 * @param pos The center of mass, relative to the body's origin.
		 */
		void SetCenterOfMass(Math::Vector3 pos) const;

		// ---- Inertia tensor ----

		/**
		 * @brief Gets the body's inertia around its center of mass.
		 * @return The moments of inertia, with the mass included, and the rotation of their axes relative to the body.
		 */
		InertiaTensor GetInertiaTensor() const;

		/** @brief Returns whether the inertia is computed from the colliders and the mass. */
		bool HasAutomaticInertiaTensor() const;

		/**
		 * @brief Turns the automatic inertia on or off.
		 * @param enabled `true` to compute it from the colliders and the mass now and whenever they change.
		 *                `false` to keep the current inertia as a custom one.
		 */
		void SetAutomaticInertiaTensor(bool enabled) const;

		/**
		 * @brief Sets a custom inertia around the center of mass and turns the automatic one off.
		 *
		 * It's kept as set when the mass changes later.
		 *
		 * @param moments The moments of inertia, with the mass included. Must be positive on every axis.
		 * @param rotation The rotation of the inertia's axes, relative to the body.
		 */
		void SetInertiaTensor(const Math::Vector3& moments, const Math::Quaternion& rotation) const;

		/** @brief Gets how the body's contacts are found. */
		CollisionDetectionMode GetCollisionDetectionMode() const;

		/**
		 * @brief Sets how the body's contacts are found.
		 * @param mode The detection mode.
		 */
		void SetCollisionDetectionMode(CollisionDetectionMode mode) const;

		/** @brief Gets the pose of the body's origin, in world space. */
		Math::Pose GetPose() const;

		/**
		 * @brief Teleports the body's origin to the pose. Wakes it.
		 *
		 * Its velocity is kept, and its contacts are found again on the next step.
		 *
		 * @param pose The new pose, in world space.
		 */
		void SetPose(Math::Pose pose) const;

		/** @brief Gets the position of the body's origin, in world space. */
		Math::Vector3 GetPosition() const;

		/**
		 * @brief Teleports the body's origin to the position, keeping its rotation. Wakes it.
		 * @param pos The new position, in world space.
		 */
		void SetPosition(Math::Vector3 pos) const;
		
		/** @brief Gets the body's rotation, in world space. */
		Math::Quaternion GetRotation() const;

		/**
		 * @brief Rotates the body around its origin, keeping its position. Wakes it.
		 * @param rot The new rotation, in world space.
		 */
		void SetRotation(Math::Quaternion rot) const;

		/**
		 * @brief Gets the pose of the body's mass frame, in world space.
		 *
		 * The mass frame sits at the center of mass, rotated along the inertia's axes.
		 */
		Math::Pose GetMassFramePose() const;

		/**
		 * @brief Teleports the body so its mass frame is at the pose. Wakes it.
		 * @param pose The new mass frame pose, in world space.
		 */
		void SetMassFramePose(const Math::Pose& pose) const;

		/** @brief Gets the position of the center of mass, in world space. Same as GetWorldCenterOfMass. */
		Math::Vector3 GetMassFramePosition() const;

		/**
		 * @brief Teleports the body so its center of mass is at the position. Wakes it.
		 * @param pos The new position of the center of mass, in world space.
		 */
		void SetMassFramePosition(const Math::Vector3& pos) const;

		/** @brief Gets the rotation of the body's mass frame, in world space. */
		Math::Quaternion GetMassFrameRotation() const;
		
		/**
		 * @brief Rotates the body around its center of mass. Wakes it.
		 * @param rot The new rotation of the mass frame, in world space.
		 */
		void SetMassFrameRotation(const Math::Quaternion& rot) const;

		/** @brief Gets the velocity of the center of mass, in world space. */
		Math::Vector3 GetLinearVelocity() const;
		
		/**
		 * @brief Sets the velocity of the center of mass. Wakes the body.
		 * @param vel The velocity, in world space.
		 */
		void SetLinearVelocity(const Math::Vector3& vel) const;

		/** @brief Gets how fast the velocity fades, per second. */
		float GetLinearDamping() const;

		/**
		 * @brief Sets how fast the velocity fades, per second.
		 * @param damping The damping. 0 for none, can't be negative.
		 */
		void SetLinearDamping(float damping) const;

		/** @brief Gets the angular velocity in radians per second, in world space. */
		Math::Vector3 GetAngularVelocity() const;

		/**
		 * @brief Sets the angular velocity. Wakes the body.
		 * @param angVel The angular velocity in radians per second, in world space.
		 */
		void SetAngularVelocity(const Math::Vector3& angVel) const;

		/** @brief Gets how fast the angular velocity fades, per second. */
		float GetAngularDamping() const;

		/**
		 * @brief Sets how fast the angular velocity fades, per second.
		 * @param damping The damping. 0 for none, can't be negative.
		 */
		void SetAngularDamping(float damping) const;

		/** @brief Gets the multiplier of the world's gravity for this body. */
		float GetGravityScale() const;

		/**
		 * @brief Sets the multiplier of the world's gravity for this body. Wakes it.
		 * @param gravityScale The multiplier. 0 for no gravity, negative to fall upwards.
		 */
		void SetGravityScale(float gravityScale) const;

		/** @brief Gets the world axes the body can't move along or rotate around. */
		MotionLocks GetMotionLocks() const;

		/**
		 * @brief Sets the world axes the body can't move along or rotate around. Wakes it.
		 *
		 * The velocity along the newly locked axes is set to zero.
		 *
		 * @param locks The locked axes.
		 */
		void SetMotionLocks(const MotionLocks& locks) const;

		// ---- Sleeping ----
		
		/**
		 * @brief Returns whether the body has been still for its sleep time.
		 *
		 * It falls asleep once every body in its island is a candidate.
		 */
		bool IsSleepCandidate() const;

		/** @brief Returns whether the body is asleep. */
		bool IsSleeping() const;

		/** @brief Wakes the body, and the bodies it touches or is joined to, at the start of the next step. */
		void WakeUp() const;

		/** @brief Gets the speed below which the body may fall asleep. */
		float GetSleepVelocityThreshold() const;

		/**
		 * @brief Sets the speed below which the body may fall asleep. Wakes it.
		 * @param threshold The speed, averaged over the sleep time. Can't be negative.
		 */
		void SetSleepVelocityThreshold(float threshold) const;

		/** @brief Gets how long, in seconds, the body must stay below the sleep speed to become a sleep candidate. */
		float GetSleepTime() const;

		/**
		 * @brief Sets how long the body must stay below the sleep speed to become a sleep candidate. Wakes it.
		 * @param sleepTime The time in seconds. Can't be negative.
		 */
		void SetSleepTime(float sleepTime) const;

		/**
		 * @brief Gets the velocity of a point moving with the body.
		 * @param worldPoint The point, in world space.
		 * @return The point's velocity, in world space.
		 */
		Math::Vector3 GetPointVelocity(const Math::Vector3& worldPoint) const;

		/**
		 * @brief Gets the velocity of a point moving with the body.
		 * @param localPoint The point, relative to the body's origin.
		 * @return The point's velocity, in world space.
		 */
		Math::Vector3 GetLocalPointVelocity(const Math::Vector3& localPoint) const;

		/**
		 * @brief Gets the joints attached to the body.
		 * @return The joints, valid until one is added to or removed from the body.
		 */
		Collections::Span<JointHandle> GetAttachedJoints() const;

		/**
		 * @brief Gets the colliders attached to the body.
		 * @return The colliders, valid until one is added to or removed from the body.
		 */
		Collections::Span<ColliderHandle> GetAttachedColliders() const;

		// --- Forces ---
		
		/**
		 * @brief Applies a force at the center of mass during the next step.
		 *
		 * Forces add up until the step, then are cleared: apply it every step to keep pushing. Ignored on kinematic bodies.
		 *
		 * @param force The force, in world space.
		 * @param wake If `false`, a sleeping body stays asleep and the call is ignored.
		 */
		void ApplyForce(const Math::Vector3& force, bool wake = true) const;

		/**
		 * @brief Applies a force at a point during the next step, which also turns the body.
		 *
		 * Forces add up until the step, then are cleared: apply it every step to keep pushing. Ignored on kinematic bodies.
		 *
		 * @param force The force, in world space.
		 * @param worldPoint Where it's applied, in world space.
		 * @param wake If `false`, a sleeping body stays asleep and the call is ignored.
		 */
		void ApplyForceAtPoint(const Math::Vector3& force, const Math::Vector3& worldPoint, bool wake = true) const;

		/**
		 * @brief Applies a torque during the next step.
		 *
		 * Torques add up until the step, then are cleared: apply it every step to keep turning. Ignored on kinematic bodies.
		 *
		 * @param torque The torque, in world space.
		 * @param wake If `false`, a sleeping body stays asleep and the call is ignored.
		 */
		void ApplyTorque(const Math::Vector3& torque, bool wake = true) const;

		/** @brief Gets the total force applied so far for the next step, in world space. */
		Math::Vector3 GetAppliedForce() const;

		/** @brief Gets the total torque applied so far for the next step, in world space. */
		Math::Vector3 GetAppliedTorque() const;

		/**
		 * @brief Applies an impulse at the center of mass, changing the velocity at once.
		 * @param impulse The impulse, in world space. Ignored on kinematic bodies.
		 * @param wake If `false`, a sleeping body stays asleep and the call is ignored.
		 */
		void ApplyLinearImpulse(const Math::Vector3& impulse, bool wake = true) const;

		/**
		 * @brief Applies an angular impulse, changing the angular velocity at once.
		 * @param impulse The angular impulse, in world space. Ignored on kinematic bodies.
		 * @param wake If `false`, a sleeping body stays asleep and the call is ignored.
		 */
		void ApplyAngularImpulse(const Math::Vector3& impulse, bool wake = true) const;

		/**
		 * @brief Applies an impulse at a point, changing the velocity and angular velocity at once.
		 * @param impulse The impulse, in world space. Ignored on kinematic bodies.
		 * @param worldPoint Where it's applied, in world space.
		 * @param wake If `false`, a sleeping body stays asleep and the call is ignored.
		 */
		void ApplyImpulseAtPoint(const Math::Vector3& impulse, const Math::Vector3& worldPoint, bool wake = true) const;
		 
		/**
		 * @brief Applies a fluid's drag and lift to the body's colliders during the next step.
		 * @param flow The fluid.
		 * @param wake If `false`, a sleeping body stays asleep and the call is ignored.
		 */
		void ApplyFluidForce(const FluidFlow& flow, bool wake = true) const;
	};

}