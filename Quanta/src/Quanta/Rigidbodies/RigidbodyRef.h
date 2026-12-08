#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Collections/Span.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Rigidbodies/InertiaTensor.h>
#include <Quanta/Rigidbodies/Rigidbody.h>
#include <Quanta/ActivityManager/BodyActivity.h>
#include <Quanta/Rigidbodies/MotionLocks.h>

namespace Quanta
{
	class PhysicsWorld;
	struct ColliderHandle;
	struct JointHandle;
	struct BodyActivity;
	struct FluidFlow;
	struct RigidbodyForces;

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
		RigidbodyRef();

		RigidbodyRef(RigidbodyHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const;

		RigidbodyHandle GetHandle() const;

		bool IsKinematic() const;

		void SetIsKinematic(bool enabled) const;

		// Kinematic bodies only: sets the velocities that move the body to the target pose over the next step of dt.
		// The velocities are kept afterwards, so call it every step while the body should follow a path.
		void MoveKinematic(const Math::Pose& target, float dt) const;

		float GetMass() const;

		void SetMass(float mass) const;

		// ---- Centre of mass ----

		// The centre of mass, relative to the body's origin.
		Math::Vector3 GetCenterOfMass() const;

		// The centre of mass in world space.
		Math::Vector3 GetWorldCenterOfMass() const;

		bool GetIsAutomaticCenterOfMassEnabled() const;

		// true: the centre of mass follows the colliders (recomputed now, and whenever they change).
		// false: the current centre is kept as a custom one; nothing moves.
		void SetAutomaticCenterOfMass(bool enabled) const;

		// A custom centre of mass, relative to the body's origin. Turns the automatic centre of mass off.
		// An automatic inertia tensor is recomputed about the new centre; a custom one is kept as set.
		void SetCenterOfMass(Math::Vector3 pos) const;

		// ---- Inertia tensor ----

		// The inertia about the centre of mass (kg m^2, the mass included), diagonal in the returned rotation (relative to the body's origin).
		InertiaTensor GetInertiaTensor() const;

		bool GetIsAutomaticInertiaTensorEnabled() const;

		// true: the inertia follows the colliders and the mass (recomputed now, and whenever they change).
		// false: the current inertia is kept as a custom one.
		void SetAutomaticInertiaTensor(bool enabled) const;

		// A custom inertia tensor about the centre of mass: the moments include the mass (kg m^2), the rotation is
		// relative to the body's origin. Turns the automatic inertia tensor off. Changing the mass later keeps it as set.
		void SetInertiaTensor(const Math::Vector3& moments, const Math::Quaternion& rotation) const;

		CollisionDetectionMode GetCollisionDetectionMode() const;

		void SetCollisionDetectionMode(CollisionDetectionMode mode) const;

		Math::Pose GetPose() const;

		void SetPose(Math::Pose pose) const;

		Math::Vector3 GetPosition() const;

		void SetPosition(Math::Vector3 pos) const;
		
		Math::Quaternion GetRotation() const;

		void SetRotation(Math::Quaternion rot) const;

		Math::Pose GetMassFramePose() const;

		void SetMassFramePose(const Math::Pose& pose) const;

		Math::Vector3 GetMassFramePosition() const;

		void SetMassFramePosition(const Math::Vector3& pos) const;

		Math::Quaternion GetMassFrameRotation() const;
		
		void SetMassFrameRotation(const Math::Quaternion& rot) const;

		Math::Vector3 GetLinearVelocity() const;
		
		void SetLinearVelocity(const Math::Vector3& vel) const;

		float GetLinearDamping() const;

		void SetLinearDamping(float damping) const;

		Math::Vector3 GetAngularVelocity() const;

		void SetAngularVelocity(const Math::Vector3& angVel) const;

		float GetAngularDamping() const;

		void SetAngularDamping(float damping) const;

		float GetGravityScale() const;

		void SetGravityScale(float gravityScale) const;

		MotionLocks GetMotionLocks() const;

		void SetMotionLocks(const MotionLocks& locks) const;

		// ---- Sleeping ----
		
		// Returns true if this body is under the required threshold to sleep.
		bool IsSleepCandidate() const;

		bool IsSleeping() const;

		// Wakes up this body, if asleep, at the next time step.
		void WakeUp() const;

		float GetSleepVelocityThreshold() const;

		void SetSleepVelocityThreshold(float threshold) const;

		// Gets the time this body must be under the threshold in order to become a sleep candidate.
		float GetSleepTime() const;

		// Sets the time this body must be under the threshold in order to become a sleep candidate.
		void SetSleepTime(float sleepTime) const;

		/// <summary>
		/// Gets the velocity of a point.
		/// </summary>
		/// <param name="worldPoint">The point.</param>
		/// <returns>The velocity of that point, in world space.</returns>
		Math::Vector3 GetPointVelocity(const Math::Vector3& worldPoint) const;

		/// <summary>
		/// Gets the velocity of a point given in the body's local frame.
		/// </summary>
		/// <param name="localPoint">A point relative to the body's origin, in the body's local space.</param>
		/// <returns>The velocity of that point, in world space.</returns>
		Math::Vector3 GetLocalPointVelocity(const Math::Vector3& localPoint) const;

		// The joints attached to the body: empty if the reference is invalid.
		// Valid until a joint is added to or removed from the body.
		Collections::Span<JointHandle> GetAttachedJoints() const;

		// The colliders attached to the body: empty if the reference is invalid.
		// Valid until a collider is added to or removed from the body.
		Collections::Span<ColliderHandle> GetAttachedColliders() const;

		// --- Forces ---
		
		// Applies 'force' (N, world space) at the center of mass for the next step.
		void ApplyForce(const Math::Vector3& force, bool wake = true) const;

		// Applies 'force' (N, world space) at 'worldPoint' for the next step: the force, plus its twist around the center of mass.
		void ApplyForceAtPoint(const Math::Vector3& force, const Math::Vector3& worldPoint, bool wake = true) const;

		// Applies 'torque' (N·m, world space) for the next step.
		void ApplyTorque(const Math::Vector3& torque, bool wake = true) const;

		// The force and torque applied so far for the next step.
		Math::Vector3 GetAppliedForce() const;
		Math::Vector3 GetAppliedTorque() const;

		// Changes the linear velocity as if a push 'impulse' (mass * velocity, world space) was applied at the center of mass.
		void ApplyLinearImpulse(const Math::Vector3& impulse, bool wake = true) const;

		// Changes the angular velocity as if a twist 'impulse' (world space) was applied to the body.
		void ApplyAngularImpulse(const Math::Vector3& impulse, bool wake = true) const;

		// Applies 'impulse' at 'worldPoint'.
		void ApplyImpulseAtPoint(const Math::Vector3& impulse, const Math::Vector3& worldPoint, bool wake = true) const;
		 
		// Applies the fluid's drag and lift to this body's colliders for the next step.
		void ApplyFluidForce(const FluidFlow& flow, bool wake = true) const;
	};

}