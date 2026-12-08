#include "qtpch.h"
#include "RigidbodyRef.h"

#include <Quanta/Diagnostics/Validation.h>

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Handles/JointHandle.h>

#include <Quanta/ActivityManager/BodyActivity.h>
#include <Quanta/Forces/FluidForce.h>

namespace Quanta
{
	namespace
	{
		// The forces to add to, or nullptr when the call should be ignored: kinematic, or asleep without 'wake'.
		RigidbodyForces* Forces(PhysicsWorld& world, RigidbodyHandle handle, bool wake)
		{
			RigidbodyCollection& bodies = world.rigidbodies;
			if (bodies.GetInternalBodyState(handle).invMass == 0.0f)
				return nullptr;

			if (bodies.IsRigidbodySleeping(handle))
			{
				if (!wake)
					return nullptr;
				world.MarkToWake(handle);
			}

			const RigidbodyMemoryLocation& location = bodies.GetMemoryLocation(handle);
			return &bodies.bodySets[location.GetSetIndex()].forces[location.GetIndex()];
		}
	}
	
	RigidbodyRef::RigidbodyRef()
		: handle(), physicsWorld(nullptr)
	{}

	RigidbodyRef::RigidbodyRef(RigidbodyHandle handle, PhysicsWorld* physicsWorld)
		: handle(handle), physicsWorld(physicsWorld)
	{}

	void RigidbodyRef::UpdateBodyColliders() const
	{
		const PhysicsWorldOptions& options = physicsWorld->GetWorldOptions();
		physicsWorld->colliders.UpdateRigidbodyColliders(handle, physicsWorld->rigidbodies, physicsWorld->shapes, physicsWorld->broadPhase, options.broadPhaseMargin, options.speculativeDistance);
		physicsWorld->rigidbodies.MarkCollidersDirty(handle);
	}

	// Recomputes whatever is automatic from the colliders, then writes the mass and inertia into the solver's state.
	void RigidbodyRef::UpdateMassProperties() const
	{
		// Also applies the result (and keeps a kinematic body kinematic).
		physicsWorld->rigidbodies.UpdateAutomaticMassProperties(handle, physicsWorld->colliders, physicsWorld->joints, physicsWorld->shapes);

		// The anchors are in the old mass frame.
		physicsWorld->RemoveContactsOf(handle);
	}

	bool RigidbodyRef::IsValid() const
	{
		return physicsWorld!=nullptr && physicsWorld->rigidbodies.RigidbodyExists(handle);
	}

	RigidbodyHandle RigidbodyRef::GetHandle() const
	{
		return handle;
	}

	bool RigidbodyRef::IsKinematic() const
	{
		if (!IsValid())
			return false;

		return physicsWorld->rigidbodies.GetInternalBodyState(handle).invMass == 0;
	}

	void RigidbodyRef::SetIsKinematic(bool enabled) const
	{
		if (!IsValid() || enabled == IsKinematic())
			return;

		physicsWorld->rigidbodies.ApplyMassProperties(handle, enabled);

		// A kinematic body doesn't block a colour: its joints may need a new one.
		for (const JointHandle joint : physicsWorld->rigidbodies.GetAttachedJoints(handle))
			physicsWorld->joints.MarkDirty(joint);

		physicsWorld->solver.MarkContactNodesDirty();

		// Stop body in place
		if (enabled)
		{
			RigidbodyVelocity& vel = physicsWorld->rigidbodies.GetInternalVelocity(handle);
			vel.linearVel = Math::Vector3::Zero();
			vel.angularVel = Math::Vector3::Zero();
		}

		WakeUp();
	}

	void RigidbodyRef::MoveKinematic(const Math::Pose& target, const float dt) const
	{
		QT_ASSERT(Validation::IsValidPose(target), "The target pose must be finite, with a non-zero rotation");
		QT_ASSERT(dt > 0.0f, "The time step must be positive");
		QT_ASSERT(!IsValid() || IsKinematic(), "MoveKinematic needs a kinematic body");

		if (!IsValid() || !IsKinematic() || dt <= 0.0f)
			return;

		const Math::Pose targetMass = target * physicsWorld->rigidbodies.GetInternalLocalMassPose(handle);
		const RigidbodyState& state = physicsWorld->rigidbodies.GetInternalBodyState(handle);

		// The shortest rotation from now to the target
		Math::Quaternion dq = targetMass.rotation * state.rotation.Conjugate();
		if (dq.w < 0.0f)
			dq = Math::Quaternion(-dq.x, -dq.y, -dq.z, -dq.w);

		const Math::Vector3 axis(dq.x, dq.y, dq.z);
		const float sinHalf = axis.Length();
		const Math::Vector3 rotation = sinHalf > 1e-6f ? axis * (2.0f * std::atan2(sinHalf, dq.w) / sinHalf) : 2.0f * axis;

		RigidbodyVelocity& velocity = physicsWorld->rigidbodies.GetInternalVelocity(handle);
		velocity.linearVel = (targetMass.position - state.position) / dt;
		velocity.angularVel = rotation / dt;

		physicsWorld->rigidbodies.MarkCollidersDirty(handle);
		WakeUp();
	}

	float RigidbodyRef::GetMass() const
	{
		if (!IsValid())
			return 0;

		return physicsWorld->rigidbodies.GetRigidbodyDescriptionProperties(handle).mass;
	}

	void RigidbodyRef::SetMass(float mass) const
	{
		QT_ASSERT(Validation::IsPositive(mass), "A rigidbody's mass must be positive");

		// Sets the body's mass. An automatic inertia tensor scales with it; a custom one is kept as set.
		// A kinematic body keeps the mass for when it's switched back to dynamic.

		if (!IsValid() || mass <= 0.0f)
			return;

		const bool kinematic = IsKinematic();   // read before the state changes

		physicsWorld->rigidbodies.GetRigidbodyDescriptionProperties(handle).mass = mass;
		physicsWorld->rigidbodies.ApplyMassProperties(handle, kinematic);

		WakeUp();
	}

	// ---- Centre of mass ----

	Math::Vector3 RigidbodyRef::GetCenterOfMass() const
	{
		if (!IsValid())
			return Math::Vector3::Zero();

		return physicsWorld->rigidbodies.GetInternalLocalMassPose(handle).position;
	}

	Math::Vector3 RigidbodyRef::GetWorldCenterOfMass() const
	{
		if (!IsValid())
			return Math::Vector3::Zero();

		return physicsWorld->rigidbodies.GetInternalBodyState(handle).position;
	}

	bool RigidbodyRef::GetIsAutomaticCenterOfMassEnabled() const
	{
		if (!IsValid())
			return false;

		return physicsWorld->rigidbodies.GetRigidbodyDescriptionProperties(handle).automaticCenterOfMassEnabled;
	}

	void RigidbodyRef::SetAutomaticCenterOfMass(bool enabled) const
	{
		if (!IsValid())
			return;

		RigidbodyDescriptionProperties& properties = physicsWorld->rigidbodies.GetRigidbodyDescriptionProperties(handle);
		if (properties.automaticCenterOfMassEnabled == enabled)
			return;

		properties.automaticCenterOfMassEnabled = enabled;

		if (enabled)
			UpdateMassProperties();   // moves the centre, and recomputes an automatic inertia about it
		else
			properties.centerOfMass = GetCenterOfMass();

		WakeUp();
	}

	void RigidbodyRef::SetCenterOfMass(Math::Vector3 pos) const
	{
		QT_ASSERT(Validation::IsFinite(pos), "The center of mass must be finite");

		if (!IsValid())
			return;

		RigidbodyDescriptionProperties& properties = physicsWorld->rigidbodies.GetRigidbodyDescriptionProperties(handle);
		properties.automaticCenterOfMassEnabled = false;
		properties.centerOfMass = pos;

		// The body's origin, colliders and joint anchors stay where they are in the world.
		const Math::Quaternion axes = physicsWorld->rigidbodies.GetInternalLocalMassPose(handle).rotation;
		physicsWorld->rigidbodies.SetMassFrame(handle, Math::Pose(pos, axes), physicsWorld->colliders, physicsWorld->joints);

		// An automatic inertia is taken about the centre: recompute it about the new one.
		if (properties.automaticInertiaTensorEnabled)
			UpdateMassProperties();

		WakeUp();
	}

	// ---- Inertia tensor ----

	InertiaTensor RigidbodyRef::GetInertiaTensor() const
	{
		if (!IsValid())
			return { Math::Vector3::Zero(), Math::Quaternion::Identity() };

		// The automatic tensor is stored for a mass of 1; a custom one includes the mass.
		const RigidbodyDescriptionProperties& properties = physicsWorld->rigidbodies.GetRigidbodyDescriptionProperties(handle);
		const Math::Vector3 moments = properties.automaticInertiaTensorEnabled
			? properties.mass * properties.automaticUnitInertiaTensor.inertiaTensor
			: properties.inertia.inertiaTensor;

		return { moments, physicsWorld->rigidbodies.GetInternalLocalMassPose(handle).rotation };
	}

	bool RigidbodyRef::GetIsAutomaticInertiaTensorEnabled() const
	{
		if (!IsValid())
			return false;

		return physicsWorld->rigidbodies.GetRigidbodyDescriptionProperties(handle).automaticInertiaTensorEnabled;
	}

	void RigidbodyRef::SetAutomaticInertiaTensor(bool enabled) const
	{
		if (!IsValid())
			return;

		RigidbodyDescriptionProperties& properties = physicsWorld->rigidbodies.GetRigidbodyDescriptionProperties(handle);
		if (properties.automaticInertiaTensorEnabled == enabled)
			return;

		if (enabled)
		{
			properties.automaticInertiaTensorEnabled = true;
			UpdateMassProperties();
		}
		else
		{
			properties.inertia = GetInertiaTensor();   // read while it's still automatic
			properties.automaticInertiaTensorEnabled = false;
		}

		WakeUp();
	}

	void RigidbodyRef::SetInertiaTensor(const Math::Vector3& moments, const Math::Quaternion& rotation) const
	{
		QT_ASSERT(Validation::IsPositive(moments) && Validation::IsValidRotation(rotation), "The inertia tensor must be positive on every axis, with a non-zero rotation");

		if (!IsValid() || moments.x <= 0.0f || moments.y <= 0.0f || moments.z <= 0.0f)
			return;

		const bool kinematic = IsKinematic();   // read before the state changes

		RigidbodyDescriptionProperties& properties = physicsWorld->rigidbodies.GetRigidbodyDescriptionProperties(handle);
		properties.automaticInertiaTensorEnabled = false;
		properties.inertia = { moments, rotation.Normalized() };

		// The mass frame's axes become the tensor's; the centre stays where it is.
		physicsWorld->rigidbodies.SetMassFrame(handle, Math::Pose(GetCenterOfMass(), properties.inertia.inertiaTensorRotation), physicsWorld->colliders, physicsWorld->joints);
		physicsWorld->rigidbodies.ApplyMassProperties(handle, kinematic);
	
		WakeUp();
	}

	CollisionDetectionMode RigidbodyRef::GetCollisionDetectionMode() const
	{
		if (!IsValid())
			return CollisionDetectionMode::Speculative;

		return physicsWorld->rigidbodies.GetInternalCollisionDetectionMode(handle);
	}

	void RigidbodyRef::SetCollisionDetectionMode(CollisionDetectionMode mode) const
	{
		if (!IsValid())
			return;

		physicsWorld->rigidbodies.GetInternalCollisionDetectionMode(handle) = mode;
		physicsWorld->rigidbodies.MarkCollidersDirty(handle);
	}

	Math::Pose RigidbodyRef::GetPose() const
	{
		if (!IsValid())
			return Math::Pose::Identity();

		// The mass frame sits at localMassPose from the origin: origin = mass * inverse(local).
		return GetMassFramePose() * physicsWorld->rigidbodies.GetInternalLocalMassPose(handle).Inverse();
	}

	void RigidbodyRef::SetPose(Math::Pose pose) const
	{
		QT_ASSERT(Validation::IsValidPose(pose), "The pose must be finite, with a non-zero rotation");

		if (!IsValid())
			return;

		pose.rotation = pose.rotation.Normalized();
		// mass = origin * local. Also updates the colliders.
		SetMassFramePose(pose * physicsWorld->rigidbodies.GetInternalLocalMassPose(handle));
	}

	Math::Vector3 RigidbodyRef::GetPosition() const
	{
		return GetPose().position;
	}

	void RigidbodyRef::SetPosition(Math::Vector3 pos) const
	{
		Math::Pose pose = GetPose();
		pose.position = pos;
		SetPose(pose);
	}

	Math::Quaternion RigidbodyRef::GetRotation() const
	{
		return GetPose().rotation;
	}

	void RigidbodyRef::SetRotation(Math::Quaternion rot) const
	{
		Math::Pose pose = GetPose();
		pose.rotation = rot;
		SetPose(pose);
	}

	Math::Pose RigidbodyRef::GetMassFramePose() const
	{
		if (!IsValid())
			return Math::Pose::Identity();

		const RigidbodyState& state = physicsWorld->rigidbodies.GetInternalBodyState(handle);
		return Math::Pose(state.position, state.rotation);
	}

	void RigidbodyRef::SetMassFramePose(const Math::Pose& pose) const
	{
		QT_ASSERT(Validation::IsValidPose(pose), "The mass frame pose must be finite, with a non-zero rotation");

		if (!IsValid())
			return;

		RigidbodyState& state = physicsWorld->rigidbodies.GetInternalBodyState(handle);
		state.position = pose.position;
		state.rotation = pose.rotation.Normalized();

		UpdateBodyColliders();

		// The old anchors would pull it back to where it was.
		physicsWorld->RemoveContactsOf(handle);

		WakeUp();
	}

	Math::Quaternion RigidbodyRef::GetMassFrameRotation() const
	{
		return GetMassFramePose().rotation;
	}

	void RigidbodyRef::SetMassFrameRotation(const Math::Quaternion& rot) const
	{
		Math::Pose pose = GetMassFramePose();
		pose.rotation = rot;
		SetMassFramePose(pose);
	}

	Math::Vector3 RigidbodyRef::GetMassFramePosition() const
	{
		return GetMassFramePose().position;
	}

	void RigidbodyRef::SetMassFramePosition(const Math::Vector3& pos) const
	{
		Math::Pose pose = GetMassFramePose();
		pose.position = pos;
		SetMassFramePose(pose);
	}

	Math::Vector3 RigidbodyRef::GetLinearVelocity() const
	{
		if (!IsValid())
			return Math::Vector3::Zero();

		return physicsWorld->rigidbodies.GetInternalVelocity(handle).linearVel;
	}

	void RigidbodyRef::SetLinearVelocity(const Math::Vector3& vel) const
	{
		QT_ASSERT(Validation::IsFinite(vel), "The linear velocity must be finite");

		if (!IsValid())
			return;

		physicsWorld->rigidbodies.GetInternalVelocity(handle).linearVel = vel;

		physicsWorld->rigidbodies.MarkCollidersDirty(handle);
		WakeUp();
	}

	float RigidbodyRef::GetLinearDamping() const
	{
		if (!IsValid())
			return 0.0f;

		return physicsWorld->rigidbodies.GetInternalBodyState(handle).linearDamping;
	}

	void RigidbodyRef::SetLinearDamping(float damping) const
	{
		QT_ASSERT(Validation::IsNonNegative(damping), "The linear damping can't be negative");

		if (!IsValid())
			return;

		physicsWorld->rigidbodies.GetInternalBodyState(handle).linearDamping = damping;
	}

	Math::Vector3 RigidbodyRef::GetAngularVelocity() const
	{
		if (!IsValid())
			return Math::Vector3::Zero();

		return physicsWorld->rigidbodies.GetInternalVelocity(handle).angularVel;
	}

	void RigidbodyRef::SetAngularVelocity(const Math::Vector3& angVel) const
	{
		QT_ASSERT(Validation::IsFinite(angVel), "The angular velocity must be finite");

		if (!IsValid())
			return;

		physicsWorld->rigidbodies.GetInternalVelocity(handle).angularVel = angVel;

		physicsWorld->rigidbodies.MarkCollidersDirty(handle);
		WakeUp();
	}

	float RigidbodyRef::GetAngularDamping() const
	{
		if (!IsValid())
			return 0.0f;

		return physicsWorld->rigidbodies.GetInternalBodyState(handle).angularDamping;
	}

	void RigidbodyRef::SetAngularDamping(float damping) const
	{
		QT_ASSERT(Validation::IsNonNegative(damping), "The angular damping can't be negative");

		if (!IsValid())
			return;
		
		physicsWorld->rigidbodies.GetInternalBodyState(handle).angularDamping = damping;
	}

	float RigidbodyRef::GetGravityScale() const
	{
		if (!IsValid())
			return 0.0f;

		return physicsWorld->rigidbodies.GetInternalBodyState(handle).gravityScale;
	}

	void RigidbodyRef::SetGravityScale(float gravityScale) const
	{
		QT_ASSERT(Validation::IsFinite(gravityScale), "The gravity scale must be finite");

		if (!IsValid())
			return;

		physicsWorld->rigidbodies.GetInternalBodyState(handle).gravityScale = gravityScale;

		WakeUp();
	}

	MotionLocks RigidbodyRef::GetMotionLocks() const
	{
		if (!IsValid())
			return MotionLocks();

		return MotionLocks::FromBits(physicsWorld->rigidbodies.GetInternalBodyState(handle).motionLocks);
	}

	void RigidbodyRef::SetMotionLocks(const MotionLocks& locks) const
	{
		if (!IsValid())
			return;

		physicsWorld->rigidbodies.GetInternalBodyState(handle).motionLocks = locks.ToBits();

		// Locked axes stop the movement on them.
		RigidbodyVelocity& velocity = physicsWorld->rigidbodies.GetInternalVelocity(handle);
		velocity.linearVel = Math::Vector3(locks.linearX ? 0.0f : velocity.linearVel.x, locks.linearY ? 0.0f : velocity.linearVel.y, locks.linearZ ? 0.0f : velocity.linearVel.z);
		velocity.angularVel = Math::Vector3(locks.angularX ? 0.0f : velocity.angularVel.x, locks.angularY ? 0.0f : velocity.angularVel.y, locks.angularZ ? 0.0f : velocity.angularVel.z);

		WakeUp();
	}

	// --- Sleeping ---

	bool RigidbodyRef::IsSleepCandidate() const
	{
		if (!IsValid())
			return false;

		return physicsWorld->IsSleepCandidate(handle);
	}

	bool RigidbodyRef::IsSleeping() const
	{
		if (!IsValid())
			return false;

		return physicsWorld->IsSleeping(handle);
	}

	void RigidbodyRef::WakeUp() const
	{
		if (!IsValid())
			return;

		physicsWorld->MarkToWake(handle);
	}

	float RigidbodyRef::GetSleepVelocityThreshold() const
	{
		if (!IsValid())
			return 0.0f;

		return physicsWorld->rigidbodies.GetInternalActivity(handle).sleepVelocityThreshold;
	}

	void RigidbodyRef::SetSleepVelocityThreshold(float threshold) const
	{
		QT_ASSERT(Validation::IsNonNegative(threshold), "The sleep velocity threshold can't be negative");

		if (!IsValid())
			return;

		physicsWorld->rigidbodies.GetInternalActivity(handle).sleepVelocityThreshold = threshold;

		WakeUp();
	}

	float RigidbodyRef::GetSleepTime() const
	{
		if (!IsValid())
			return 0.0f;

		return physicsWorld->rigidbodies.GetInternalActivity(handle).sleepTime;
	}

	void RigidbodyRef::SetSleepTime(float sleepTime) const
	{
		QT_ASSERT(Validation::IsNonNegative(sleepTime), "The sleep time can't be negative");

		if (!IsValid())
			return;

		physicsWorld->rigidbodies.GetInternalActivity(handle).sleepTime = sleepTime;

		WakeUp();
	}

	/// <summary>
	/// Gets the velocity of a point.
	/// </summary>
	/// <param name="worldPoint">The point.</param>
	/// <returns>The velocity of that point, in world space.</returns>
	Math::Vector3 RigidbodyRef::GetPointVelocity(const Math::Vector3& worldPoint) const
	{
		if (!IsValid())
			return Math::Vector3::Zero();

		return GetLinearVelocity() + Math::Vector3::Cross(GetAngularVelocity(), worldPoint - GetMassFramePosition());
	}

	/// <summary>
	/// Gets the velocity of a point given in the body's local frame.
	/// </summary>
	/// <param name="localPoint">A point relative to the body's origin, in the body's local space.</param>
	/// <returns>The velocity of that point, in world space.</returns>
	Math::Vector3 RigidbodyRef::GetLocalPointVelocity(const Math::Vector3& localPoint) const
	{
		if (!IsValid())
			return Math::Vector3::Zero();

		return GetPointVelocity(GetPose().LocalToWorld(localPoint));
	}

	Collections::Span<JointHandle> RigidbodyRef::GetAttachedJoints() const
	{
		if (!IsValid())
			return {};

		return physicsWorld->rigidbodies.GetAttachedJoints(handle);
	}

	Collections::Span<ColliderHandle> RigidbodyRef::GetAttachedColliders() const
	{
		if (!IsValid())
			return {};

		return physicsWorld->rigidbodies.GetAttachedColliders(handle);
	}

	// --- Forces ---

	void RigidbodyRef::ApplyForce(const Math::Vector3& force, bool wake) const
	{
		QT_ASSERT(Validation::IsFinite(force), "The force must be finite");

		if (!IsValid())
			return;

		if (RigidbodyForces* forces = Forces(*physicsWorld, handle, wake))
			forces->force += force;
	}

	void RigidbodyRef::ApplyForceAtPoint(const Math::Vector3& force, const Math::Vector3& worldPoint, bool wake) const
	{
		QT_ASSERT(Validation::IsFinite(force) && Validation::IsFinite(worldPoint), "The force and point must be finite");

		if (!IsValid())
			return;

		if (RigidbodyForces* forces = Forces(*physicsWorld, handle, wake))
		{
			const Math::Vector3& center = physicsWorld->rigidbodies.GetInternalBodyState(handle).position;
			forces->force += force;
			forces->torque += Math::Vector3::Cross(worldPoint - center, force);
		}
	}

	void RigidbodyRef::ApplyTorque(const Math::Vector3& torque, bool wake) const
	{
		QT_ASSERT(Validation::IsFinite(torque), "The torque must be finite");

		if (!IsValid())
			return;

		if (RigidbodyForces* forces = Forces(*physicsWorld, handle, wake))
			forces->torque += torque;
	}

	Math::Vector3 RigidbodyRef::GetAppliedForce() const
	{
		if (!IsValid())
			return Math::Vector3::Zero();

		const RigidbodyMemoryLocation& location = physicsWorld->rigidbodies.GetMemoryLocation(handle);
		return physicsWorld->rigidbodies.bodySets[location.GetSetIndex()].forces[location.GetIndex()].force;
	}

	Math::Vector3 RigidbodyRef::GetAppliedTorque() const
	{
		if (!IsValid())
			return Math::Vector3::Zero();

		const RigidbodyMemoryLocation& location = physicsWorld->rigidbodies.GetMemoryLocation(handle);
		return physicsWorld->rigidbodies.bodySets[location.GetSetIndex()].forces[location.GetIndex()].torque;
	}

	// Changes the linear velocity as if a push 'impulse' (mass * velocity, world space) was applied at the center of mass.
	void RigidbodyRef::ApplyLinearImpulse(const Math::Vector3& impulse, bool wake) const
	{
		if (!IsValid())
			return;

		if (!wake && physicsWorld->rigidbodies.IsRigidbodySleeping(handle))
			return;

		const RigidbodyState& state = physicsWorld->rigidbodies.GetInternalBodyState(handle);

		// v += impulse / mass
		physicsWorld->rigidbodies.GetInternalVelocity(handle).linearVel += ConstraintSolvers::ApplyInverseMass(state, impulse);
		physicsWorld->rigidbodies.MarkCollidersDirty(handle);

		if (wake)
			WakeUp();
	}

	// Changes the angular velocity as if a twist 'impulse' (world space) was applied to the body.
	void RigidbodyRef::ApplyAngularImpulse(const Math::Vector3& impulse, bool wake) const
	{
		if (!IsValid())
			return;

		if (!wake && physicsWorld->rigidbodies.IsRigidbodySleeping(handle))
			return;

		const RigidbodyState& state = physicsWorld->rigidbodies.GetInternalBodyState(handle);

		// w += I^-1 * impulse
		physicsWorld->rigidbodies.GetInternalVelocity(handle).angularVel += ConstraintSolvers::ApplyInverseInertia(state, impulse);
		physicsWorld->rigidbodies.MarkCollidersDirty(handle);

		if (wake)
			WakeUp();
	}

	// Applies 'impulse' at 'worldPoint'.
	void RigidbodyRef::ApplyImpulseAtPoint(const Math::Vector3& impulse, const Math::Vector3& worldPoint, bool wake) const
	{
		if (!IsValid())
			return;

		const RigidbodyState& state = physicsWorld->rigidbodies.GetInternalBodyState(handle);

		ApplyLinearImpulse(impulse, wake);

		// The off-center part of the push acts as a twist: r x impulse.
		ApplyAngularImpulse(Math::Vector3::Cross(worldPoint - state.position, impulse), wake);
	}

	void RigidbodyRef::ApplyFluidForce(const FluidFlow& flow, bool wake) const
	{
		if (!IsValid())
			return;

		for (const ColliderHandle collider : physicsWorld->rigidbodies.GetAttachedColliders(handle))
			Quanta::ApplyFluidForce(*physicsWorld, collider, flow, wake);
	}
}