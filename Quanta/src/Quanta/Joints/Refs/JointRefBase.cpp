#include "qtpch.h"
#include "JointRefBase.h"

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Joints/JointCollection.h>
#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Collisions/CollisionFilter.h>
#include <Quanta/Diagnostics/Validation.h>

namespace Quanta
{
	JointRefBase::JointRefBase(JointHandle handle, PhysicsWorld* physicsWorld)
		: handle(handle), physicsWorld(physicsWorld)
	{}

	bool JointRefBase::IsValid() const
	{
		return physicsWorld != nullptr && physicsWorld->joints.JointExists(handle);
	}

	// --- Joint Break ---

	float JointRefBase::GetBreakForce() const
	{
		return JointRefBase::IsValid() ? physicsWorld->joints.GetBreakLimits(handle).force : FLT_MAX;
	}

	void JointRefBase::SetBreakForce(float force) const
	{
		QT_ASSERT(Validation::IsNonNegative(force), "A joint's break force can't be negative");

		if (!JointRefBase::IsValid() || force < 0.0f)
			return;

		physicsWorld->joints.GetBreakLimits(handle).force = force;
		physicsWorld->joints.MarkDirty(handle);
	}

	float JointRefBase::GetBreakTorque() const
	{
		return JointRefBase::IsValid() ? physicsWorld->joints.GetBreakLimits(handle).torque : FLT_MAX;
	}

	void JointRefBase::SetBreakTorque(float torque) const
	{
		QT_ASSERT(Validation::IsNonNegative(torque), "A joint's break torque can't be negative");

		if (!JointRefBase::IsValid() || torque < 0.0f)
			return;

		physicsWorld->joints.GetBreakLimits(handle).torque = torque;
		physicsWorld->joints.MarkDirty(handle);
	}

	Math::Vector3 JointRefBase::GetReactionForce() const
	{
		Math::Vector3 force = Math::Vector3::Zero(), torque = Math::Vector3::Zero();
		if (JointRefBase::IsValid())
			physicsWorld->solver.GetJointReaction(handle, force, torque);

		return force;
	}

	Math::Vector3 JointRefBase::GetReactionTorque() const
	{
		Math::Vector3 force = Math::Vector3::Zero(), torque = Math::Vector3::Zero();
		if (JointRefBase::IsValid())
			physicsWorld->solver.GetJointReaction(handle, force, torque);

		return torque;
	}

	const JointMemoryLocation& JointRefBase::GetMemoryLocation() const
	{
		return physicsWorld->joints.handleToMemoryLocation[handle];
	}

	const RigidbodyState* JointRefBase::GetRigidbodyState(RigidbodyHandle body) const
	{
		if (!body.IsValid() || !physicsWorld->rigidbodies.RigidbodyExists(body))
			return nullptr;

		const RigidbodyMemoryLocation& memLoc = physicsWorld->rigidbodies.handleToMemoryLocation[body];
		return &physicsWorld->rigidbodies.bodySets[memLoc.GetSetIndex()].currState[memLoc.GetIndex()];
	}

	const RigidbodyVelocity* JointRefBase::GetRigidbodyVelocity(RigidbodyHandle body) const
	{
		if (!body.IsValid() || !physicsWorld->rigidbodies.RigidbodyExists(body))
			return nullptr;

		const RigidbodyMemoryLocation& memLoc = physicsWorld->rigidbodies.handleToMemoryLocation[body];
		return &physicsWorld->rigidbodies.bodySets[memLoc.GetSetIndex()].vel[memLoc.GetIndex()];
	}

	Math::Pose JointRefBase::MassToBody(RigidbodyHandle body, const Math::Pose& massFrame) const
	{
		return body.IsValid() ? physicsWorld->rigidbodies.GetInternalLocalMassPose(body).LocalToWorld(massFrame) : massFrame;
	}

	Math::Pose JointRefBase::BodyToMass(RigidbodyHandle body, const Math::Pose& bodyFrame) const
	{
		return body.IsValid() ? physicsWorld->rigidbodies.GetInternalLocalMassPose(body).WorldToLocal(bodyFrame) : bodyFrame;
	}

	OwnerHandle JointRefBase::OwnerOf(RigidbodyHandle body)
	{
		// OwnerHandle(RigidbodyHandle(-1)) would be a Rigidbody owner with a masked, garbage index: use None instead.
		return body.IsValid() ? OwnerHandle(body) : OwnerHandle();
	}

	void JointRefBase::SetIgnoreJointColliders(OwnerHandle bodyA, OwnerHandle bodyB, bool ignore) const
	{
		// A joint to the world has no pair to filter.
		if (bodyA.GetOwnerType() == OwnerType::None || bodyB.GetOwnerType() == OwnerType::None)
			return;

		// Always clear first: ignoring twice would count the joint twice in the filter.
		OwnerHandle ownerA, ownerB;
		const bool reenabled = physicsWorld->collisionFilter.EnableJointCollisions(handle, &ownerA, &ownerB);

		if (ignore)
		{
			physicsWorld->collisionFilter.DisableJointCollisions(handle, bodyA, bodyB);
		}
		else if (reenabled)
		{
			// The bodies may collide again: their colliders look for pairs again.
			physicsWorld->MarkForPairSearch(ownerA);
			physicsWorld->MarkForPairSearch(ownerB);
		}
	}
}
