#include "qtpch.h"
#include "JointRefBase.h"

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Joints/JointCollection.h>
#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Collisions/CollisionFilter.h>

namespace Quanta
{
	JointRefBase::JointRefBase(JointHandle handle, PhysicsWorld* physicsWorld)
		: handle(handle), physicsWorld(physicsWorld)
	{}

	bool JointRefBase::IsValid() const
	{
		return physicsWorld != nullptr && physicsWorld->joints.JointExists(handle);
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
