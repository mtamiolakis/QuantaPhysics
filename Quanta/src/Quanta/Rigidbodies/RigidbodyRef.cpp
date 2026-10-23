#include "qtpch.h"
#include "RigidbodyRef.h"

#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Handles/JointHandle.h>

namespace Quanta
{
	RigidbodyState& RigidbodyRef::GetInternalBodyState() const
	{
		const RigidbodyMemoryLocation& memLoc = collection->handleToMemoryLocation[handle];
		return collection->bodySets[memLoc.GetSetIndex()].currState[memLoc.GetIndex()];
	}

	RigidbodyVelocity& RigidbodyRef::GetInternalVelocity() const
	{
		const RigidbodyMemoryLocation& memLoc = collection->handleToMemoryLocation[handle];
		return collection->bodySets[memLoc.GetSetIndex()].vel[memLoc.GetIndex()];
	}

	Math::Pose& RigidbodyRef::GetInternalLocalMassPose() const
	{
		const RigidbodyMemoryLocation& memLoc = collection->handleToMemoryLocation[handle];
		return collection->bodySets[memLoc.GetSetIndex()].localMassPose[memLoc.GetIndex()];
	}

	bool RigidbodyRef::IsValid() const
	{
		return collection->RigidbodyExists(handle);
	}

	bool RigidbodyRef::IsKinematic() const
	{
		return GetInternalBodyState().invMass == 0;
	}

	float RigidbodyRef::GetMass() const
	{
		if (IsKinematic())
		{
			return 0;
		}

		return 1.0f / GetInternalBodyState().invMass;
	}

	Math::Pose RigidbodyRef::GetPose() const
	{
		const RigidbodyState& state = GetInternalBodyState();
		const Math::Pose& local = GetInternalLocalMassPose();

		// body = mass * inverse(local)
		const Math::Quaternion rotation = state.rotation * local.rotation.Inverse();
		return Math::Pose(state.position - rotation.Rotate(local.position), rotation);
	}

	void RigidbodyRef::SetPose(Math::Pose pose) const
	{
		const Math::Pose& local = GetInternalLocalMassPose();
		const Math::Quaternion bodyRotation = pose.rotation.Normalized();

		RigidbodyState& state = GetInternalBodyState();
		state.position = Math::Pose(pose.position, bodyRotation).LocalToWorld(local.position);
		state.rotation = (bodyRotation * local.rotation).Normalized();
	}

	void RigidbodyRef::SetPosition(Math::Vector3 pos) const
	{
		SetPose(Math::Pose(pos, GetRotation()));
	}

	Math::Vector3 RigidbodyRef::GetPosition() const
	{
		const RigidbodyState& state = GetInternalBodyState();
		const Math::Pose& local = GetInternalLocalMassPose();

		const Math::Quaternion rotation = state.rotation * local.rotation.Inverse();
		return state.position - rotation.Rotate(local.position);
	}

	Math::Quaternion RigidbodyRef::GetRotation() const
	{
		const RigidbodyState& state = GetInternalBodyState();
		const Math::Pose& local = GetInternalLocalMassPose();

		return state.rotation * local.rotation.Inverse();
	}

	void RigidbodyRef::SetRotation(Math::Quaternion rot) const
	{
		SetPose(Math::Pose(GetPosition(), rot));
	}

	Math::Pose RigidbodyRef::GetRigidbodyPose() const
	{
		const RigidbodyState& state = GetInternalBodyState();
		return Math::Pose(state.position, state.rotation);
	}

	Math::Quaternion RigidbodyRef::GetRigidbodyRotation()
	{
		return GetInternalBodyState().rotation;
	}

	void RigidbodyRef::SetRigidbodyRotation(const Math::Quaternion& rot) const
	{
		GetInternalBodyState().rotation = rot;
	}

	void RigidbodyRef::SetRigidbodyPose(const Math::Pose& pose) const
	{
		RigidbodyState& state = GetInternalBodyState();

		state.position = pose.position;
		state.rotation = pose.rotation;
	}

	Math::Vector3 RigidbodyRef::GetRigidbodyPosition() const
	{
		return GetInternalBodyState().position;
	}

	void RigidbodyRef::SetRigidbodyPosition(const Math::Vector3& pos) const
	{
		GetInternalBodyState().position = pos;
	}

	Math::Vector3 RigidbodyRef::GetLinearVelocity() const
	{
		return GetInternalVelocity().linearVel;
	}

	void RigidbodyRef::SetLinearVelocity(const Math::Vector3& vel) const
	{
		GetInternalVelocity().linearVel = vel;
	}

	Math::Vector3 RigidbodyRef::GetAngularVelocity() const
	{
		return GetInternalVelocity().angularVel;
	}

	void RigidbodyRef::SetAngularVelocity(const Math::Vector3& angVel) const
	{
		GetInternalVelocity().angularVel = angVel;
	}

	/// <summary>
	/// Gets the velocity of a point.
	/// </summary>
	/// <param name="worldPoint">The point.</param>
	/// <returns>The velocity of that point, in world space.</returns>
	Math::Vector3 RigidbodyRef::GetPointVelocity(const Math::Vector3& worldPoint) const
	{
		return GetLinearVelocity() + Math::Vector3::Cross(GetAngularVelocity(), worldPoint - GetRigidbodyPosition());
	}

	/// <summary>
	/// Gets the velocity of a point given in the body's local frame.
	/// </summary>
	/// <param name="localPoint">A point relative to the body's origin, in the body's local space.</param>
	/// <returns>The velocity of that point, in world space.</returns>
	Math::Vector3 RigidbodyRef::GetLocalPointVelocity(const Math::Vector3& localPoint) const
	{
		return GetPointVelocity(GetPose().LocalToWorld(localPoint));
	}

	// Changes the linear velocity as if a push 'impulse' (mass * velocity, world space) was applied at the center of mass.
	void RigidbodyRef::ApplyLinearImpulse(const Math::Vector3& impulse) const
	{
		const RigidbodyState& state = GetInternalBodyState();

		// v += impulse / mass
		GetInternalVelocity().linearVel += state.invMass * impulse;
	}

	// Changes the angular velocity as if a twist 'impulse' (world space) was applied to the body.
	void RigidbodyRef::ApplyAngularImpulse(const Math::Vector3& impulse) const
	{
		const RigidbodyState& state = GetInternalBodyState();

		// w += I^-1 * impulse. The inverse inertia is diagonal in the mass frame,
		// so rotate the impulse into that frame, scale it, and rotate the result back to world space.
		const Math::Vector3 localImpulse = state.rotation.Inverse().Rotate(impulse);
		const Math::Vector3 deltaAngularVel = state.rotation.Rotate(localImpulse * state.invInertia);

		GetInternalVelocity().angularVel += deltaAngularVel;
	}

	// Applies 'impulse' at 'worldPoint'.
	void RigidbodyRef::ApplyImpulseAtPoint(const Math::Vector3& impulse, const Math::Vector3& worldPoint) const
	{
		const RigidbodyState& state = GetInternalBodyState();

		ApplyLinearImpulse(impulse);

		// The off-center part of the push acts as a twist: r x impulse.
		ApplyAngularImpulse(Math::Vector3::Cross(worldPoint - state.position, impulse));
	}

	const std::vector<JointHandle>& RigidbodyRef::GetAttachedJoints() const
	{
		return collection->GetAttachedJoints(handle);
	}
}