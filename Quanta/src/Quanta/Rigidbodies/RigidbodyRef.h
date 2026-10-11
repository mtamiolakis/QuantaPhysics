#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>

#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Rigidbodies/Rigidbody.h>
#include <Quanta/Rigidbodies/RigidbodyMemoryLocation.h>

namespace Quanta
{
	class RigidbodyCollection;
	struct JointHandle;


	class QUANTA_API RigidbodyRef
	{
	private:
		RigidbodyHandle handle;
		RigidbodyCollection* collection;

		RigidbodyState& GetInternalBodyState() const;

		RigidbodyVelocity& GetInternalVelocity() const;

		Math::Pose& GetInternalLocalMassPose() const;

	public:

		RigidbodyRef(RigidbodyHandle handle, RigidbodyCollection& collection)
			: handle(handle), collection(&collection)
		{}

		bool IsValid() const;

		bool IsKinematic() const;

		float GetMass() const;

		Math::Pose GetPose() const;

		void SetPose(Math::Pose pose) const;

		void SetPosition(Math::Vector3 pos) const;

		Math::Vector3 GetPosition() const;
		
		Math::Quaternion GetRotation() const;

		void SetRotation(Math::Quaternion rot) const;

		Math::Pose GetRigidbodyPose() const;

		Math::Quaternion GetRigidbodyRotation();
		
		void SetRigidbodyRotation(const Math::Quaternion& rot) const;
		
		void SetRigidbodyPose(const Math::Pose& pose) const;

		Math::Vector3 GetRigidbodyPosition() const;

		void SetRigidbodyPosition(const Math::Vector3& pos) const;

		Math::Vector3 GetLinearVelocity() const;
		
		void SetLinearVelocity(const Math::Vector3& vel) const;

		Math::Vector3 GetAngularVelocity() const;

		void SetAngularVelocity(const Math::Vector3& angVel) const;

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

		// Changes the linear velocity as if a push 'impulse' (mass * velocity, world space) was applied at the center of mass.
		void ApplyLinearImpulse(const Math::Vector3& impulse) const;

		// Changes the angular velocity as if a twist 'impulse' (world space) was applied to the body.
		void ApplyAngularImpulse(const Math::Vector3& impulse) const;

		// Applies 'impulse' at 'worldPoint'.
		void ApplyImpulseAtPoint(const Math::Vector3& impulse, const Math::Vector3& worldPoint) const;
	
		const std::vector<JointHandle>& GetAttachedJoints() const;
	};

}