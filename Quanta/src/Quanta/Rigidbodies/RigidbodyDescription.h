#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Rigidbodies/Rigidbody.h>
#include <Quanta/Rigidbodies/InertiaTensor.h>

#include <cassert>
#include <stdint.h>

namespace Quanta
{
	struct QUANTA_API RigidbodyDescription
	{
		friend class RigidbodyCollection;
		friend struct RigidbodySet;

	private:
		float mass = 1.0f;

		bool isKinematic = false;

		bool automaticCenterOfMass = true;
		Math::Vector3 centerOfMass = Math::Vector3::Zero(); // The center of mass relative to the object's origin pose.

		bool automaticInertiaTensor = true;
		InertiaTensor inertia = { Math::Vector3::One(), Math::Quaternion::Identity() };

		CollisionDetectionMode collisionDetectionMode = CollisionDetectionMode::Speculative;

	public:
		Math::Vector3 linearVelocity = Math::Vector3::Zero(); // Linear Velocity at spawn.
		Math::Vector3 angularVelocity = Math::Vector3::Zero(); // Angular Velocity at spawn.

		float linearDamping = 0.0f;
		float angularDamping = 0.05f;

		float gravityScale = 1.0f;	// Gravity multiplier.

		float sleepVelocityThreshold = 0.15f;	// 0.15 m/s					- The velocity under which a body can sleep.
		uint8_t sleepTimestepsThreshold = 25;	// 25 * 0.02 s/step = 0.5s	- How many timesteps a body should be under the sleep velocity threshold in order to sleep.

		RigidbodyDescription()
		{}

		/// <summary>
		/// Set object kinematic.
		/// </summary>
		void SetKinematic(bool kinematic)
		{
			isKinematic = kinematic;
		}

		void SetMass(float mass)
		{
			this->mass = mass;
		}

		void SetAutomaticCenterOfMass()
		{
			automaticCenterOfMass = true;
		}

		/// <summary>
		/// Use this to force custom center of mass.
		/// If not used an automatic center of mass based on colliders
		/// will be used.
		/// </summary>
		void SetCenterOfMass(Math::Vector3 centerOfMass)
		{
			automaticCenterOfMass = false;
			this->centerOfMass = centerOfMass;
		}

		void SetAutomaticInertiaTensor()
		{
			automaticInertiaTensor = true;
		}

		/// <summary>
		/// Use this to force custom inertia tensor.
		/// If not used an automatic inertia tensor based on colliders will be used.
		/// </summary>
		/// <param name="inertiaTensor">The inertia tensor of this body, in a reference frame positioned at this body's center of mass and rotated by inertiaTensorRotation</param>
		/// <param name="inertiaTensorRotation">The rotation of the inertia tensor</param>
		void SetInertiaTensor(Math::Vector3 inertiaTensor, Math::Quaternion inertiaTensorRotation)
		{
			assert(inertiaTensor > 0);
			this->inertia = { inertiaTensor, inertiaTensorRotation };

			automaticInertiaTensor = false;
		}

		void SetCollisionDetectionMode(const CollisionDetectionMode mode)
		{
			collisionDetectionMode = mode;
		}

		CollisionDetectionMode GetCollisionDetectionMode() const
		{
			return collisionDetectionMode;
		}
	};
}