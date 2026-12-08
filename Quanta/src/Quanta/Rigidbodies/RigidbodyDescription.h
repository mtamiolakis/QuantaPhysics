#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Rigidbodies/CollisionDetectionMode.h>
#include <Quanta/Rigidbodies/InertiaTensor.h>
#include <Quanta/Rigidbodies/MotionLocks.h>

#include <Quanta/Diagnostics/Assert.h>
#include <cstdint>

namespace Quanta
{
	struct QUANTA_API RigidbodyDescription
	{
		friend class RigidbodyCollection;
		friend struct RigidbodySet;
		friend class PhysicsWorld;    // Input checks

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
		MotionLocks motionLocks;	// Locked axis of movement and rotation

		float sleepVelocityThreshold = 0.1f;	// m/s: slower than this on average over sleepTime (measured by how far it moves), the body may sleep.
		float sleepTime = 0.5f;					// s: how long it must stay that slow.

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
			QT_ASSERT(inertiaTensor > 0, "The inertia tensor must be positive on every axis");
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