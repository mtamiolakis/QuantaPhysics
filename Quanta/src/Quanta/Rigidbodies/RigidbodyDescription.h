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
	/**
	 * @brief The settings a rigidbody is created with. Pass it to PhysicsWorld::AddRigidbody.
	 *
	 * By default the body is dynamic with a mass of 1, and its center of mass and inertia are computed from its colliders.
	 * @ingroup Rigidbodies
	 */
	struct QUANTA_API RigidbodyDescription
	{
		friend class RigidbodyCollection;
		friend struct RigidbodySet;
		friend class PhysicsWorld;    // Input checks
		friend struct RigidbodyDescriptionLayout;	// The C API's layout checks

	private:
		float mass = 1.0f;

		bool isKinematic = false;

		bool automaticCenterOfMass = true;
		Math::Vector3 centerOfMass = Math::Vector3::Zero(); // The center of mass relative to the object's origin pose.

		bool automaticInertiaTensor = true;
		InertiaTensor inertia = { Math::Vector3::One(), Math::Quaternion::Identity() };

		CollisionDetectionMode collisionDetectionMode = CollisionDetectionMode::Speculative;

	public:
		Math::Vector3 linearVelocity = Math::Vector3::Zero();	///< The velocity at spawn, in world space.
		Math::Vector3 angularVelocity = Math::Vector3::Zero();	///< The angular velocity at spawn in radians per second, in world space.

		float linearDamping = 0.0f;		///< How fast the velocity fades, per second. 0 for none.
		float angularDamping = 0.05f;	///< How fast the angular velocity fades, per second. 0 for none.

		float gravityScale = 1.0f;		///< Multiplies the world's gravity for this body. 0 for no gravity.
		MotionLocks motionLocks;		///< The world axes the body can't move along or rotate around.

		float sleepVelocityThreshold = 0.1f;	///< Slower than this on average over `sleepTime`, the body may fall asleep.
		float sleepTime = 0.5f;					///< How long, in seconds, the body must stay that slow to become a sleep candidate.

		/** @brief Creates a dynamic body description with the default settings. */
		RigidbodyDescription()
		{}

		/**
		 * @brief Creates a dynamic body description with the given mass.
		 * @param mass The mass. Must be positive.
		 */
		static RigidbodyDescription Dynamic(float mass = 1.0f)
		{
			RigidbodyDescription desc;
			desc.mass = mass;
			return desc;
		}

		/** @brief Creates a kinematic body description. */
		static RigidbodyDescription Kinematic()
		{
			RigidbodyDescription desc;
			desc.isKinematic = true;
			return desc;
		}

		/**
		 * @brief Makes the body kinematic or dynamic.
		 *
		 * A kinematic body isn't moved by gravity, forces or collisions, only by its velocity or by moving it directly.
		 * It pushes dynamic bodies as if it had infinite mass.
		 *
		 * @param kinematic `true` for kinematic, `false` for dynamic.
		 */
		void SetKinematic(bool kinematic)
		{
			isKinematic = kinematic;
		}

		/** @brief Returns whether the body is kinematic. */
		bool IsKinematic() const
		{
			return isKinematic;
		}

		/**
		 * @brief Sets the body's mass.
		 * @param mass The mass. Must be positive.
		 */
		void SetMass(float mass)
		{
			this->mass = mass;
		}

		/** @brief Gets the body's mass. */
		float GetMass() const
		{
			return mass;
		}

		/**
		 * @brief Turns the automatic center of mass on or off. On by default.
		 * @param enabled `true` to compute it from the colliders, undoing SetCenterOfMass.
		 *                `false` to use the center given to SetCenterOfMass, or the body's origin if none was.
		 */
		void SetAutomaticCenterOfMass(bool enabled = true)
		{
			automaticCenterOfMass = enabled;
		}

		/**
		 * @brief Sets a fixed center of mass instead of computing it from the colliders.
		 * @param centerOfMass The center of mass, relative to the body's origin.
		 */
		void SetCenterOfMass(Math::Vector3 centerOfMass)
		{
			automaticCenterOfMass = false;
			this->centerOfMass = centerOfMass;
		}

		/** @brief Returns whether the center of mass is computed from the colliders. */
		bool HasAutomaticCenterOfMass() const
		{
			return automaticCenterOfMass;
		}

		/** @brief Gets the fixed center of mass, relative to the body's origin. Unused while it's automatic. */
		Math::Vector3 GetCenterOfMass() const
		{
			return centerOfMass;
		}

		/**
		 * @brief Turns the automatic inertia on or off. On by default.
		 * @param enabled `true` to compute it from the colliders and the mass, undoing SetInertiaTensor.
		 *                `false` to use the inertia given to SetInertiaTensor, or (1, 1, 1) if none was.
		 */
		void SetAutomaticInertiaTensor(bool enabled = true)
		{
			automaticInertiaTensor = enabled;
		}

		/**
		 * @brief Sets a fixed inertia instead of computing it from the colliders.
		 * @param inertiaTensor The moments of inertia around the center of mass, with the mass included. Must be positive on every axis.
		 * @param inertiaTensorRotation The rotation of the inertia's axes, relative to the body.
		 */
		void SetInertiaTensor(Math::Vector3 inertiaTensor, Math::Quaternion inertiaTensorRotation)
		{
			QT_ASSERT(inertiaTensor > 0, "The inertia tensor must be positive on every axis");
			this->inertia = { inertiaTensor, inertiaTensorRotation };

			automaticInertiaTensor = false;
		}

		/** @brief Returns whether the inertia is computed from the colliders and the mass. */
		bool HasAutomaticInertiaTensor() const
		{
			return automaticInertiaTensor;
		}

		/** @brief Gets the fixed inertia. Unused while it's automatic. */
		InertiaTensor GetInertiaTensor() const
		{
			return inertia;
		}

		/**
		 * @brief Sets how the body's contacts are found. Speculative by default.
		 * @param mode The detection mode.
		 */
		void SetCollisionDetectionMode(const CollisionDetectionMode mode)
		{
			collisionDetectionMode = mode;
		}

		/** @brief Gets how the body's contacts are found. */
		CollisionDetectionMode GetCollisionDetectionMode() const
		{
			return collisionDetectionMode;
		}
	};
}