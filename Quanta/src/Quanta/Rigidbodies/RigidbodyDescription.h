#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>

#include <cassert>

using Quanta::Math::Vector3;
using Quanta::Math::Quaternion;

namespace Quanta
{
	struct QUANTA_API RigidbodyDescription
	{
		friend class RigidbodyCollection;

	private:
		float invMass = 1.0f;

		bool isKinematic = false;

		bool automaticCenterOfMass = true;
		Vector3 centerOfMass = Vector3::Zero(); // The center of mass relative to the object's origin pose.

		bool automaticInertiaTensor = true;
		Quaternion inertiaTensorRotation = Quaternion::Identity(); // The rotation of the inertia tensor
		Vector3 inertiaTensor = Vector3::One(); // The inertia tensor of this body, in a reference frame positioned at this body's center of mass and rotated by inertiaTensorRotation

	public:
		Vector3 linearVelocity = Vector3::Zero(); // Linear Velocity at spawn.
		Vector3 angularVelocity = Vector3::Zero(); // Angular Velocity at spawn.

		RigidbodyDescription()
		{
		}

		/// <summary>
		/// Set object kinematic.
		/// </summary>
		void SetKinematic(bool kinematic)
		{
			isKinematic = kinematic;
		}

		void SetMass(float mass)
		{
			assert(mass >= 1e-6f);
			invMass = 1.0f / mass;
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
		void SetInertiaTensor(Vector3 inertiaTensor, Quaternion inertiaTensorRotation)
		{
			assert(inertiaTensor > 0);
			this->inertiaTensor = inertiaTensor;
			this->inertiaTensorRotation = inertiaTensorRotation;

			automaticInertiaTensor = false;
		}
	};
}