#pragma once

#include <Quanta/Diagnostics/Assert.h>

#include "QUANTA_API.h"

#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Rigidbodies/Rigidbody.h>
#include <Quanta/Rigidbodies/RigidbodyDescription.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Rigidbodies/InertiaTensor.h>

#include <Quanta/ActivityManager/BodyActivity.h>
#include <Quanta/Solver/ConstraintSolvers.h>

#include <cstdint>

namespace Quanta {

	struct QUANTA_API RigidbodySet
	{
		// --- Hot data ---
		std::vector<RigidbodyHandle> indexToHandle;

		std::vector<RigidbodyState> currState;
		std::vector<RigidbodyVelocity> vel;

		std::vector<RigidbodyForces> forces; // Per-step forces, cleared after each step.

		std::vector<Math::Pose> prevPose;		// Previous step pose.
		std::vector<RigidbodyVelocity> prevVel; // Previous step velocity.

		std::vector<BodyActivity> activity; // Sleep activity.

		// World inverse inertia, set after each substep's position solve. Used for the velocity solve.
		std::vector<Math::Matrix3x3> invInertiaWorld;

		// --- Cold data for each body ---
		std::vector<RigidbodyDescriptionProperties> descriptionProperties; // The properties the body is set up with.

		// The mass frame relative to the body frame, needed to convert back when the user asks for the body's pose.
		std::vector<Math::Pose> localMassPose;

		std::vector<CollisionDetectionMode> collisionDetectionMode;

		std::vector<std::vector<JointHandle>> attachedJoints;

		std::vector<std::vector<ColliderHandle>> attachedColliders;

		RigidbodySet(int expectedBodyCount)
		{
			indexToHandle = {};

			currState = {};

			vel = {};

			prevPose = {};
			prevVel = {};

			activity = {};

			collisionDetectionMode = {};

			localMassPose = {};

			attachedJoints = {};
			attachedColliders = {};
		}

		uint32_t Size() const
		{
			return indexToHandle.size();
		}

		void ReserveCapacity(uint32_t expectedBodyCount)
		{
			// Already have the required capacity? Do nothing
			if (indexToHandle.capacity() >= expectedBodyCount)
				return;

			indexToHandle.reserve(expectedBodyCount);
			currState.reserve(expectedBodyCount);
			prevPose.reserve(expectedBodyCount);
			vel.reserve(expectedBodyCount);
			forces.reserve(expectedBodyCount);
			prevVel.reserve(expectedBodyCount);
			activity.reserve(expectedBodyCount);
			invInertiaWorld.reserve(expectedBodyCount);
			collisionDetectionMode.reserve(expectedBodyCount);
			localMassPose.reserve(expectedBodyCount);
			descriptionProperties.reserve(expectedBodyCount);
			attachedJoints.reserve(expectedBodyCount);
			attachedColliders.reserve(expectedBodyCount);
		}

		uint32_t Add(const RigidbodyDescription& desc, Math::Pose spawnPose, RigidbodyHandle handle)
		{
			const uint32_t index = (uint32_t)indexToHandle.size();

			// Keep the description settings, we may need them in some cases, to restore defaults.
			descriptionProperties.push_back({ desc.mass, desc.centerOfMass, desc.inertia, desc.centerOfMass, desc.inertia, desc.automaticCenterOfMass, desc.automaticInertiaTensor});

			// Kinematic bodies have infinite mass and inertia: the solver can never move them.
			float invMass = 0.0f;
			Math::Vector3 invInertia = Math::Vector3::Zero();

			if (!desc.isKinematic)
			{
				QT_ASSERT(desc.mass > 0.0f, "A dynamic rigidbody needs a positive mass");
				QT_ASSERT(desc.inertia.inertiaTensor.x > 0.0f && desc.inertia.inertiaTensor.y > 0.0f && desc.inertia.inertiaTensor.z > 0.0f, "A dynamic rigidbody needs a positive inertia tensor");

				invMass = 1.0f / desc.mass;
				invInertia = Math::Vector3(1.0f / desc.inertia.inertiaTensor.x, 1.0f / desc.inertia.inertiaTensor.y, 1.0f / desc.inertia.inertiaTensor.z);
			}

			// The solver works in the mass frame: origin at the center of mass, axes along the principal axes of inertia.
			// The description gives both relative to the body's own frame, so move them to world space.
			const Math::Quaternion bodyRotation = spawnPose.rotation.Normalized();

			const Math::Vector3 massPosition = Math::Pose(spawnPose.position, bodyRotation).LocalToWorld(desc.centerOfMass);
			const Math::Quaternion massRotation = (bodyRotation * desc.inertia.inertiaTensorRotation).Normalized();

			currState.push_back(RigidbodyState{ massPosition, invMass, massRotation, invInertia, desc.motionLocks.ToBits(), desc.linearDamping, desc.angularDamping, desc.gravityScale });
			vel.push_back(RigidbodyVelocity{ desc.linearVelocity, desc.angularVelocity });
			forces.push_back({ Math::Vector3::Zero(), Math::Vector3::Zero() });
			prevPose.push_back(Math::Pose(massPosition, massRotation));
			prevVel.push_back(RigidbodyVelocity{ desc.linearVelocity, desc.angularVelocity });
			activity.push_back(BodyActivity(desc.sleepVelocityThreshold, desc.sleepTime));
			invInertiaWorld.push_back(ConstraintSolvers::WorldInverseInertia(currState.back()));

			collisionDetectionMode.push_back(desc.collisionDetectionMode);

			localMassPose.push_back(Math::Pose(desc.centerOfMass, desc.inertia.inertiaTensorRotation));

			attachedJoints.push_back({});
			attachedColliders.push_back({});

			indexToHandle.push_back(handle);

			return index;
		}

		// Copies the body at 'sourceIndex' of another set to the end of this one, and returns its index here.
		uint32_t AddFrom(RigidbodySet& source, const int sourceIndex)
		{
			const uint32_t index = Size();

			indexToHandle.push_back(source.indexToHandle[sourceIndex]);

			currState.push_back(source.currState[sourceIndex]);
			vel.push_back(source.vel[sourceIndex]);
			forces.push_back(source.forces[sourceIndex]);
			prevPose.push_back(source.prevPose[sourceIndex]);
			prevVel.push_back(source.prevVel[sourceIndex]);
			activity.push_back(source.activity[sourceIndex]);
			invInertiaWorld.push_back(source.invInertiaWorld[sourceIndex]);

			descriptionProperties.push_back(source.descriptionProperties[sourceIndex]);
			localMassPose.push_back(source.localMassPose[sourceIndex]);
			collisionDetectionMode.push_back(source.collisionDetectionMode[sourceIndex]);

			attachedJoints.push_back(std::move(source.attachedJoints[sourceIndex]));
			attachedColliders.push_back(std::move(source.attachedColliders[sourceIndex]));

			return index;
		}

		/// <summary>
		/// Removes the body at the given 'index'
		/// </summary>
		/// <param name="index"></param>
		/// <param name="handle"></param>
		/// <param name="movedBodyIndex"></param>
		/// <param name="movedBodyHandle"></param>
		bool RemoveAtSwapBack(int index, RigidbodyHandle& swappedBody)
		{
			if (index >= Size())
			{
				return false;
			}

			const int lastIndex = Size() - 1;

			// Swap if not last
			if (index != lastIndex)
			{
				swappedBody = indexToHandle[lastIndex];

				currState[index] = std::move(currState[lastIndex]);
				vel[index] = std::move(vel[lastIndex]);
				forces[index] = forces[lastIndex];
				prevVel[index] = std::move(prevVel[lastIndex]);
				collisionDetectionMode[index] = std::move(collisionDetectionMode[lastIndex]);
				localMassPose[index] = std::move(localMassPose[lastIndex]);
				prevPose[index] = std::move(prevPose[lastIndex]);
				activity[index] = std::move(activity[lastIndex]);
				invInertiaWorld[index] = invInertiaWorld[lastIndex];

				attachedJoints[index] = std::move(attachedJoints[lastIndex]);
				attachedColliders[index] = std::move(attachedColliders[lastIndex]);
				descriptionProperties[index] = std::move(descriptionProperties[lastIndex]);

				indexToHandle[index] = swappedBody;
			}

			currState.pop_back();
			vel.pop_back();
			forces.pop_back();
			prevVel.pop_back();
			prevPose.pop_back();
			activity.pop_back();
			invInertiaWorld.pop_back();

			collisionDetectionMode.pop_back();
			localMassPose.pop_back();
			attachedJoints.pop_back();
			attachedColliders.pop_back();
			descriptionProperties.pop_back();

			indexToHandle.pop_back();

			return true;
		}

		// Clears all object forces.
		void ClearForces()
		{
			std::fill(forces.begin(), forces.end(), RigidbodyForces{ Math::Vector3::Zero(), Math::Vector3::Zero() });
		}

		void Clear()
		{
			indexToHandle.clear();

			currState.clear();
			vel.clear();
			forces.clear();
			prevPose.clear();
			prevVel.clear();
			activity.clear();
			invInertiaWorld.clear();

			collisionDetectionMode.clear();

			localMassPose.clear();

			attachedJoints.clear();
			attachedColliders.clear();

			descriptionProperties.clear();
		}
	};
}