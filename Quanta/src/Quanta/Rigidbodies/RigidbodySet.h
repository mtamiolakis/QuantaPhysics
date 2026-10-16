#pragma once

#include "QUANTA_API.h"

#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Rigidbodies/Rigidbody.h>
#include <Quanta/Rigidbodies/RigidbodyDescription.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Handles/ColliderHandle.h>

namespace Quanta {

	struct QUANTA_API RigidbodySet
	{
		// --- Hot data ---
		std::vector<RigidbodyHandle> indexToHandle;

		std::vector<RigidbodyState> currState;
		std::vector<RigidbodyVelocity> vel;

		std::vector<Math::Pose> prevPose;		// Previous step pose.
		std::vector<RigidbodyVelocity> prevVel; // Previous step velocity.

		// --- Cold data for each body ---

		// The mass frame relative to the body frame, needed to convert back when the user asks for the body's pose.
		std::vector<Math::Pose> localMassPose;

		std::vector<CollisionDetectionMode> collisionDetectionMode;

		std::vector<std::vector<JointHandle>> attachedJoints;

		std::vector<std::vector<ColliderHandle>> attachedColliders;

		RigidbodySet(int expectedBodyCount)
		{
			indexToHandle = {};
			indexToHandle.reserve(expectedBodyCount);

			currState = {};
			currState.reserve(expectedBodyCount);

			vel = {};
			vel.reserve(expectedBodyCount);

			prevPose = {};
			prevPose.reserve(expectedBodyCount);
			prevVel = {};
			prevVel.reserve(expectedBodyCount);

			collisionDetectionMode = {};
			collisionDetectionMode.reserve(expectedBodyCount);

			localMassPose = {};
			localMassPose.reserve(expectedBodyCount);

			attachedJoints = {};
			attachedColliders = {};
		}

		uint32_t Add(const RigidbodyDescription& desc, Math::Pose spawnPose, RigidbodyHandle handle)
		{
			const uint32_t index = (uint32_t)indexToHandle.size();

			// Kinematic bodies have infinite mass and inertia: the solver can never move them.
			float invMass = 0.0f;
			Math::Vector3 invInertia = Math::Vector3::Zero();

			if (!desc.isKinematic)
			{
				assert(desc.mass > 0.0f);
				assert(desc.inertiaTensor.x > 0.0f && desc.inertiaTensor.y > 0.0f && desc.inertiaTensor.z > 0.0f);

				invMass = 1.0f / desc.mass;
				invInertia = Math::Vector3(1.0f / desc.inertiaTensor.x, 1.0f / desc.inertiaTensor.y, 1.0f / desc.inertiaTensor.z);
			}

			// The solver works in the mass frame: origin at the center of mass, axes along the principal axes of inertia.
			// The description gives both relative to the body's own frame, so move them to world space.
			const Math::Quaternion bodyRotation = spawnPose.rotation.Normalized();

			const Math::Vector3 massPosition = Math::Pose(spawnPose.position, bodyRotation).LocalToWorld(desc.centerOfMass);
			const Math::Quaternion massRotation = (bodyRotation * desc.inertiaTensorRotation).Normalized();

			currState.push_back(RigidbodyState{ massPosition, invMass, massRotation, invInertia });
			vel.push_back(RigidbodyVelocity{ desc.linearVelocity, desc.angularVelocity });
			prevPose.push_back(Math::Pose(massPosition, massRotation));
			prevVel.push_back(RigidbodyVelocity{ desc.linearVelocity, desc.angularVelocity });

			collisionDetectionMode.push_back(desc.collisionDetectionMode);

			localMassPose.push_back(Math::Pose(desc.centerOfMass, desc.inertiaTensorRotation));

			attachedJoints.push_back({});
			attachedColliders.push_back({});

			indexToHandle.push_back(handle);

			// TODO: Actually calculate inertia tensor and center of mass based on colliders

			return index;
		}

		uint32_t Size()
		{
			return indexToHandle.size();
		}

		void Clear()
		{
			indexToHandle.clear();

			currState.clear();
			vel.clear();
			prevPose.clear();
			prevVel.clear();

			collisionDetectionMode.clear();

			localMassPose.clear();

			attachedJoints.clear();
			attachedColliders.clear();
		}
	};
}