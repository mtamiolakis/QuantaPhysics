#pragma once

#include <QUANTA_API.h>

#include <Quanta/Solver/SolverBase.h>
#include <Quanta/Solver/XPBDSolver.h>
#include <Quanta/PhysicsWorldOptions.h>

#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyRef.h>

#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Rigidbodies/RigidbodyDescription.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Rigidbodies/RigidbodyRef.h>

#include <Quanta/Joints/JointCollection.h>
#include <Quanta/Joints/JointDescription.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Joints/LinkJointRef.h>

namespace Quanta
{
	// Holds all the physics data
	class QUANTA_API PhysicsWorld
	{
		PhysicsWorldMemoryAllocationOptions allocationOptions;

	public:
		PhysicsWorldOptions options;

		// Body Collections
		SoftbodyCollection softbodies;
		RigidbodyCollection rigidbodies;

		// Joint Collection
		JointCollection joints;

		// Collisions
		// TODO:
		// * Add broad phase
		// * Add narrow phase
		
		// Integration & Solving
		XPBDSolver solver;

		PhysicsWorld();
		PhysicsWorld(const PhysicsWorldMemoryAllocationOptions& allocOptions, const PhysicsWorldOptions& options);

		// Step the simulation forward.
		void TimeStep(float dt);

		// ------ Softbodies -------

		SoftbodyHandle Add(const SoftbodyDescription& desc, const Math::Pose& spawnPose)
		{
			return softbodies.Add(desc, spawnPose);
		}

		void Remove(const SoftbodyHandle handle)
		{
			softbodies.Remove(handle);
		}

		SoftbodyRef GetReference(const SoftbodyHandle handle)
		{
			return softbodies.GetSoftbodyReference(handle);
		}

		// ------ Rigidbodies -------
		RigidbodyHandle Add(const RigidbodyDescription& desc, const Math::Pose& spawnPose)
		{
			return rigidbodies.Add(desc, spawnPose);
		}

		void Remove(const RigidbodyHandle& handle)
		{
			rigidbodies.Remove(handle);
		}

		RigidbodyRef GetReference(const RigidbodyHandle handle)
		{
			return rigidbodies.GetRigidbodyReference(handle);
		}

		// ------ Constraints -------
		JointHandle Add(const LinkJointDescription& desc)
		{
			return joints.Add(desc);
		}

		void Remove(const JointHandle handle)
		{
			joints.Remove(handle);
		}

		LinkJointReference GetLinkJointReference(const JointHandle handle)
		{
			return joints.GetLinkJointReference(handle);
		}

		// Clears the simulation of all bodies.
		void Clear()
		{
			softbodies.Clear();
		}
	};
}
