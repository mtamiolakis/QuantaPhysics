#pragma once

#include <QUANTA_API.h>


#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Solver/SolverBase.h>
#include <Quanta/Solver/XPBDSolver.h>
#include <Quanta/PhysicsWorldOptions.h>

#include <Quanta/Joints/JointCollection.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>

#include <Quanta/Softbodies/SoftbodyRef.h>
#include <Quanta/Joints/LinkJointRef.h>

#include <Quanta/Joints/JointDescription.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>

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
