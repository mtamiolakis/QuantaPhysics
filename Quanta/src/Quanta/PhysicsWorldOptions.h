#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Collisions/CollisionMatrix.h>

#include <algorithm>
#include <thread>

namespace Quanta
{
	struct PhysicsWorldOptions
	{
		Math::Vector3 gravity = {};

		int solverSubsteps = 1;
		
		// Softbody Options
		bool solveDistanceConstraints = true;
		bool solveVolumeConstraints = true;

		// Collision Options
		float broadPhaseMargin = 0.1f;      // Broad phase: how far a collider can move before its tree bounds are updated.
		float speculativeDistance = 0.02f;	// Narrow phase: contacts this close are made before they touch, for the contact solve's own pushes
		float softSpeculativeDistance = 0.01f;	// The same for softbody contacts. They are rebuilt every substep, so they need less room than rigid ones (once per step).

		CollisionMatrix collisionMatrix;

		// Stability Options
		float maxLinearVelocity = FLT_MAX;		// m/s
		float maxAngularVelocity = FLT_MAX;		// rad/s
		float maxParticleVelocity = FLT_MAX;	// m/s - Max velocity for softbody particles. 

		// Sleeping Options
		bool enableSleeping = true;

		// Extra options
		bool useGyroscopicTerm = false;

		static PhysicsWorldOptions Default()
		{
			PhysicsWorldOptions pw;

			pw.gravity = Quanta::Math::Vector3(0.0f, -9.81f, 0.0f);

			pw.solverSubsteps = 4;

			pw.solveDistanceConstraints = true;
			pw.solveVolumeConstraints = true;

			pw.broadPhaseMargin = 0.02f;
			pw.speculativeDistance = 0.01f;
			pw.softSpeculativeDistance = 0.01f;

			pw.collisionMatrix = CollisionMatrix();

			pw.maxLinearVelocity = 150.0f;
			pw.maxAngularVelocity = 50.0f;
			pw.maxParticleVelocity = 15.0f;

			pw.enableSleeping = true;

			pw.useGyroscopicTerm = false;

			return pw;
		}
	};

	struct PhysicsWorldMemoryAllocationOptions
	{
		// RigidbodyOptions
		int initialRigidbodyAllocationSize;
		
		// Softbody Options
		int initialSoftbodyAllocationSize;

		// Multithreading
		int	workerCount;

		static PhysicsWorldMemoryAllocationOptions Default()
		{
			PhysicsWorldMemoryAllocationOptions allocOptions;
			allocOptions.initialRigidbodyAllocationSize = 2048;
			
			allocOptions.initialSoftbodyAllocationSize = 16;

			// One thread left for the OS. hardware_concurrency() is 0 when it can't tell: then single threaded.
			allocOptions.workerCount = std::max(1, (int)std::thread::hardware_concurrency() - 1);

			return allocOptions;
		}
	};
}