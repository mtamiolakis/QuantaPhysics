#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Collisions/CollisionMatrix.h>

namespace Quanta
{
	struct PhysicsWorldOptions
	{
		Math::Bounds worldBounds = {};

		Math::Vector3 gravity = {};

		int solverSubsteps = 1;
		
		// Softbody Options
		bool solveDistanceConstraints;
		bool solveVolumeConstraints;

		// Collision Options
		float broadPhaseMargin = 0.02f;      // Broad phase: every collider's bounds are grown by this, so pairs are found a little before they touch
		float speculativeDistance = 0.005f;  // Narrow phase: contacts this close are made before they touch, for the contact solve's own pushes

		CollisionMatrix collisionMatrix;

		// Stability Options
		float maxVelocity = 0.0f;
		float sleepVelocityThreshold = 0.0f;

		bool useGyroscopicTerm = false;


		static PhysicsWorldOptions Default()
		{
			PhysicsWorldOptions pw;

			pw.worldBounds = Math::Bounds(Math::Vector3::Zero(), Math::Vector3(50.0f, 50.0f, 50.0f));

			pw.gravity = Quanta::Math::Vector3(0.0f, -9.81f, 0.0f);

			pw.solverSubsteps = 4;

			pw.solveDistanceConstraints = true;
			pw.solveVolumeConstraints = true;

			pw.broadPhaseMargin = 0.02f;
			pw.speculativeDistance = 0.005f;

			pw.collisionMatrix = CollisionMatrix();

			pw.maxVelocity = 15.0f;
			pw.sleepVelocityThreshold = 1.0f;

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

			allocOptions.workerCount = 16;

			return allocOptions;
		}
	};
}