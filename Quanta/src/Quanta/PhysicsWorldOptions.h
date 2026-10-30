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
		float contactOffset = 0.02f;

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

			pw.contactOffset = 0.02f;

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