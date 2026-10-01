#pragma once

#include <Quanta/Math/Vector3.h>
#include <Quanta/Math/Bounds.h>

namespace Quanta
{
	struct PhysicsWorldOptions
	{
		Math::Bounds worldBounds = {};

		Math::Vector3 gravity = {};

		float maxVelocity = 0.0f;
		float sleepVelocityThreshold = 0.0f;

		int solverSubsteps = 1;

		static PhysicsWorldOptions Default()
		{
			PhysicsWorldOptions pw;

			pw.worldBounds = Math::Bounds(Math::Vector3(-100.0f, -100.0f, -100.0f), Math::Vector3(100.0f, 100.0f, 100.0f));

			pw.gravity = Quanta::Math::Vector3(0.0f, -9.81f, 0.0f);

			pw.maxVelocity = 10.0f;
			pw.sleepVelocityThreshold = 0.01f;

			pw.solverSubsteps = 4;

			return pw;
		}
	};

	struct PhysicsWorldMemoryAllocationOptions
	{
		// RigidbodyOptions
		int initialRigidbodyAllocationSize;
		
		// Softbody Options
		int initialSoftbodyAllocationSize;

		static PhysicsWorldMemoryAllocationOptions Default()
		{
			PhysicsWorldMemoryAllocationOptions allocOptions;
			allocOptions.initialRigidbodyAllocationSize = 2048;
			
			allocOptions.initialSoftbodyAllocationSize = 16;

			return allocOptions;
		}
	};
}