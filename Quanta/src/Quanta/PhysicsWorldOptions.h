#pragma once

#include <Quanta/Math/Math.h>

namespace Quanta
{
	struct PhysicsWorldOptions
	{
		Math::Bounds worldBounds = {};

		Math::Vector3 gravity = {};

		float maxVelocity = 0.0f;
		float sleepVelocityThreshold = 0.0f;

		int solverSubsteps = 1;

		// Collision Options
		float contactOffset = 0.01f;

		static PhysicsWorldOptions Default()
		{
			PhysicsWorldOptions pw;

			pw.worldBounds = Math::Bounds(Math::Vector3::Zero(), Math::Vector3(50.0f, 50.0f, 50.0f));

			pw.gravity = Quanta::Math::Vector3(0.0f, -9.81f, 0.0f);

			pw.maxVelocity = 10.0f;
			pw.sleepVelocityThreshold = 1.0f;

			pw.solverSubsteps = 4;

			pw.contactOffset = 0.01f;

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