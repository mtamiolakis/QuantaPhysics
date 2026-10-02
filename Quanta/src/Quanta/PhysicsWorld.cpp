#include <qtpch.h>

#include "PhysicsWorld.h"

Quanta::PhysicsWorld::PhysicsWorld()
	:PhysicsWorld::PhysicsWorld(PhysicsWorldMemoryAllocationOptions::Default(), PhysicsWorldOptions::Default())
{
	
}

Quanta::PhysicsWorld::PhysicsWorld(const PhysicsWorldMemoryAllocationOptions& allocOptions, const PhysicsWorldOptions& options)
	:allocationOptions(allocOptions), softbodies(allocOptions.initialSoftbodyAllocationSize), integrator(softbodies), options(options)
{
}

// Step the simulation forward.
inline void Quanta::PhysicsWorld::TimeStep(float dt)
{
	if (dt == 0)
	{
		return;
	}

	float subStepDt = dt / options.solverSubsteps;


	for (int n = 0; n < options.solverSubsteps; n++)
	{
		// Start with integrating particles
		integrator.PreSolve(options, subStepDt);

		// Solve

		// Post Solve
		integrator.PostSolve(subStepDt);
	}
}
