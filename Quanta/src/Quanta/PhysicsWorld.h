#pragma once

#include <QUANTA_API.h>

#include <Quanta/Integrator/Integrator.h>
#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Solver/SolverBase.h>
#include <Quanta/PhysicsWorldOptions.h>

namespace Quanta
{
	// Holds all the physics data
	class QUANTA_API PhysicsWorld
	{
		PhysicsWorldMemoryAllocationOptions allocationOptions;

	public:
		PhysicsWorldOptions options;
		
		Integrator integrator;
		SoftbodyCollection softbodies;
		
		PhysicsWorld();
		PhysicsWorld(const PhysicsWorldMemoryAllocationOptions& allocOptions, const PhysicsWorldOptions& options);

		// TODO:
		// * Add integrator
		// * Add broad phase
		// * Add narrow phase

		std::unique_ptr<SolverBase> solver;

		// Step the simulation forward.
		void TimeStep(float dt);

		// Clears the simulation of all bodies.
		void Clear()
		{

		}
	};
}
