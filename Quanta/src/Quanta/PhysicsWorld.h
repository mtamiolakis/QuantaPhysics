#pragma once

#include <QUANTA_API.h>

#include <Quanta/Integrator/Integrator.h>
#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Solver/SolverBase.h>
#include <Quanta/Solver/XPBDSolver.h>
#include <Quanta/PhysicsWorldOptions.h>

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

		// Collisions
		// TODO:
		// * Add broad phase
		// * Add narrow phase
		
		// Integration & Solving
		Integrator integrator;
		XPBDSolver solver;

		PhysicsWorld();
		PhysicsWorld(const PhysicsWorldMemoryAllocationOptions& allocOptions, const PhysicsWorldOptions& options);


		// Step the simulation forward.
		void TimeStep(float dt);

		// Clears the simulation of all bodies.
		void Clear()
		{

		}
	};
}
