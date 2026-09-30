#pragma once

#include <QUANTA_API.h>

#include <Quanta/Integrator/Integrator.h>
#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Solver/SolverBase.h>

namespace Quanta
{
	// Holds all the physics data
	class QUANTA_API PhysicsWorld
	{
	public:
		PhysicsWorld();
		PhysicsWorld(int expectedSoftbodyCount, int expectedRigidbodyCount);

		Integrator integrator;
		SoftbodyCollection softbodies;


		// TODO:
		// * Add integrator
		// * Add broad phase
		// * Add narrow phase

		std::unique_ptr<SolverBase> solver;

		// Step the simulation forward.
		void TimeStep(float dt)
		{

		}

		// Clears the simulation of all bodies.
		void Clear()
		{

		}
	};
}
