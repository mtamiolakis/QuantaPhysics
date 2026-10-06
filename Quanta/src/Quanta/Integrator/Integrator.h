#pragma once

#include <QUANTA_API.h>

#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/PhysicsWorldOptions.h>
#include <cmath>

namespace Quanta
{

	class QUANTA_API Integrator
	{
	private:
		SoftbodyCollection& softbodies;

		void IntegrateSoftbody(Softbody& body, const PhysicsWorldOptions& worldOptions, float dt);

		void PostSolveSoftbody(Softbody& body, const PhysicsWorldOptions& worldOptions, float dt);

		// Moves objects forward in time
		void IntegrateSoftbodies(const PhysicsWorldOptions& worldOptions, float dt);
		
		void IntegrateRigidbodies(const PhysicsWorldOptions& worldOptions, float dt);

	public:
		Integrator(SoftbodyCollection& softbodies);

		void PreSolve(const PhysicsWorldOptions& worldOptions, float dt);

		void PostSolve(const PhysicsWorldOptions& worldOptions, float dt);
	};

}
