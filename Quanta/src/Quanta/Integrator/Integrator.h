#pragma once

#include <QUANTA_API.h>

#include <Quanta/Softbodies/SoftbodyCollection.h>

namespace Quanta
{

	class QUANTA_API Integrator
	{
	private:
		const SoftbodyCollection& softbodies;

	public:
		Integrator(const SoftbodyCollection& softbodies);

		// Moves objects forward in time
		void IntegrateSoftbodies(float dt);
		
		void IntegrateRigidbodies(float dt);
	};

}
