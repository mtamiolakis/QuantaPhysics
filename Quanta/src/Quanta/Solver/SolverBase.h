#pragma once
#include "QUANTA_API.h"
#include "SolverDescription.h"

namespace Quanta
{
	struct PhysicsWorldOptions;

	class QUANTA_API SolverBase
	{
	private:
		SolverDescription solverDescription;

	public:
		SolverBase();
		virtual ~SolverBase();

		virtual void Integrate(const PhysicsWorldOptions& options, float dt) = 0;
		virtual void Solve(const PhysicsWorldOptions& options, float dt) = 0;

		void SetDescription(SolverDescription);
		SolverDescription GetDescription();
	};
}