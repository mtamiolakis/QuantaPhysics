#pragma once
#include "QUANTA_API.h"
#include "SolverDescription.h"

namespace Quanta
{
	class QUANTA_API SolverBase
	{
	private:
		SolverDescription solverDescription;

	public:
		SolverBase();
		virtual ~SolverBase();

		virtual void Solve(float dt) = 0;
		void SetDescription(SolverDescription);
		SolverDescription GetDescription();

	};
};