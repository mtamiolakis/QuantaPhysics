#pragma once

#include "Core.h"

struct QUANTA_API SolverDescription
{
	float timeStep;
	int subSteps;

	static SolverDescription Default()
	{
		return { 0.02f, 4 };
	}
};