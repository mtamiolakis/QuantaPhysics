#pragma once
#include "QUANTA_API.h"
#include "SolverBase.h"
namespace Quanta
{

class QUANTA_API XPBDSolver
{
public:
	XPBDSolver();
	~XPBDSolver();
	
	void Step(float timeStep);
};

}

