#include "qtpch.h"
#include "SolverBase.h"

Quanta::SolverBase::SolverBase()
{}

Quanta::SolverBase::~SolverBase()
{}

void Quanta::SolverBase::SetDescription(SolverDescription desc)
{
	this->solverDescription = desc;
}

SolverDescription Quanta::SolverBase::GetDescription()
{
	return this->solverDescription;
}