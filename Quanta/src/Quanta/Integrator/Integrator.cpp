#include "qtpch.h"
#include "Integrator.h"

Quanta::Integrator::Integrator(const SoftbodyCollection& softbodies)
	:softbodies(softbodies)
{}

void Quanta::Integrator::IntegrateSoftbodies(float dt)
{

}

void Quanta::Integrator::IntegrateRigidbodies(float dt)
{}
