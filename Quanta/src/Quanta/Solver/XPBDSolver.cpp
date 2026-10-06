#include "qtpch.h"
#include "XPBDSolver.h"

#include <Quanta/Softbodies/SoftbodySolverData.h>
#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Softbodies/SoftbodySet.h>

#include <Quanta/Solver/ConstraintSolvers.h>
#include <Quanta/Math/Math.h>


Quanta::XPBDSolver::XPBDSolver(SoftbodyCollection& collection)
	: collection(collection)
{
}

Quanta::XPBDSolver::~XPBDSolver()
{}

void Quanta::XPBDSolver::Solve(float dt)
{
	SolveSoftbodies(dt);
}

void Quanta::XPBDSolver::SolveSoftbodies(float dt)
{
	SoftbodySet& activeSet = collection.GetActiveSet();
	Softbody* body = nullptr;
	float invDtSqr = 1.0f / (dt * dt);
	int sbi, i;
	for (sbi = 0; sbi < activeSet.Size(); sbi++)
	{
		// Solve the constraints of each body
		// Solve only active bodies, non active bodies
		// are static, so no need to solve.

		body = &activeSet.bodies[sbi];

		// Solve Distance Constraints
		for (i = 0; i < body->distanceConstraintSets.size(); i++)
		{
			SolveDistanceConstraintSet(*body, body->distanceConstraintSets[i], invDtSqr);
		}

		// Solve Volume Constraints
		for (int i = 0; i < body->volumeConstraintSets.size(); i++)
		{
			SolveVolumeConstraintSet(*body, body->volumeConstraintSets[i], invDtSqr);
		}
	}
}

void Quanta::XPBDSolver::SolveDistanceConstraintSet(Softbody& body, const ConstraintSet& set, float invDtSqr)
{
	DistanceConstraint* dc = nullptr;
	for (int i = set.startIndex; i < set.startIndex + set.count; i++)
	{
		dc = &body.distanceConstraints[i];
		Quanta::ConstraintSolvers::SolveDistanceConstraint(body.predictedPos[dc->a], body.predictedPos[dc->b], dc->restDistance, dc->compliance, invDtSqr);
	}
}

void Quanta::XPBDSolver::SolveVolumeConstraintSet(Softbody& body, const ConstraintSet& set, float invDtSqr)
{
	VolumeConstraint* vc = nullptr;
	for (int i = set.startIndex; i < set.startIndex + set.count; i++)
	{
		vc = &body.volumeConstraints[i];
		Quanta::ConstraintSolvers::SolveVolumeConstraint(body.predictedPos[vc->a], body.predictedPos[vc->b], body.predictedPos[vc->c], body.predictedPos[vc->d], vc->restVolume6, vc->compliance, invDtSqr);
	}
}
