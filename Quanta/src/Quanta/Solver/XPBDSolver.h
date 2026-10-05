#pragma once
#include "QUANTA_API.h"
#include "SolverBase.h"

#include <Quanta/Softbodies/SoftbodyCollection.h>

namespace Quanta
{
	class SoftbodyCollection;


	class QUANTA_API XPBDSolver : public SolverBase
	{
	private:
		SoftbodyCollection& collection;

		void SolveDistanceConstraintSet(Softbody& body, const ConstraintSet& set, float invDtSqr);
		void SolveVolumeConstraintSet(Softbody& body, const ConstraintSet& set, float invDtSqr);

	public:
		XPBDSolver(SoftbodyCollection& collection);
		~XPBDSolver();
	
		void Solve(float dt);

		void SolveSoftbodies(float dt);
	};

}

