#pragma once

namespace Quanta
{
	// What the solver needs to know about one constraint type to store and solve it wide.
	// Declared here, never defined: each constraint type specializes it (e.g. SolverConstraintTraits<DistanceConstraint>),
	// and a type without a specialization doesn't compile.
	//
	// Every specialization gives:
	//   using Source																				the constraint as its body stores it
	//   template <int W> using Bundle																how W of them are stored side by side (e.g. ParticleConstraintBundle)
	//   static bool Enabled(const PhysicsWorldOptions&)											whether the world options switch the type on
	//   template <typename F> static void Solve(Bundle<Simd::kLanes<F>>& bundle, float invDtSqr)	solves one bundle at the width of F
	//
	// The bundle type may ask for more (ParticleConstraintBundle needs kParticles, Data, Set and Pad).
	template <typename T>
	struct SolverConstraintTraits;
}