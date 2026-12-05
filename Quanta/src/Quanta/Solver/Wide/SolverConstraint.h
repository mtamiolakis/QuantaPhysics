#pragma once

namespace Quanta
{
	// What the solver needs to know about one constraint type to store it in bundles and solve it.
	// Declared here, never defined: each constraint type specializes it (e.g. SolverConstraintTraits<DistanceConstraint>),
	// and a type without a specialization doesn't compile.
	//
	// Every specialization gives:
	//   using Source																				the constraint as its body stores it
	//   template <int W> using Bundle																how W of them are stored side by side (e.g. ParticleConstraintBundle)
	//   static bool Enabled(const PhysicsWorldOptions&)											whether the world options switch the type on
	//   static constexpr bool kSolvesVelocity														whether it also has a velocity pass
	//	 static constexpr bool kHasReaction															whether its bundles record what it applied each step
	//   static constexpr uint32_t kWorkPerConstraint												its relative solve cost, for splitting a colour across workers
	//   template <typename F> static void Solve(Bundle<Simd::kLanes<F>>&, const SolverContext&)	solves one bundle at the width of F
	//   template <typename F> static void SolveVelocity(...)										the same for the velocity pass, if it has one
	//
	// The bundle type may ask for more (ParticleConstraintBundle needs kParticles, Data, Set and Pad).
	// ParticleConstraintBundle also stores the particles' previous positions when the traits set kUsesPreviousPositions.
	template <typename T>
	struct SolverConstraintTraits;
}