#pragma once

#include <Quanta/Solver/Wide/ParticleConstraintBundle.h>
#include <Quanta/Solver/Wide/SolverContext.h>
#include <Quanta/Simd/Vector3Wide.h>
#include <Quanta/Softbodies/Softbody.h>
#include <Quanta/PhysicsWorldOptions.h>

namespace Quanta
{
	// Softbody distance constraint solved wide.
	template <>
	struct SolverConstraintTraits<DistanceConstraint>
	{
		using Source = DistanceConstraint;

		template <int W>
		using Bundle = ParticleConstraintBundle<SolverConstraintTraits, W>;

		static constexpr bool kSolvesVelocity = false;
		static constexpr bool kHasReaction = false;
		static constexpr uint32_t kWorkPerConstraint = 1;   // Relative solve cost, for splitting a colour across workers

		static constexpr int kParticles = 2;

		template <int W>
		struct Data
		{
			float restDistance[W];
			float compliance[W];
		};

		template <int W>
		static void Set(Data<W>& data, const int lane, const DistanceConstraint& constraint)
		{
			data.restDistance[lane] = constraint.restDistance;
			data.compliance[lane] = constraint.compliance;
		}

		template <int W>
		static void Copy(Data<W>& data, const int lane, const Data<W>& from, const int fromLane)
		{
			data.restDistance[lane] = from.restDistance[fromLane];
			data.compliance[lane] = from.compliance[fromLane];
		}

		template <int W>
		static void Pad(Data<W>& data, const int lane)
		{
			// For padding we use compliance 1 so the math stays finite even though dummy particles have zero mass
			data.restDistance[lane] = 0.0f;
			data.compliance[lane] = 1.0f;
		}

		static bool Enabled(const PhysicsWorldOptions& options) { return options.solveDistanceConstraints; }

		template <typename F>
		static void Solve(Bundle<Simd::kLanes<F>>& bundle, const SolverContext& context)
		{
			using Ops = Simd::WideOps<F>;

			ParticleWide<F> a = GatherParticles<F>(bundle.particles[0]);
			ParticleWide<F> b = GatherParticles<F>(bundle.particles[1]);

			const F w = a.invMass + b.invMass;
			const Simd::Vector3Wide<F> delta = a.position - b.position;
			const F length = Simd::Length(delta);

			// The lanes the scalar solve skips get no correction: no mass to move, or both particles at one point.
			const auto solve = Simd::And(Simd::Greater(w, Ops::Zero()), Simd::Greater(length, Ops::Zero()));

			// Skipped lanes divide by 1 instead, so nothing turns into infinity or NaN.
			const F one = Ops::Splat(1.0f);
			const Simd::Vector3Wide<F> gradient = delta * (one / Simd::Select(solve, length, one));

			const F error = length - Ops::Load(bundle.data.restDistance);
			const F denominator = Simd::MulAdd(Ops::Load(bundle.data.compliance), Ops::Splat(context.invHSqr), w);
			const F s = Simd::Select(solve, -error / denominator, Ops::Zero());

			a.position = Simd::MulAdd(gradient, s * a.invMass, a.position);
			b.position = Simd::MulAdd(gradient, -(s * b.invMass), b.position);

			ScatterParticles<F>(bundle.particles[0], a, bundle.count);
			ScatterParticles<F>(bundle.particles[1], b, bundle.count);
		}
	};
}