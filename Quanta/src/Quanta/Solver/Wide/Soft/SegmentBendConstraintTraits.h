#pragma once

#include <Quanta/Solver/Wide/ParticleConstraintBundle.h>
#include <Quanta/Solver/Wide/SolverContext.h>
#include <Quanta/Simd/Vector3Wide.h>
#include <Quanta/Simd/GeometryWide.h>
#include <Quanta/Softbodies/Softbody.h>
#include <Quanta/PhysicsWorldOptions.h>

namespace Quanta
{
	// The softbody segment bend constraint (Kelager), solved wide: C = |b - centroid(a, b, c)| - restHeight, with b the shared particle.
	template <>
	struct SolverConstraintTraits<SegmentBendConstraint>
	{
		using Source = SegmentBendConstraint;

		template <int W>
		using Bundle = ParticleConstraintBundle<SolverConstraintTraits, W>;

		static constexpr bool kSolvesVelocity = false;
		static constexpr bool kHasReaction = false;
		static constexpr uint32_t kWorkPerConstraint = 1;   // Relative solve cost, for splitting a colour across workers

		static constexpr int kParticles = 3;

		template <int W>
		struct Data
		{
			float restHeight[W];
			float compliance[W];
		};

		template <int W>
		static void Set(Data<W>& data, const int lane, const SegmentBendConstraint& constraint)
		{
			data.restHeight[lane] = constraint.restHeight;
			data.compliance[lane] = constraint.compliance;
		}

		template <int W>
		static void Copy(Data<W>& data, const int lane, const Data<W>& from, const int fromLane)
		{
			data.restHeight[lane] = from.restHeight[fromLane];
			data.compliance[lane] = from.compliance[fromLane];
		}

		template <int W>
		static void Pad(Data<W>& data, const int lane)
		{
			// Compliance 1 keeps the math finite for the massless dummy particles.
			data.restHeight[lane] = 0.0f;
			data.compliance[lane] = 1.0f;
		}

		static bool Enabled(const PhysicsWorldOptions& options) { return options.solveSegmentBendConstraints; }

		template <typename F>
		static void Solve(Bundle<Simd::kLanes<F>>& bundle, const SolverContext& context)
		{
			using Ops = Simd::WideOps<F>;
			using Vector3 = Simd::Vector3Wide<F>;

			ParticleWide<F> a = GatherParticles<F>(bundle.particles[0]);
			ParticleWide<F> b = GatherParticles<F>(bundle.particles[1]);
			ParticleWide<F> c = GatherParticles<F>(bundle.particles[2]);

			const F third = Ops::Splat(1.0f / 3.0f);
			const F twoThirds = Ops::Splat(2.0f / 3.0f);
			const F one = Ops::Splat(1.0f);

			const Vector3 v = b.position - (a.position + b.position + c.position) * third;
			const F heightSqr = Simd::LengthSquared(v);

			// A straight lane has no direction to push along. Those lanes divide by 1 instead, and get no correction.
			const auto valid = Simd::Greater(heightSqr, Ops::Splat(1e-12f));
			const F height = Simd::Sqrt(Simd::Select(valid, heightSqr, one));
			const Vector3 n = v * (one / height);

			const F w = Ops::Splat(1.0f / 9.0f) * Simd::MulAdd(Ops::Splat(4.0f), b.invMass, a.invMass + c.invMass);

			const F denominator = Simd::MulAdd(Ops::Load(bundle.data.compliance), Ops::Splat(context.invHSqr), w);
			const F error = height - Ops::Load(bundle.data.restHeight);
			const F lambda = Simd::Select(Simd::And(valid, Simd::Greater(w, Ops::Zero())), -error / denominator, Ops::Zero());

			a.position = Simd::MulAdd(n, -(lambda * a.invMass * third), a.position);
			b.position = Simd::MulAdd(n, lambda * b.invMass * twoThirds, b.position);
			c.position = Simd::MulAdd(n, -(lambda * c.invMass * third), c.position);

			ScatterParticles<F>(bundle.particles[0], a, bundle.count);
			ScatterParticles<F>(bundle.particles[1], b, bundle.count);
			ScatterParticles<F>(bundle.particles[2], c, bundle.count);
		}
	};
}