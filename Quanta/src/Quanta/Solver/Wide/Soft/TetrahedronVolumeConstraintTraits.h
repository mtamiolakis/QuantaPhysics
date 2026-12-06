#pragma once

#include <Quanta/Solver/Wide/ParticleConstraintBundle.h>
#include <Quanta/Solver/Wide/SolverContext.h>
#include <Quanta/Simd/Vector3Wide.h>
#include <Quanta/Softbodies/Softbody.h>
#include <Quanta/PhysicsWorldOptions.h>

namespace Quanta
{
	// The softbody volume constraint, solved wide: C = 6 (V - restVolume), with 6V = dot(cross(pb - pa, pc - pa), pd - pa).
	template <>
	struct SolverConstraintTraits<TetrahedronVolumeConstraint>
	{
		using Source = TetrahedronVolumeConstraint;

		template <int W>
		using Bundle = ParticleConstraintBundle<SolverConstraintTraits, W>;

		static constexpr bool kSolvesVelocity = false;
		static constexpr bool kHasReaction = false;
		static constexpr uint32_t kWorkPerConstraint = 1;   // Relative solve cost, for splitting a colour across workers

		static constexpr int kParticles = 4;

		template <int W>
		struct Data
		{
			float restVolume6[W];   // 6 * restVolume, to avoid per step divisions
			float compliance[W];    // compliance * 36 so that it matches the multiplied volume used as constraint.
		};

		template <int W>
		static void Set(Data<W>& data, const int lane, const TetrahedronVolumeConstraint& constraint)
		{
			data.restVolume6[lane] = constraint.restVolume6;
			data.compliance[lane] = constraint.compliance;
		}

		template <int W>
		static void Copy(Data<W>& data, const int lane, const Data<W>& from, const int fromLane)
		{
			data.restVolume6[lane] = from.restVolume6[fromLane];
			data.compliance[lane] = from.compliance[fromLane];
		}

		template <int W>
		static void Pad(Data<W>& data, const int lane)
		{
			// We use compliance 1, so that the math stays finite, even though the dummy particles have 0 mass.
			data.restVolume6[lane] = 0.0f;
			data.compliance[lane] = 1.0f;
		}

		static bool Enabled(const PhysicsWorldOptions& options) { return options.solveTetrahedronVolumeConstraints; }

		template <typename F>
		static void Solve(Bundle<Simd::kLanes<F>>& bundle, const SolverContext& context)
		{
			using Ops = Simd::WideOps<F>;
			using Vector3 = Simd::Vector3Wide<F>;

			ParticleWide<F> a = GatherParticles<F>(bundle.particles[0]);
			ParticleWide<F> b = GatherParticles<F>(bundle.particles[1]);
			ParticleWide<F> c = GatherParticles<F>(bundle.particles[2]);
			ParticleWide<F> d = GatherParticles<F>(bundle.particles[3]);

			// Gradients
			const Vector3 gA = Simd::Cross(d.position - b.position, c.position - b.position);
			const Vector3 gB = Simd::Cross(c.position - a.position, d.position - a.position);
			const Vector3 gC = Simd::Cross(d.position - a.position, b.position - a.position);
			const Vector3 gD = Simd::Cross(b.position - a.position, c.position - a.position);

			const F w = Simd::MulAdd(a.invMass, Simd::LengthSquared(gA),
				Simd::MulAdd(b.invMass, Simd::LengthSquared(gB),
					Simd::MulAdd(c.invMass, Simd::LengthSquared(gC),
						d.invMass * Simd::LengthSquared(gD))));

			const F error = Simd::Dot(gD, d.position - a.position) - Ops::Load(bundle.data.restVolume6);
			const F denominator = Simd::MulAdd(Ops::Load(bundle.data.compliance), Ops::Splat(context.invHSqr), w);

			// The lanes the scalar solve skips (nothing can move) get no correction. Their division may give
			// infinity, but Select replaces it before anything multiplies it.
			const F lambda = Simd::Select(Simd::Greater(w, Ops::Zero()), -error / denominator, Ops::Zero());

			a.position = Simd::MulAdd(gA, lambda * a.invMass, a.position);
			b.position = Simd::MulAdd(gB, lambda * b.invMass, b.position);
			c.position = Simd::MulAdd(gC, lambda * c.invMass, c.position);
			d.position = Simd::MulAdd(gD, lambda * d.invMass, d.position);

			ScatterParticles<F>(bundle.particles[0], a, bundle.count);
			ScatterParticles<F>(bundle.particles[1], b, bundle.count);
			ScatterParticles<F>(bundle.particles[2], c, bundle.count);
			ScatterParticles<F>(bundle.particles[3], d, bundle.count);
		}
	};
}