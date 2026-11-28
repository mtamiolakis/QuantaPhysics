#pragma once

#include <Quanta/Solver/Wide/ParticleConstraintBundle.h>
#include <Quanta/Solver/Wide/SolverContext.h>
#include <Quanta/Simd/Vector3Wide.h>
#include <Quanta/Simd/GeometryWide.h>
#include <Quanta/Softbodies/Softbody.h>
#include <Quanta/PhysicsWorldOptions.h>

namespace Quanta
{
	// The softbody dihedral bend constraint, solved wide: C = angle - restAngle, across edge ab between triangles abc and abd.
	template <>
	struct SolverConstraintTraits<DihedralBendConstraint>
	{
		using Source = DihedralBendConstraint;

		template <int W>
		using Bundle = ParticleConstraintBundle<SolverConstraintTraits, W>;

		static constexpr bool kSolvesVelocity = false;
		static constexpr bool kHasReaction = false;
		static constexpr uint32_t kWorkPerConstraint = 2;   // Relative solve cost, for splitting a colour across workers

		static constexpr int kParticles = 4;

		template <int W>
		struct Data
		{
			float restAngle[W];
			float compliance[W];
		};

		template <int W>
		static void Set(Data<W>& data, const int lane, const DihedralBendConstraint& constraint)
		{
			data.restAngle[lane] = constraint.restAngle;
			data.compliance[lane] = constraint.compliance;
		}

		template <int W>
		static void Copy(Data<W>& data, const int lane, const Data<W>& from, const int fromLane)
		{
			data.restAngle[lane] = from.restAngle[fromLane];
			data.compliance[lane] = from.compliance[fromLane];
		}

		template <int W>
		static void Pad(Data<W>& data, const int lane)
		{
			// Compliance 1 keeps the math finite for the massless dummy particles.
			data.restAngle[lane] = 0.0f;
			data.compliance[lane] = 1.0f;
		}

		static bool Enabled(const PhysicsWorldOptions& options) { return options.solveDihedralBendConstraints; }

		template <typename F>
		static void Solve(Bundle<Simd::kLanes<F>>& bundle, const SolverContext& context)
		{
			using Ops = Simd::WideOps<F>;
			using Vector3 = Simd::Vector3Wide<F>;

			ParticleWide<F> a = GatherParticles<F>(bundle.particles[0]);
			ParticleWide<F> b = GatherParticles<F>(bundle.particles[1]);
			ParticleWide<F> c = GatherParticles<F>(bundle.particles[2]);
			ParticleWide<F> d = GatherParticles<F>(bundle.particles[3]);

			const Vector3 e = b.position - a.position;
			const Vector3 n1 = Simd::Cross(c.position - a.position, e);
			const Vector3 n2 = Simd::Cross(e, d.position - a.position);

			const F eLengthSqr = Simd::LengthSquared(e);
			const F n1LengthSqr = Simd::LengthSquared(n1);
			const F n2LengthSqr = Simd::LengthSquared(n2);

			// A collapsed edge or triangle has no angle. Those lanes divide by 1 instead, and get no correction.
			const F epsilon = Ops::Splat(1e-12f);
			const F one = Ops::Splat(1.0f);
			const auto valid = Simd::And(Simd::And(Simd::Greater(eLengthSqr, epsilon), Simd::Greater(n1LengthSqr, epsilon)),
				Simd::Greater(n2LengthSqr, epsilon));

			const F eLength = Simd::Sqrt(Simd::Select(valid, eLengthSqr, one));
			const F invELength = one / eLength;
			const Vector3 m1 = n1 * (one / Simd::Select(valid, n1LengthSqr, one));
			const Vector3 m2 = n2 * (one / Simd::Select(valid, n2LengthSqr, one));

			// Gradients
			const Vector3 gC = m1 * eLength;
			const Vector3 gD = m2 * eLength;
			const Vector3 gA = m1 * (Simd::Dot(c.position - b.position, e) * invELength) + m2 * (Simd::Dot(d.position - b.position, e) * invELength);
			const Vector3 gB = -(gA + gC + gD);

			const F w = Simd::MulAdd(a.invMass, Simd::LengthSquared(gA),
				Simd::MulAdd(b.invMass, Simd::LengthSquared(gB),
					Simd::MulAdd(c.invMass, Simd::LengthSquared(gC),
						d.invMass * Simd::LengthSquared(gD))));

			// The short way round to the rest angle.
			const F angle = Simd::Atan2(Simd::Dot(Simd::Cross(n1, n2), e) * invELength, Simd::Dot(n1, n2));
			const F pi = Ops::Splat(Math::kPi);
			const F twoPi = Ops::Splat(2.0f * Math::kPi);
			F error = angle - Ops::Load(bundle.data.restAngle);
			error = Simd::Select(Simd::Greater(error, pi), error - twoPi, error);
			error = Simd::Select(Simd::Less(error, -pi), error + twoPi, error);

			const F denominator = Simd::MulAdd(Ops::Load(bundle.data.compliance), Ops::Splat(context.invHSqr), w);
			const F lambda = Simd::Select(Simd::And(valid, Simd::Greater(w, Ops::Zero())), -error / denominator, Ops::Zero());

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