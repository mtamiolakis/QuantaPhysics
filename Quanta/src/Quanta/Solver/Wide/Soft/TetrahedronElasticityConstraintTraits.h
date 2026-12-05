#pragma once

#include <Quanta/Solver/Wide/ParticleConstraintBundle.h>
#include <Quanta/Solver/Wide/SolverContext.h>
#include <Quanta/Simd/Vector3Wide.h>
#include <Quanta/Softbodies/Softbody.h>
#include <Quanta/PhysicsWorldOptions.h>

namespace Quanta
{
	// The softbody tetrahedron elasticity constraint (stable Neo-Hookean), solved wide: deviatoric C_D = |F|, then hydrostatic C_H = det(F) - restDeterminant.
	template <>
	struct SolverConstraintTraits<TetrahedronElasticityConstraint>
	{
		using Source = TetrahedronElasticityConstraint;

		template <int W>
		using Bundle = ParticleConstraintBundle<SolverConstraintTraits, W>;

		static constexpr bool kSolvesVelocity = false;
		static constexpr bool kHasReaction = false;
		static constexpr uint32_t kWorkPerConstraint = 3;   // Relative solve cost, for splitting a colour across workers

		static constexpr int kParticles = 4;

		template <int W>
		struct Data
		{
			float invRestEdges[9][W];        // Column-major: [column * 3 + row]
			float invRestDeterminant[W];     // det(invRestEdges), signed
			float restDeterminant[W];
			float hydrostaticCompliance[W];
			float deviatoricCompliance[W];
		};

		template <int W>
		static void Set(Data<W>& data, const int lane, const TetrahedronElasticityConstraint& constraint)
		{
			const Math::Matrix3x3& m = constraint.invRestEdges;
			for (int column = 0; column < 3; column++)
			{
				data.invRestEdges[column * 3 + 0][lane] = m[column].x;
				data.invRestEdges[column * 3 + 1][lane] = m[column].y;
				data.invRestEdges[column * 3 + 2][lane] = m[column].z;
			}

			data.invRestDeterminant[lane] = Math::Vector3::Dot(m[0], Math::Vector3::Cross(m[1], m[2]));
			data.restDeterminant[lane] = constraint.restDeterminant;
			data.hydrostaticCompliance[lane] = constraint.hydrostaticCompliance;
			data.deviatoricCompliance[lane] = constraint.deviatoricCompliance;
		}

		template <int W>
		static void Copy(Data<W>& data, const int lane, const Data<W>& from, const int fromLane)
		{
			for (int i = 0; i < 9; i++)
				data.invRestEdges[i][lane] = from.invRestEdges[i][fromLane];

			data.invRestDeterminant[lane] = from.invRestDeterminant[fromLane];
			data.restDeterminant[lane] = from.restDeterminant[fromLane];
			data.hydrostaticCompliance[lane] = from.hydrostaticCompliance[fromLane];
			data.deviatoricCompliance[lane] = from.deviatoricCompliance[fromLane];
		}

		template <int W>
		static void Pad(Data<W>& data, const int lane)
		{
			// Identity rest shape and compliance 1 keep the math finite for the massless dummy particles.
			for (int i = 0; i < 9; i++)
				data.invRestEdges[i][lane] = (i % 4 == 0) ? 1.0f : 0.0f;

			data.invRestDeterminant[lane] = 1.0f;
			data.restDeterminant[lane] = 1.0f;
			data.hydrostaticCompliance[lane] = 1.0f;
			data.deviatoricCompliance[lane] = 1.0f;
		}

		static bool Enabled(const PhysicsWorldOptions& options) { return options.solveTetrahedronElasticityConstraints; }

		template <typename F>
		static void Solve(Bundle<Simd::kLanes<F>>& bundle, const SolverContext& context)
		{
			using Ops = Simd::WideOps<F>;
			using Vector3 = Simd::Vector3Wide<F>;

			ParticleWide<F> a = GatherParticles<F>(bundle.particles[0]);
			ParticleWide<F> b = GatherParticles<F>(bundle.particles[1]);
			ParticleWide<F> c = GatherParticles<F>(bundle.particles[2]);
			ParticleWide<F> d = GatherParticles<F>(bundle.particles[3]);

			// m[column][row]
			F m[3][3];
			for (int column = 0; column < 3; column++)
				for (int row = 0; row < 3; row++)
					m[column][row] = Ops::Load(bundle.data.invRestEdges[column * 3 + row]);

			const F zero = Ops::Zero();
			const F one = Ops::Splat(1.0f);
			const F invHSqr = Ops::Splat(context.invHSqr);

			// ---- Deviatoric: resists stretching and shearing ----
			{
				const Vector3 e0 = b.position - a.position;
				const Vector3 e1 = c.position - a.position;
				const Vector3 e2 = d.position - a.position;

				// F's columns: the edges combined by each column of invRestEdges.
				const Vector3 f0 = Simd::MulAdd(e2, m[0][2], Simd::MulAdd(e1, m[0][1], e0 * m[0][0]));
				const Vector3 f1 = Simd::MulAdd(e2, m[1][2], Simd::MulAdd(e1, m[1][1], e0 * m[1][0]));
				const Vector3 f2 = Simd::MulAdd(e2, m[2][2], Simd::MulAdd(e1, m[2][1], e0 * m[2][0]));

				const F normSqr = Simd::LengthSquared(f0) + Simd::LengthSquared(f1) + Simd::LengthSquared(f2);

				// A collapsed lane (F = 0) has no direction to push along: it divides by 1 instead, and gets no correction.
				const auto valid = Simd::Greater(normSqr, zero);
				const F norm = Simd::Sqrt(Simd::Select(valid, normSqr, one));
				const F invNorm = one / norm;

				// dC/dF = F / |F|: the particles' gradients are the columns of dC/dF * invRestEdgesᵀ.
				const Vector3 gB = Simd::MulAdd(f2, m[2][0], Simd::MulAdd(f1, m[1][0], f0 * m[0][0])) * invNorm;
				const Vector3 gC = Simd::MulAdd(f2, m[2][1], Simd::MulAdd(f1, m[1][1], f0 * m[0][1])) * invNorm;
				const Vector3 gD = Simd::MulAdd(f2, m[2][2], Simd::MulAdd(f1, m[1][2], f0 * m[0][2])) * invNorm;
				const Vector3 gA = -(gB + gC + gD);

				const F w = Simd::MulAdd(a.invMass, Simd::LengthSquared(gA),
					Simd::MulAdd(b.invMass, Simd::LengthSquared(gB),
						Simd::MulAdd(c.invMass, Simd::LengthSquared(gC),
							d.invMass * Simd::LengthSquared(gD))));

				const F denominator = Simd::MulAdd(Ops::Load(bundle.data.deviatoricCompliance), invHSqr, w);
				const F lambda = Simd::Select(Simd::And(valid, Simd::Greater(w, zero)), -norm / denominator, zero);

				a.position = Simd::MulAdd(gA, lambda * a.invMass, a.position);
				b.position = Simd::MulAdd(gB, lambda * b.invMass, b.position);
				c.position = Simd::MulAdd(gC, lambda * c.invMass, c.position);
				d.position = Simd::MulAdd(gD, lambda * d.invMass, d.position);
			}

			// ---- Hydrostatic: resists volume change, from the positions the deviatoric part left ----
			{
				const Vector3 e0 = b.position - a.position;
				const Vector3 e1 = c.position - a.position;
				const Vector3 e2 = d.position - a.position;

				// det(F) = det(edges) * det(invRestEdges)
				const F invRestDeterminant = Ops::Load(bundle.data.invRestDeterminant);

				const Vector3 gB = Simd::Cross(e1, e2) * invRestDeterminant;
				const Vector3 gC = Simd::Cross(e2, e0) * invRestDeterminant;
				const Vector3 gD = Simd::Cross(e0, e1) * invRestDeterminant;
				const Vector3 gA = -(gB + gC + gD);

				const F w = Simd::MulAdd(a.invMass, Simd::LengthSquared(gA),
					Simd::MulAdd(b.invMass, Simd::LengthSquared(gB),
						Simd::MulAdd(c.invMass, Simd::LengthSquared(gC),
							d.invMass * Simd::LengthSquared(gD))));

				const F error = Simd::Dot(e0, gB) - Ops::Load(bundle.data.restDeterminant);
				const F denominator = Simd::MulAdd(Ops::Load(bundle.data.hydrostaticCompliance), invHSqr, w);

				// The lanes the scalar solve skips (nothing can move) get no correction. Their division may give
				// infinity, but Select replaces it before anything multiplies it.
				const F lambda = Simd::Select(Simd::Greater(w, zero), -error / denominator, zero);

				a.position = Simd::MulAdd(gA, lambda * a.invMass, a.position);
				b.position = Simd::MulAdd(gB, lambda * b.invMass, b.position);
				c.position = Simd::MulAdd(gC, lambda * c.invMass, c.position);
				d.position = Simd::MulAdd(gD, lambda * d.invMass, d.position);
			}

			ScatterParticles<F>(bundle.particles[0], a, bundle.count);
			ScatterParticles<F>(bundle.particles[1], b, bundle.count);
			ScatterParticles<F>(bundle.particles[2], c, bundle.count);
			ScatterParticles<F>(bundle.particles[3], d, bundle.count);
		}
	};
}