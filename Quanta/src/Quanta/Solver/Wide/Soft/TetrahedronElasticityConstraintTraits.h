#pragma once

#include <Quanta/Solver/Wide/ParticleConstraintBundle.h>
#include <Quanta/Solver/Wide/SolverContext.h>
#include <Quanta/Simd/Vector3Wide.h>
#include <Quanta/Softbodies/Softbody.h>
#include <Quanta/PhysicsWorldOptions.h>

namespace Quanta
{
	// The softbody tetrahedron elasticity constraint (Neo-Hookean), solved wide: deviatoric C_dev = sqrt(|tr(FᵀF) - 3|), then hydrostatic C_hyd = det(F) - 1.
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
		static constexpr bool kUsesPreviousPositions = true;   // For the β damping

		template <int W>
		struct Data
		{
			float invRestEdges[9][W];        // Column-major: [column * 3 + row]
			float invRestDeterminant[W];     // det(invRestEdges), signed
			float hydrostaticCompliance[W];
			float deviatoricCompliance[W];
			float hydrostaticDamping[W];     // β (s)
			float deviatoricDamping[W];      // β (s)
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
			data.hydrostaticCompliance[lane] = constraint.hydrostaticCompliance;
			data.deviatoricCompliance[lane] = constraint.deviatoricCompliance;
			data.hydrostaticDamping[lane] = constraint.hydrostaticDamping;
			data.deviatoricDamping[lane] = constraint.deviatoricDamping;
		}

		template <int W>
		static void Copy(Data<W>& data, const int lane, const Data<W>& from, const int fromLane)
		{
			for (int i = 0; i < 9; i++)
				data.invRestEdges[i][lane] = from.invRestEdges[i][fromLane];

			data.invRestDeterminant[lane] = from.invRestDeterminant[fromLane];
			data.hydrostaticCompliance[lane] = from.hydrostaticCompliance[fromLane];
			data.deviatoricCompliance[lane] = from.deviatoricCompliance[fromLane];
			data.hydrostaticDamping[lane] = from.hydrostaticDamping[fromLane];
			data.deviatoricDamping[lane] = from.deviatoricDamping[fromLane];
		}

		template <int W>
		static void Pad(Data<W>& data, const int lane)
		{
			// Identity rest shape and compliance 1 keep the math finite for the massless dummy particles.
			for (int i = 0; i < 9; i++)
				data.invRestEdges[i][lane] = (i % 4 == 0) ? 1.0f : 0.0f;

			data.invRestDeterminant[lane] = 1.0f;
			data.hydrostaticCompliance[lane] = 1.0f;
			data.deviatoricCompliance[lane] = 1.0f;
			data.hydrostaticDamping[lane] = 0.0f;
			data.deviatoricDamping[lane] = 0.0f;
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

			const Vector3 prevA = GatherPreviousPositions<F>(bundle.previous.previous[0]);
			const Vector3 prevB = GatherPreviousPositions<F>(bundle.previous.previous[1]);
			const Vector3 prevC = GatherPreviousPositions<F>(bundle.previous.previous[2]);
			const Vector3 prevD = GatherPreviousPositions<F>(bundle.previous.previous[3]);

			// m[column][row]
			F m[3][3];
			for (int column = 0; column < 3; column++)
				for (int row = 0; row < 3; row++)
					m[column][row] = Ops::Load(bundle.data.invRestEdges[column * 3 + row]);

			const F zero = Ops::Zero();
			const F one = Ops::Splat(1.0f);
			const F invHSqr = Ops::Splat(context.invHSqr);
			const F invH = Ops::Splat(1.0f / context.h);

			// ---- Deviatoric: C_dev = sqrt(|tr(FᵀF) - 3|), dC_dev/dF = sign(tr(FᵀF) - 3) * F / C_dev ----
			{
				const Vector3 e0 = b.position - a.position;
				const Vector3 e1 = c.position - a.position;
				const Vector3 e2 = d.position - a.position;

				const Vector3 f0 = Simd::MulAdd(e2, m[0][2], Simd::MulAdd(e1, m[0][1], e0 * m[0][0]));
				const Vector3 f1 = Simd::MulAdd(e2, m[1][2], Simd::MulAdd(e1, m[1][1], e0 * m[1][0]));
				const Vector3 f2 = Simd::MulAdd(e2, m[2][2], Simd::MulAdd(e1, m[2][1], e0 * m[2][0]));

				const F strain = Simd::LengthSquared(f0) + Simd::LengthSquared(f1) + Simd::LengthSquared(f2) - Ops::Splat(3.0f);
				const F cDev = Simd::Sqrt(Simd::Select(Simd::Greater(strain, zero), strain, zero - strain));

				// Lanes near rest have no gradient direction, and their correction is zero anyway.
				const auto active = Simd::Greater(cDev, Ops::Splat(1e-6f));
				const F sign = Simd::Select(Simd::Greater(strain, zero), one, zero - one);
				const F scale = Simd::Select(active, sign / Simd::Select(active, cDev, one), zero);

				// The particles' gradients are the columns of dC/dF * invRestEdgesᵀ.
				const Vector3 devB = Simd::MulAdd(f2, m[2][0], Simd::MulAdd(f1, m[1][0], f0 * m[0][0])) * scale;
				const Vector3 devC = Simd::MulAdd(f2, m[2][1], Simd::MulAdd(f1, m[1][1], f0 * m[0][1])) * scale;
				const Vector3 devD = Simd::MulAdd(f2, m[2][2], Simd::MulAdd(f1, m[1][2], f0 * m[0][2])) * scale;
				const Vector3 devA = -(devB + devC + devD);

				const F w = Simd::MulAdd(a.invMass, Simd::LengthSquared(devA), Simd::MulAdd(b.invMass, Simd::LengthSquared(devB),
					Simd::MulAdd(c.invMass, Simd::LengthSquared(devC), d.invMass * Simd::LengthSquared(devD))));

				// Damping (Macklin 2016): γ = compliance * β / h, against the constraint's rate over the substep.
				const F compliance = Ops::Load(bundle.data.deviatoricCompliance);
				const F gamma = compliance * Ops::Load(bundle.data.deviatoricDamping) * invH;
				const F rate = Simd::Dot(devA, a.position - prevA) + Simd::Dot(devB, b.position - prevB)
					+ Simd::Dot(devC, c.position - prevC) + Simd::Dot(devD, d.position - prevD);

				const F denominator = Simd::MulAdd(one + gamma, w, compliance * invHSqr);

				const auto solvable = Simd::Greater(denominator, zero);
				const F lambda = Simd::Select(solvable, (zero - cDev - gamma * rate) / Simd::Select(solvable, denominator, one), zero);

				a.position = Simd::MulAdd(devA, lambda * a.invMass, a.position);
				b.position = Simd::MulAdd(devB, lambda * b.invMass, b.position);
				c.position = Simd::MulAdd(devC, lambda * c.invMass, c.position);
				d.position = Simd::MulAdd(devD, lambda * d.invMass, d.position);
			}

			// ---- Hydrostatic: C_hyd = det(F) - 1, with det(F) = det(edges) * det(invRestEdges), from the updated positions ----
			{
				const Vector3 e0 = b.position - a.position;
				const Vector3 e1 = c.position - a.position;
				const Vector3 e2 = d.position - a.position;

				const F invRestDeterminant = Ops::Load(bundle.data.invRestDeterminant);

				const Vector3 hydB = Simd::Cross(e1, e2) * invRestDeterminant;
				const Vector3 hydC = Simd::Cross(e2, e0) * invRestDeterminant;
				const Vector3 hydD = Simd::Cross(e0, e1) * invRestDeterminant;
				const Vector3 hydA = -(hydB + hydC + hydD);

				const F w = Simd::MulAdd(a.invMass, Simd::LengthSquared(hydA), Simd::MulAdd(b.invMass, Simd::LengthSquared(hydB),
					Simd::MulAdd(c.invMass, Simd::LengthSquared(hydC), d.invMass * Simd::LengthSquared(hydD))));

				const F compliance = Ops::Load(bundle.data.hydrostaticCompliance);
				const F gamma = compliance * Ops::Load(bundle.data.hydrostaticDamping) * invH;
				const F rate = Simd::Dot(hydA, a.position - prevA) + Simd::Dot(hydB, b.position - prevB)
					+ Simd::Dot(hydC, c.position - prevC) + Simd::Dot(hydD, d.position - prevD);

				const F denominator = Simd::MulAdd(one + gamma, w, compliance * invHSqr);

				const F cHyd = Simd::Dot(e0, hydB) - one;

				const auto solvable = Simd::Greater(denominator, zero);
				const F lambda = Simd::Select(solvable, (zero - cHyd - gamma * rate) / Simd::Select(solvable, denominator, one), zero);

				a.position = Simd::MulAdd(hydA, lambda * a.invMass, a.position);
				b.position = Simd::MulAdd(hydB, lambda * b.invMass, b.position);
				c.position = Simd::MulAdd(hydC, lambda * c.invMass, c.position);
				d.position = Simd::MulAdd(hydD, lambda * d.invMass, d.position);
			}

			ScatterParticles<F>(bundle.particles[0], a, bundle.count);
			ScatterParticles<F>(bundle.particles[1], b, bundle.count);
			ScatterParticles<F>(bundle.particles[2], c, bundle.count);
			ScatterParticles<F>(bundle.particles[3], d, bundle.count);
		}
	};
}