#include <doctest/doctest.h>

#include <Quanta/Solver/ConstraintSolvers.h>
#include <Quanta/Solver/Wide/Soft/DistanceConstraintTraits.h>
#include <Quanta/Solver/Wide/Soft/TetrahedronVolumeConstraintTraits.h>
#include <Quanta/Math/Geometry.h>

#include <cmath>
#include <vector>

using namespace Quanta;
using Math::Vector3;

namespace
{
	constexpr float kInvDtSqr = 240.0f * 240.0f;   // 4 substeps at 60 Hz

	// Same positions (up to rounding: FMA and operation order differ), same inverse masses, nothing NaN.
	void CheckSameParticles(const std::vector<Particle>& wide, const std::vector<Particle>& scalar)
	{
		REQUIRE(wide.size() == scalar.size());
		for (size_t i = 0; i < wide.size(); i++)
		{
			CAPTURE(i);
			CHECK(std::isfinite(wide[i].pos.x));
			CHECK(std::isfinite(wide[i].pos.y));
			CHECK(std::isfinite(wide[i].pos.z));
			CHECK(std::abs(wide[i].pos.x - scalar[i].pos.x) < 1e-4f);
			CHECK(std::abs(wide[i].pos.y - scalar[i].pos.y) < 1e-4f);
			CHECK(std::abs(wide[i].pos.z - scalar[i].pos.z) < 1e-4f);
			CHECK(wide[i].invMass == scalar[i].invMass);
		}
	}

	// Padding lanes read the dummy particle but must never write it.
	void CheckDummyUntouched()
	{
		const Particle* dummy = DummyParticle();
		CHECK(dummy->pos.x == 0.0f);
		CHECK(dummy->pos.y == 0.0f);
		CHECK(dummy->pos.z == 0.0f);
		CHECK(dummy->invMass == 0.0f);
	}

	template <typename F>
	void CheckDistanceConstraints()
	{
		using Traits = SolverConstraintTraits<DistanceConstraint>;
		constexpr int N = Simd::kLanes<F>;
		const int used = N - 1;   // the last lane stays padding

		std::vector<Particle> scalar;
		std::vector<DistanceConstraint> constraints;
		for (int lane = 0; lane < used; lane++)
		{
			Particle a = { Vector3(0.3f * lane, 0.1f, -0.2f * lane), 1.0f + 0.25f * lane };
			Particle b = { Vector3(0.3f * lane + 0.5f, 0.4f, 0.1f), 2.0f - 0.1f * lane };

			if (lane == 1)   // both pinned: nothing can move
			{
				a.invMass = 0.0f;
				b.invMass = 0.0f;
			}
			if (lane == 2)   // both at one point: no direction to push along
				b.pos = a.pos;

			scalar.push_back(a);
			scalar.push_back(b);
			constraints.push_back({ (uint32_t)(2 * lane), (uint32_t)(2 * lane + 1), 0.3f + 0.05f * lane, lane % 2 == 0 ? 0.0f : 0.001f });
		}

		// Filled before taking pointers into it, so it never reallocates under the bundle.
		std::vector<Particle> wide = scalar;

		Traits::Bundle<N> bundle;
		for (const DistanceConstraint& c : constraints)
		{
			ConstraintSolvers::SolveDistanceConstraint(scalar[c.a], scalar[c.b], c.restDistance, c.compliance, kInvDtSqr);

			Particle* particles[2] = { &wide[c.a], &wide[c.b] };
			bundle.Add(particles, c);
		}
		Traits::Solve<F>(bundle, SolverContext{ kInvDtSqr });

		CheckSameParticles(wide, scalar);
		CheckDummyUntouched();
	}

	template <typename F>
	void CheckTetrahedronVolumeConstraints()
	{
		using Traits = SolverConstraintTraits<TetrahedronVolumeConstraint>;
		constexpr int N = Simd::kLanes<F>;
		const int used = N - 1;   // the last lane stays padding

		std::vector<Particle> scalar;
		std::vector<TetrahedronVolumeConstraint> constraints;
		for (int lane = 0; lane < used; lane++)
		{
			// A slightly skewed tetrahedron per lane, away from the others.
			const Vector3 origin(2.0f * lane, 0.0f, 0.0f);
			Vector3 corners[4] = {
				origin,
				origin + Vector3(1.0f, 0.1f, 0.0f),
				origin + Vector3(0.0f, 1.0f, 0.2f),
				origin + Vector3(0.1f, 0.0f, 1.0f) };

			if (lane == 2)   // flattened to one point: every gradient is zero
				for (Vector3& corner : corners)
					corner = origin;

			const uint32_t first = (uint32_t)scalar.size();
			for (int k = 0; k < 4; k++)
				scalar.push_back({ corners[k], lane == 1 ? 0.0f : 1.0f + 0.2f * k });   // lane 1: all pinned

			// Rest volume 30% larger than now, so there's something to correct.
			const float restVolume6 = 6.0f * 1.3f * Math::TetrahedronVolume(corners[0], corners[1], corners[2], corners[3]);
			constraints.push_back({ first, first + 1, first + 2, first + 3, restVolume6, lane % 2 == 0 ? 0.0f : 0.036f });
		}

		std::vector<Particle> wide = scalar;

		Traits::Bundle<N> bundle;
		for (const TetrahedronVolumeConstraint& c : constraints)
		{
			ConstraintSolvers::SolveTetrahedronVolumeConstraint(scalar[c.a], scalar[c.b], scalar[c.c], scalar[c.d], c.restVolume6, c.compliance, kInvDtSqr);

			Particle* particles[4] = { &wide[c.a], &wide[c.b], &wide[c.c], &wide[c.d] };
			bundle.Add(particles, c);
		}
		Traits::Solve<F>(bundle, SolverContext{ kInvDtSqr });

		CheckSameParticles(wide, scalar);
		CheckDummyUntouched();
	}
}

TEST_SUITE("Wide constraints")
{
	TEST_CASE("Distance constraints, 4 lanes: same as the scalar solve") { CheckDistanceConstraints<Simd::Float4>(); }
	TEST_CASE("Tetrahedron volume constraints, 4 lanes: same as the scalar solve") { CheckTetrahedronVolumeConstraints<Simd::Float4>(); }

#if defined(__AVX2__)
	TEST_CASE("Distance constraints, 8 lanes: same as the scalar solve") { CheckDistanceConstraints<Simd::Float8>(); }
	TEST_CASE("Tetrahedron volume constraints, 8 lanes: same as the scalar solve") { CheckTetrahedronVolumeConstraints<Simd::Float8>(); }
#endif

#if defined(__AVX512F__)
	TEST_CASE("Distance constraints, 16 lanes: same as the scalar solve") { CheckDistanceConstraints<Simd::Float16>(); }
	TEST_CASE("Tetrahedron volume constraints, 16 lanes: same as the scalar solve") { CheckTetrahedronVolumeConstraints<Simd::Float16>(); }
#endif
}