#include <doctest/doctest.h>

#include <Quanta/Solver/ConstraintSolvers.h>
#include <Quanta/Solver/Wide/SolverConstraintCollection.h>
#include <Quanta/Math/Geometry.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <random>
#include <set>
#include <string>
#include <vector>

using namespace Quanta;
using Math::Vector3;

namespace
{
	constexpr float kInvDtSqr = 240.0f * 240.0f;

	// What a constraint should look like in the type set.
	struct ExpectedConstraint
	{
		uint32_t colour;
		float restDistance;
		float compliance;
		Particle* a;
		Particle* b;
	};

	using ExpectedConstraints = std::map<uint32_t, ExpectedConstraint>;

	DistanceConstraint MakeConstraint(const float restDistance, const float compliance)
	{
		return { 0u, 0u, restDistance, compliance };   // The type set takes particles as pointers, so a and b aren't read
	}

	// Adds a constraint to both the type set and the expected list.
	template <int W>
	uint32_t AddConstraint(SolverConstraintTypeSet<DistanceConstraint, W>& set, ExpectedConstraints& expected,
		const uint32_t colour, Particle* a, Particle* b, const float restDistance)
	{
		Particle* particles[2] = { a, b };
		const float compliance = restDistance + 0.5f;
		const uint32_t id = set.Add(colour, particles, MakeConstraint(restDistance, compliance));
		expected[id] = { colour, restDistance, compliance, a, b };
		return id;
	}

	// Checks every invariant of the type set. Returns what's wrong, or an empty string.
	template <int W>
	std::string FindProblem(const SolverConstraintTypeSet<DistanceConstraint, W>& set, const ExpectedConstraints& expected)
	{
		if (set.ConstraintCount() != expected.size())
			return "wrong constraint count";

		// Each id is where its location says, holding its own data.
		std::set<uint64_t> usedLanes;
		for (const auto& [id, constraint] : expected)
		{
			if (!set.IsUsed(id))
				return "a live id isn't used: " + std::to_string(id);

			const SolverConstraintLocation& location = set.GetLocation(id);
			if (location.colour != constraint.colour)
				return "wrong colour for id " + std::to_string(id);
			if (location.bundle >= set.BundleCount(location.colour))
				return "bundle out of range for id " + std::to_string(id);

			const auto& bundle = set.GetBundle(location.colour, location.bundle);
			if ((int)location.lane >= bundle.count)
				return "lane out of range for id " + std::to_string(id);
			if (bundle.data.restDistance[location.lane] != constraint.restDistance
				|| bundle.data.compliance[location.lane] != constraint.compliance)
				return "wrong values for id " + std::to_string(id);
			if (bundle.particles[0][location.lane] != constraint.a || bundle.particles[1][location.lane] != constraint.b)
				return "wrong particles for id " + std::to_string(id);

			const uint64_t key = ((uint64_t)location.colour << 48) | ((uint64_t)location.bundle << 8) | location.lane;
			if (!usedLanes.insert(key).second)
				return "two ids share a lane";
		}

		// Every colour is dense, and unused lanes are padding.
		size_t lanes = 0;
		for (uint32_t colour = 0; colour <= SolverColours::kSerial; colour++)
		{
			const uint32_t bundles = set.BundleCount(colour);
			for (uint32_t b = 0; b < bundles; b++)
			{
				const auto& bundle = set.GetBundle(colour, b);
				lanes += bundle.count;

				if (b + 1 < bundles && !bundle.IsFull())
					return "a bundle before the last isn't full";
				if (bundle.IsEmpty())
					return "an empty bundle was kept";

				for (int lane = bundle.count; lane < W; lane++)
					if (bundle.particles[0][lane] != DummyParticle() || bundle.particles[1][lane] != DummyParticle()
						|| bundle.data.compliance[lane] != 1.0f)
						return "a padding lane isn't padded";
			}
		}

		return lanes == expected.size() ? std::string() : "wrong number of used lanes";
	}

	template <int W>
	void CheckConsistent(const SolverConstraintTypeSet<DistanceConstraint, W>& set, const ExpectedConstraints& expected)
	{
		const std::string problem = FindProblem<W>(set, expected);
		INFO(problem);
		REQUIRE(problem.empty());
	}

	template <int W>
	void CheckAddOpensBundles()
	{
		SolverConstraintTypeSet<DistanceConstraint, W> set;
		ExpectedConstraints expected;
		std::vector<Particle> particles(2 * (W + 1), Particle{ Vector3::Zero(), 1.0f });

		for (int i = 0; i < W; i++)
			AddConstraint<W>(set, expected, 3, &particles[2 * i], &particles[2 * i + 1], 1.0f + i);

		CHECK(set.BundleCount(3) == 1);
		CHECK(set.GetBundle(3, 0).IsFull());

		AddConstraint<W>(set, expected, 3, &particles[2 * W], &particles[2 * W + 1], 100.0f);

		CHECK(set.BundleCount(3) == 2);
		CHECK(set.GetBundle(3, 1).count == 1);
		CheckConsistent<W>(set, expected);
	}

	template <int W>
	void CheckRemoveKeepsColourDense()
	{
		SolverConstraintTypeSet<DistanceConstraint, W> set;
		ExpectedConstraints expected;
		std::vector<Particle> particles(2 * (2 * W + 1), Particle{ Vector3::Zero(), 1.0f });

		// Two full bundles and one constraint in a third.
		std::vector<uint32_t> ids;
		for (int i = 0; i < 2 * W + 1; i++)
			ids.push_back(AddConstraint<W>(set, expected, 0, &particles[2 * i], &particles[2 * i + 1], 1.0f + i));

		// From the first bundle: the colour's last constraint must fill it, and the third bundle disappears.
		set.Remove(ids[1]);
		expected.erase(ids[1]);

		CHECK_FALSE(set.IsUsed(ids[1]));
		CHECK(set.BundleCount(0) == 2);
		CheckConsistent<W>(set, expected);

		// The last lane of the last bundle: nothing else moves.
		const SolverConstraintLocation before = set.GetLocation(ids[0]);
		set.Remove(ids[2 * W - 1]);
		expected.erase(ids[2 * W - 1]);

		CHECK(set.GetLocation(ids[0]).bundle == before.bundle);
		CHECK(set.GetLocation(ids[0]).lane == before.lane);
		CheckConsistent<W>(set, expected);

		// Everything: no bundles left, and the ids are free.
		for (const uint32_t id : ids)
			if (set.IsUsed(id))
				set.Remove(id);

		expected.clear();
		CHECK(set.BundleCount(0) == 0);
		CheckConsistent<W>(set, expected);
	}

	template <int W>
	void CheckUpdateOnlyChangesItsLane()
	{
		SolverConstraintTypeSet<DistanceConstraint, W> set;
		ExpectedConstraints expected;
		std::vector<Particle> particles(2 * W + 2, Particle{ Vector3::Zero(), 1.0f });

		std::vector<uint32_t> ids;
		for (int i = 0; i < W; i++)
			ids.push_back(AddConstraint<W>(set, expected, 1, &particles[2 * i], &particles[2 * i + 1], 1.0f + i));

		Particle* moved[2] = { &particles[2 * W], &particles[2 * W + 1] };
		set.Update(ids[W / 2], moved, MakeConstraint(50.0f, 60.0f));
		expected[ids[W / 2]] = { 1, 50.0f, 60.0f, moved[0], moved[1] };

		CheckConsistent<W>(set, expected);
	}

	// A fixed-seed sequence of adds, removes and updates across colours and the serial bucket.
	template <int W>
	void CheckRandomOperations()
	{
		SolverConstraintTypeSet<DistanceConstraint, W> set;
		ExpectedConstraints expected;
		std::vector<Particle> particles(64, Particle{ Vector3::Zero(), 1.0f });
		std::vector<uint32_t> live;

		std::mt19937 random(12345u);
		auto pick = [&](const uint32_t count) { return (uint32_t)(random() % count); };
		auto anyParticle = [&]() { return &particles[pick((uint32_t)particles.size())]; };

		float nextValue = 1.0f;   // Every constraint gets its own value, so a mix-up can't go unnoticed
		for (int step = 0; step < 4000; step++)
		{
			const uint32_t operation = pick(100);

			if (live.empty() || operation < 55)
			{
				const uint32_t colour = pick(5) == 0 ? SolverColours::kSerial : pick(6);
				live.push_back(AddConstraint<W>(set, expected, colour, anyParticle(), anyParticle(), nextValue));
				nextValue += 1.0f;
			}
			else if (operation < 90)
			{
				const uint32_t index = pick((uint32_t)live.size());
				const uint32_t id = live[index];
				set.Remove(id);
				expected.erase(id);
				REQUIRE_FALSE(set.IsUsed(id));

				live[index] = live.back();
				live.pop_back();
			}
			else
			{
				const uint32_t id = live[pick((uint32_t)live.size())];
				Particle* updated[2] = { anyParticle(), anyParticle() };
				const float compliance = nextValue + 0.5f;
				set.Update(id, updated, MakeConstraint(nextValue, compliance));
				expected[id] = { expected[id].colour, nextValue, compliance, updated[0], updated[1] };
				nextValue += 1.0f;
			}

			if (step % 8 == 0)
				CheckConsistent<W>(set, expected);
		}

		CheckConsistent<W>(set, expected);

		set.Clear();
		expected.clear();
		CheckConsistent<W>(set, expected);
	}

	template <int W>
	void CheckTypeSet()
	{
		CheckAddOpensBundles<W>();
		CheckRemoveKeepsColourDense<W>();
		CheckUpdateOnlyChangesItsLane<W>();
		CheckRandomOperations<W>();
	}

	// One colour holding both types, each constraint on its own particles.
	struct CollectionScene
	{
		std::vector<Particle> particles;
		std::vector<DistanceConstraint> distances;
		std::vector<TetrahedronVolumeConstraint> volumes;

		CollectionScene(const int distanceCount, const int volumeCount)
		{
			for (int i = 0; i < distanceCount; i++)
			{
				const uint32_t first = (uint32_t)particles.size();
				particles.push_back({ Vector3(3.0f * i, 0.0f, 0.0f), 1.0f });
				particles.push_back({ Vector3(3.0f * i + 0.7f, 0.1f, 0.0f), 2.0f });
				distances.push_back({ first, first + 1, 0.5f, 0.0f });
			}

			for (int i = 0; i < volumeCount; i++)
			{
				const Vector3 origin(3.0f * i, 5.0f, 0.0f);
				const Vector3 corners[4] = { origin, origin + Vector3(1.0f, 0.1f, 0.0f), origin + Vector3(0.0f, 1.0f, 0.2f), origin + Vector3(0.1f, 0.0f, 1.0f) };

				const uint32_t first = (uint32_t)particles.size();
				for (const Vector3& corner : corners)
					particles.push_back({ corner, 1.0f });

				const float restVolume6 = 6.0f * 1.2f * Math::TetrahedronVolume(corners[0], corners[1], corners[2], corners[3]);
				volumes.push_back({ first, first + 1, first + 2, first + 3, restVolume6, 0.0f });
			}
		}

		void Fill(SolverConstraintCollection& collection)
		{
			for (const DistanceConstraint& c : distances)
			{
				Particle* lane[2] = { &particles[c.a], &particles[c.b] };
				collection.GetTypeSet<DistanceConstraint>().Add(0u, lane, c);
			}

			for (const TetrahedronVolumeConstraint& c : volumes)
			{
				Particle* lane[4] = { &particles[c.a], &particles[c.b], &particles[c.c], &particles[c.d] };
				collection.GetTypeSet<TetrahedronVolumeConstraint>().Add(0u, lane, c);
			}
		}
	};
}

TEST_SUITE("Solver constraint storage")
{
	TEST_CASE("Type set with 4 lanes keeps every location correct") { CheckTypeSet<4>(); }
	TEST_CASE("Type set with 8 lanes keeps every location correct") { CheckTypeSet<8>(); }
	TEST_CASE("Type set with 16 lanes keeps every location correct") { CheckTypeSet<16>(); }

	TEST_CASE("The collection solves a colour split into ranges like the scalar solve")
	{
		const int distanceCount = 3 * Simd::kWidth + 1;
		const int volumeCount = 2 * Simd::kWidth + 1;

		CollectionScene wide(distanceCount, volumeCount);
		CollectionScene scalar(distanceCount, volumeCount);

		SolverConstraintCollection collection;
		wide.Fill(collection);

		const uint32_t bundles = collection.BundleCount(0);
		CHECK(bundles == 7);   // 4 distance bundles, 3 volume bundles
		CHECK(collection.ConstraintCount() == (uint32_t)(distanceCount + volumeCount));

		// Two bundles at a time, so some ranges cross from one type into the next.
		const PhysicsWorldOptions options = PhysicsWorldOptions::Default();
		for (uint32_t begin = 0; begin < bundles; begin += 2)
			collection.SolveRange<Simd::FloatW>(0u, begin, std::min(begin + 2, bundles), options, SolverContext{ kInvDtSqr });

		for (const DistanceConstraint& c : scalar.distances)
			ConstraintSolvers::SolveDistanceConstraint(scalar.particles[c.a], scalar.particles[c.b], c.restDistance, c.compliance, kInvDtSqr);
		for (const TetrahedronVolumeConstraint& c : scalar.volumes)
			ConstraintSolvers::SolveTetrahedronVolumeConstraint(scalar.particles[c.a], scalar.particles[c.b], scalar.particles[c.c], scalar.particles[c.d], c.restVolume6, c.compliance, kInvDtSqr);

		for (size_t i = 0; i < wide.particles.size(); i++)
		{
			CAPTURE(i);
			CHECK(std::abs(wide.particles[i].pos.x - scalar.particles[i].pos.x) < 1e-4f);
			CHECK(std::abs(wide.particles[i].pos.y - scalar.particles[i].pos.y) < 1e-4f);
			CHECK(std::abs(wide.particles[i].pos.z - scalar.particles[i].pos.z) < 1e-4f);
		}
	}

	TEST_CASE("The collection skips constraint types switched off in the options")
	{
		const int distanceCount = Simd::kWidth + 1;
		const int volumeCount = Simd::kWidth + 1;

		CollectionScene scene(distanceCount, volumeCount);
		const std::vector<Particle> before = scene.particles;

		SolverConstraintCollection collection;
		scene.Fill(collection);

		PhysicsWorldOptions options = PhysicsWorldOptions::Default();
		options.solveDistanceConstraints = false;
		collection.SolveRange<Simd::FloatW>(0u, 0u, collection.BundleCount(0), options, SolverContext{ kInvDtSqr });

		// Distance particles come first in the list: untouched. The volume solve still moved its own.
		for (int i = 0; i < 2 * distanceCount; i++)
		{
			CAPTURE(i);
			CHECK(scene.particles[i].pos.x == before[i].pos.x);
			CHECK(scene.particles[i].pos.y == before[i].pos.y);
			CHECK(scene.particles[i].pos.z == before[i].pos.z);
		}

		bool volumeMoved = false;
		for (size_t i = 2 * distanceCount; i < scene.particles.size(); i++)
			volumeMoved = volumeMoved || scene.particles[i].pos.x != before[i].pos.x;

		CHECK(volumeMoved);
	}
}