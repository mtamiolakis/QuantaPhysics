#include <doctest/doctest.h>

#include "TestContext.h"

#include <cmath>
#include <vector>

using namespace Quanta;
using namespace QuantaTests;

namespace
{
	// 20 boxes dropped in a loose pile. Returns where they are after 3 s.
	std::vector<Vector3> RunPile(int workerCount)
	{
		TestContext ctx(workerCount);
		ctx.AddGround();

		std::vector<RigidbodyHandle> boxes;
		for (int i = 0; i < 20; i++)
		{
			const RigidbodyHandle box = ctx.AddBox(Vector3((i % 3) * 1.05f - 1.05f, 0.5f + (i / 3) * 1.1f, (i % 2) * 0.3f), Vector3::One());
			ctx.Body(box).SetRotation(Quaternion::FromEulerDegrees(0.0f, i * 17.0f, 0.0f));
			boxes.push_back(box);
		}

		ctx.Simulate(3.0f);

		std::vector<Vector3> positions;
		for (const RigidbodyHandle box : boxes)
			positions.push_back(ctx.Position(box));
		return positions;
	}

	void CheckIdentical(const std::vector<Vector3>& a, const std::vector<Vector3>& b)
	{
		REQUIRE(a.size() == b.size());
		for (size_t i = 0; i < a.size(); i++)
		{
			CAPTURE(i);
			CHECK(a[i].x == b[i].x);
			CHECK(a[i].y == b[i].y);
			CHECK(a[i].z == b[i].z);
		}
	}
}

TEST_SUITE("Determinism")
{
	TEST_CASE("The same scene on one thread gives identical results")
	{
		CheckIdentical(RunPile(1), RunPile(1));
	}

	// may_fail: reported, but doesn't fail the run. Remove it once multithreaded runs are deterministic.
	TEST_CASE("The same scene on many threads gives identical results" * doctest::may_fail())
	{
		CheckIdentical(RunPile(0), RunPile(0));
	}
}