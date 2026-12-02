#include <doctest/doctest.h>

#include "TestContext.h"

#include <algorithm>
#include <vector>

using namespace Quanta;
using namespace QuantaTests;

namespace
{
	bool Contains(const std::vector<ColliderPair>& pairs, ColliderHandle a, ColliderHandle b)
	{
		return std::find(pairs.begin(), pairs.end(), ColliderPair(a, b)) != pairs.end();
	}
}

TEST_SUITE("Events")
{
	TEST_CASE("Landing begins a contact and leaving ends it")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 2.0f, 0.0f), 0.5f);
		const ColliderHandle ballCollider = ctx.ColliderOf(ball);
		ctx.world.GetReference(ballCollider).SetEnableContactEvents(true);

		const bool began = ctx.SimulateUntil(2.0f, [&] { return Contains(ctx.world.GetContactEvents().begin, ballCollider, ground); });
		REQUIRE(began);

		ctx.Body(ball).SetLinearVelocity(Vector3(0.0f, 10.0f, 0.0f));
		const bool ended = ctx.SimulateUntil(1.0f, [&] { return Contains(ctx.world.GetContactEvents().end, ballCollider, ground); });
		CHECK(ended);
	}

	TEST_CASE("A body falling through a trigger enters and leaves it once")
	{
		TestContext ctx;
		const ColliderHandle trigger = ctx.AddStaticBox(At(Vector3(0.0f, 5.0f, 0.0f)), Vector3(4.0f, 2.0f, 4.0f), 0, 0, true);
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 10.0f, 0.0f), 0.5f);
		const ColliderHandle ballCollider = ctx.ColliderOf(ball);

		int begins = 0, ends = 0;
		bool listedWhileInside = false;
		for (int i = 0; i < 120; i++)
		{
			ctx.Step();
			const TriggerEvents& events = ctx.world.GetTriggerEvents();

			for (const TriggerEvent& e : events.begin)
			{
				if (e.trigger != trigger || e.visitor != ballCollider)
					continue;

				begins++;
				const std::vector<ColliderHandle>& overlaps = ctx.world.GetTriggerOverlaps(trigger);
				listedWhileInside = std::find(overlaps.begin(), overlaps.end(), ballCollider) != overlaps.end();
			}

			for (const TriggerEvent& e : events.end)
				if (e.trigger == trigger && e.visitor == ballCollider)
					ends++;
		}

		CHECK(begins == 1);
		CHECK(ends == 1);
		CHECK(listedWhileInside);
		CHECK(ctx.Position(ball).y < 3.0f);   // the trigger didn't stop it
	}
}