#include <doctest/doctest.h>

#include "TestContext.h"

#include <cmath>

using namespace Quanta;
using namespace QuantaTests;

TEST_SUITE("Sleeping")
{
	TEST_CASE("A resting box falls asleep")
	{
		TestContext ctx;
		ctx.AddGround();
		const RigidbodyHandle box = ctx.AddBox(Vector3(0.0f, 0.6f, 0.0f), Vector3::One());

		ctx.Simulate(5.0f);

		CHECK(ctx.Body(box).IsSleeping());
	}

	TEST_CASE("With sleeping disabled nothing sleeps")
	{
		PhysicsWorldOptions options = PhysicsWorldOptions::Default();
		options.enableSleeping = false;
		TestContext ctx(0, options);
		ctx.AddGround();
		const RigidbodyHandle box = ctx.AddBox(Vector3(0.0f, 0.6f, 0.0f), Vector3::One());

		ctx.Simulate(5.0f);

		CHECK_FALSE(ctx.Body(box).IsSleeping());
	}

	TEST_CASE("An impulse wakes a sleeping body")
	{
		TestContext ctx;
		ctx.AddGround();
		const RigidbodyHandle box = ctx.AddBox(Vector3(0.0f, 0.6f, 0.0f), Vector3::One());
		ctx.Simulate(5.0f);
		REQUIRE(ctx.Body(box).IsSleeping());

		ctx.Body(box).ApplyLinearImpulse(Vector3(0.0f, 5.0f, 0.0f));
		ctx.Simulate(0.1f);

		CHECK_FALSE(ctx.Body(box).IsSleeping());
		CHECK(ctx.Position(box).y > 0.6f);
	}

	TEST_CASE("Removing the ground wakes the body resting on it")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const RigidbodyHandle box = ctx.AddBox(Vector3(0.0f, 0.6f, 0.0f), Vector3::One());
		ctx.Simulate(5.0f);
		REQUIRE(ctx.Body(box).IsSleeping());

		ctx.world.RemoveCollider(ground);
		ctx.Simulate(0.5f);

		CHECK(ctx.Position(box).y < 0.0f);
	}

	TEST_CASE("A body landing on a sleeping one wakes it and rests on top")
	{
		TestContext ctx;
		ctx.AddGround();
		const RigidbodyHandle box = ctx.AddBox(Vector3(0.0f, 0.6f, 0.0f), Vector3::One());
		ctx.Simulate(5.0f);
		REQUIRE(ctx.Body(box).IsSleeping());

		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 3.0f, 0.0f), 0.5f);
		const bool woke = ctx.SimulateUntil(2.0f, [&] { return !ctx.Body(box).IsSleeping(); });
		ctx.Simulate(3.0f);

		CHECK(woke);
		CHECK(std::abs(ctx.Position(ball).y - 1.5f) < 0.03f);
		CHECK(std::abs(ctx.Position(box).y - 0.5f) < 0.02f);
	}
}