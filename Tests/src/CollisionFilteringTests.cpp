#include <doctest/doctest.h>

#include "TestContext.h"

using namespace Quanta;
using namespace QuantaTests;

TEST_SUITE("Collision filtering")
{
	TEST_CASE("Layers collide by default")
	{
		TestContext ctx;
		ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 1.0f, 0.0f), 0.5f, 1.0f, 0, 1);

		ctx.Simulate(1.0f);

		CHECK(ctx.Position(ball).y > 0.4f);
	}

	TEST_CASE("Layers the collision matrix separates pass through each other")
	{
		PhysicsWorldOptions options = PhysicsWorldOptions::Default();
		options.collisionMatrix.Set(0, 1, false);
		TestContext ctx(0, options);
		ctx.AddGround();                                                                       // layer 0
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 1.0f, 0.0f), 0.5f, 1.0f, 0, 1); // layer 1

		ctx.Simulate(1.0f);

		CHECK(ctx.Position(ball).y < -1.0f);
	}

	TEST_CASE("IgnoreCollision lets one pair pass through")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 1.0f, 0.0f), 0.5f);
		ctx.world.IgnoreCollision(ctx.ColliderOf(ball), ground);

		ctx.Simulate(1.0f);

		CHECK(ctx.Position(ball).y < -1.0f);
	}

	TEST_CASE("IgnoreCollision(false) restores the pair")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 1.0f, 0.0f), 0.5f);
		ctx.world.IgnoreCollision(ctx.ColliderOf(ball), ground);
		ctx.world.IgnoreCollision(ctx.ColliderOf(ball), ground, false);

		ctx.Simulate(1.0f);

		CHECK(ctx.Position(ball).y > 0.4f);
	}
}