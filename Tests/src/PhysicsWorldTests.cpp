#include <doctest/doctest.h>

#include "TestContext.h"

using namespace Quanta;
using namespace QuantaTests;

TEST_SUITE("World")
{
	TEST_CASE("Adding and removing bodies updates the counts and handles")
	{
		TestContext ctx;
		const RigidbodyHandle a = ctx.AddBox(Vector3(0.0f, 5.0f, 0.0f), Vector3::One());
		const RigidbodyHandle b = ctx.AddSphere(Vector3(3.0f, 5.0f, 0.0f), 0.5f);
		CHECK(ctx.world.GetRigidbodyCount() == 2);

		ctx.world.RemoveRigidbody(a);

		CHECK(ctx.world.GetRigidbodyCount() == 1);
		CHECK_FALSE(ctx.world.GetRigidbodyRef(a).IsValid());
		CHECK(ctx.world.GetRigidbodyRef(b).IsValid());
	}

	TEST_CASE("Removing a body removes its colliders")
	{
		TestContext ctx;
		const RigidbodyHandle box = ctx.AddBox(Vector3(0.0f, 5.0f, 0.0f), Vector3::One());
		const ColliderHandle collider = ctx.ColliderOf(box);

		ctx.world.RemoveRigidbody(box);

		CHECK_FALSE(ctx.world.GetColliderRef(collider).IsValid());
	}

	TEST_CASE("A body added after a removal gets its own state")
	{
		TestContext ctx(0, TestContext::ZeroGravity());
		const RigidbodyHandle a = ctx.AddBox(Vector3(0.0f, 5.0f, 0.0f), Vector3::One());
		ctx.Body(a).SetLinearVelocity(Vector3(3.0f, 0.0f, 0.0f));
		ctx.world.RemoveRigidbody(a);

		const RigidbodyHandle c = ctx.AddSphere(Vector3(7.0f, 1.0f, 0.0f), 0.5f);   // may reuse a's slot
		ctx.Step();

		CHECK(ctx.Position(c).x == doctest::Approx(7.0f));
		CHECK(ctx.Velocity(c).Length() == 0.0f);
	}

	TEST_CASE("Clear empties the world and it can be used again")
	{
		TestContext ctx;
		ctx.AddGround();
		for (int i = 0; i < 5; i++)
			ctx.AddBox(Vector3(0.0f, 0.5f + i, 0.0f), Vector3::One());
		ctx.Simulate(0.5f);

		ctx.world.Clear();
		CHECK(ctx.world.GetRigidbodyCount() == 0);
		CHECK(ctx.world.GetJointCount() == 0);

		ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 2.0f, 0.0f), 0.5f);
		ctx.Simulate(3.0f);
		CHECK(std::abs(ctx.Position(ball).y - 0.5f) < 0.02f);
	}

	TEST_CASE("A step with dt 0 changes nothing")
	{
		TestContext ctx;
		ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 2.0f, 0.0f), 0.5f);

		ctx.world.TimeStep(0.0f);

		const Vector3 p = ctx.Position(ball);
		CHECK(std::isfinite(p.y));
		CHECK(p.y == doctest::Approx(2.0f));
		CHECK(ctx.Velocity(ball).Length() == 0.0f);
	}
}
