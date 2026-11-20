#include <doctest/doctest.h>

#include "TestContext.h"

#include <cmath>

using namespace Quanta;
using namespace QuantaTests;

TEST_SUITE("Resting contact")
{
	TEST_CASE("A dropped sphere comes to rest at its radius")
	{
		TestContext ctx;
		ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 2.0f, 0.0f), 0.5f);

		ctx.Simulate(3.0f);

		CHECK(std::abs(ctx.Position(ball).y - 0.5f) < 0.02f);
		CHECK(ctx.Velocity(ball).Length() < 0.01f);
	}

	TEST_CASE("A dropped box lands flat at half its height")
	{
		TestContext ctx;
		ctx.AddGround();
		const RigidbodyHandle box = ctx.AddBox(Vector3(0.0f, 1.5f, 0.0f), Vector3::One());

		ctx.Simulate(3.0f);

		CHECK(std::abs(ctx.Position(box).y - 0.5f) < 0.02f);
		CHECK(std::abs(Quaternion::Dot(ctx.Body(box).GetRotation(), Quaternion::Identity())) > 0.999f);
	}

	TEST_CASE("A stack of boxes stays upright")
	{
		TestContext ctx;
		ctx.AddGround();

		constexpr int kCount = 5;
		RigidbodyHandle boxes[kCount];
		for (int i = 0; i < kCount; i++)
			boxes[i] = ctx.AddBox(Vector3(0.0f, 0.5f + i, 0.0f), Vector3::One());

		ctx.Simulate(5.0f);

		for (int i = 0; i < kCount; i++)
		{
			CAPTURE(i);
			const Vector3 p = ctx.Position(boxes[i]);
			CHECK(std::abs(p.x) < 0.02f);
			CHECK(std::abs(p.z) < 0.02f);
			CHECK(std::abs(p.y - (0.5f + i)) < 0.05f);
		}
	}

	TEST_CASE("A fast ball doesn't tunnel through a thin floor")
	{
		TestContext ctx;
		ctx.AddStaticBox(At(Vector3(0.0f, -0.05f, 0.0f)), Vector3(50.0f, 0.1f, 50.0f));
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 5.0f, 0.0f), 0.25f);

		// 1 m per step: more than the ball and the floor together.
		ctx.Body(ball).SetLinearVelocity(Vector3(0.0f, -60.0f, 0.0f));

		ctx.Simulate(2.0f);

		CHECK(ctx.Position(ball).y > 0.0f);
	}
}