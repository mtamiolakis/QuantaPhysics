#include <doctest/doctest.h>

#include "TestContext.h"

using namespace QuantaTests;

TEST_CASE("Smoke: an empty world steps")
{
	TestContext ctx;
	ctx.Simulate(0.5f);
	CHECK(true);
}

TEST_CASE("Smoke: a body falls")
{
	TestContext ctx;
	const Quanta::RigidbodyHandle ball = ctx.AddSphere(Quanta::Math::Vector3(0.0f, 10.0f, 0.0f), 0.5f);
	ctx.Simulate(0.5f);
	CHECK(ctx.Position(ball).y < 10.0f);
}