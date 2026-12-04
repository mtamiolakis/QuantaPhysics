#include <doctest/doctest.h>

#include "TestContext.h"

#include <cmath>

using namespace Quanta;
using namespace QuantaTests;

TEST_SUITE("Rigidbody motion")
{
	TEST_CASE("Without gravity a body keeps its velocity")
	{
		TestContext ctx(0, TestContext::ZeroGravity());
		const RigidbodyHandle ball = ctx.AddSphere(Vector3::Zero(), 0.5f);
		ctx.Body(ball).SetLinearVelocity(Vector3(1.0f, 2.0f, -3.0f));

		ctx.Simulate(2.0f);

		const Vector3 p = ctx.Position(ball);
		CHECK(p.x == doctest::Approx(2.0f).epsilon(1e-3));
		CHECK(p.y == doctest::Approx(4.0f).epsilon(1e-3));
		CHECK(p.z == doctest::Approx(-6.0f).epsilon(1e-3));
	}

	TEST_CASE("A falling body follows the ballistic path")
	{
		TestContext ctx;
		const Vector3 start(0.0f, 10.0f, 0.0f);
		const RigidbodyHandle ball = ctx.AddSphere(start, 0.5f);

		ctx.Simulate(1.0f);

		const Vector3 gravity = ctx.world.GetWorldOptions().gravity;
		const Vector3 expected = TestContext::PredictPosition(start, Vector3::Zero(), gravity, 1.0f);

		// XPBD derives velocity from position differences: float rounding at this height adds about 0.1–1% noise.
		CHECK(ctx.Velocity(ball).y == doctest::Approx(gravity.y).epsilon(0.01));
		CHECK(std::abs(ctx.Position(ball).y - expected.y) < 0.05f);
		CHECK(ctx.Position(ball).x == 0.0f);
	}

	TEST_CASE("Gravity scale 0 keeps a body in place")
	{
		TestContext ctx;
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 5.0f, 0.0f), 0.5f);
		ctx.Body(ball).SetGravityScale(0.0f);

		ctx.Simulate(1.0f);

		CHECK(ctx.Position(ball).y == doctest::Approx(5.0f));
	}

	TEST_CASE("Gravity scale 2 doubles the fall speed")
	{
		TestContext ctx;
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 50.0f, 0.0f), 0.5f);
		ctx.Body(ball).SetGravityScale(2.0f);

		ctx.Simulate(1.0f);

		// XPBD derives velocity from position differences: float rounding at this height adds about 0.1–1% noise.
		CHECK(ctx.Velocity(ball).y == doctest::Approx(2.0f * ctx.world.GetWorldOptions().gravity.y).epsilon(0.01));
	}

	TEST_CASE("A kinematic body ignores gravity and moves with its velocity")
	{
		TestContext ctx;
		const RigidbodyHandle body = ctx.AddBox(Vector3(0.0f, 5.0f, 0.0f), Vector3::One());
		ctx.Body(body).SetIsKinematic(true);
		ctx.Body(body).SetLinearVelocity(Vector3(1.0f, 0.0f, 0.0f));

		ctx.Simulate(1.0f);

		CHECK(ctx.Position(body).x == doctest::Approx(1.0f).epsilon(1e-3));
		CHECK(ctx.Position(body).y == doctest::Approx(5.0f));
	}

	TEST_CASE("A linear impulse changes the velocity by impulse / mass")
	{
		TestContext ctx(0, TestContext::ZeroGravity());
		const RigidbodyHandle ball = ctx.AddSphere(Vector3::Zero(), 0.5f, 2.0f);

		ctx.Body(ball).ApplyLinearImpulse(Vector3(4.0f, 0.0f, 0.0f));

		CHECK(ctx.Velocity(ball).x == doctest::Approx(2.0f));
	}

	TEST_CASE("An off-center impulse also spins the body")
	{
		TestContext ctx(0, TestContext::ZeroGravity());
		const RigidbodyHandle ball = ctx.AddSphere(Vector3::Zero(), 0.5f);

		// +x at the top: torque r x J = (0, 0.5, 0) x (1, 0, 0) points along -z.
		ctx.Body(ball).ApplyImpulseAtPoint(Vector3(1.0f, 0.0f, 0.0f), Vector3(0.0f, 0.5f, 0.0f));

		CHECK(ctx.Velocity(ball).x == doctest::Approx(1.0f));
		CHECK(ctx.Body(ball).GetAngularVelocity().z < 0.0f);
	}

	TEST_CASE("A spinning sphere keeps spinning without angular damping")
	{
		TestContext ctx(0, TestContext::ZeroGravity());
		const RigidbodyHandle ball = ctx.AddSphere(Vector3::Zero(), 0.5f);
		ctx.Body(ball).SetAngularDamping(0.0f);
		ctx.Body(ball).SetAngularVelocity(Vector3(0.0f, 5.0f, 0.0f));

		ctx.Simulate(2.0f);

		CHECK(ctx.Body(ball).GetAngularVelocity().y == doctest::Approx(5.0f).epsilon(1e-3));
		CHECK(ctx.Position(ball).Length() < 1e-4f);
	}
}