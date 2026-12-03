#include <doctest/doctest.h>

#include "TestContext.h"

#include <algorithm>
#include <cmath>
#include <vector>

using namespace Quanta;
using namespace QuantaTests;

namespace
{
	bool Matches(const ColliderHandle a, const ColliderHandle b, const ColliderHandle x, const ColliderHandle y)
	{
		return (a == x && b == y) || (a == y && b == x);
	}

	// The begin event of the pair in the last step, or nullptr.
	const ContactBeginEvent* FindBegin(const ContactEvents& events, const ColliderHandle a, const ColliderHandle b)
	{
		for (const ContactBeginEvent& e : events.begin)
			if (Matches(e.GetColliderA(), e.GetColliderB(), a, b))
				return &e;

		return nullptr;
	}

	bool HasEnd(const ContactEvents& events, const ColliderHandle a, const ColliderHandle b)
	{
		return std::any_of(events.end.begin(), events.end.end(),
			[&](const ContactEndEvent& e) { return Matches(e.GetColliderA(), e.GetColliderB(), a, b); });
	}

	float TotalNormalImpulse(const ContactInfo& info)
	{
		float total = 0.0f;
		for (int i = 0; i < info.pointCount; i++)
			total += info.points[i].normalImpulse;
		return total;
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

		const bool began = ctx.SimulateUntil(2.0f, [&] { return FindBegin(ctx.world.GetContactEvents(), ballCollider, ground) != nullptr; });
		REQUIRE(began);

		ctx.Body(ball).SetLinearVelocity(Vector3(0.0f, 10.0f, 0.0f));
		const bool ended = ctx.SimulateUntil(1.0f, [&] { return HasEnd(ctx.world.GetContactEvents(), ballCollider, ground); });
		CHECK(ended);
	}

	TEST_CASE("Contact events are off unless a collider enables them")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 2.0f, 0.0f), 0.5f);
		const ColliderHandle ballCollider = ctx.ColliderOf(ball);

		const bool began = ctx.SimulateUntil(2.0f, [&] { return FindBegin(ctx.world.GetContactEvents(), ballCollider, ground) != nullptr; });
		CHECK_FALSE(began);

		// The contact is there to poll even without events.
		ContactInfo info;
		CHECK(ctx.world.GetContact(ballCollider, ground, info));
	}

	TEST_CASE("A begin event reads its contact, lower handle first")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 2.0f, 0.0f), 0.5f);
		const ColliderHandle ballCollider = ctx.ColliderOf(ball);
		ctx.world.GetReference(ballCollider).SetEnableContactEvents(true);

		const ContactBeginEvent* begin = nullptr;
		ctx.SimulateUntil(2.0f, [&] { begin = FindBegin(ctx.world.GetContactEvents(), ballCollider, ground); return begin != nullptr; });
		REQUIRE(begin != nullptr);

		CHECK(begin->GetColliderA() < begin->GetColliderB());
		CHECK(begin->GetOther(ballCollider) == ground);
		CHECK(begin->GetOther(ground) == ballCollider);

		ContactInfo info;
		REQUIRE(begin->GetContact(info));
		REQUIRE(info.pointCount > 0);
		CHECK(info.colliderA == begin->GetColliderA());
		CHECK(info.colliderB == begin->GetColliderB());

		// The landing pushed.
		CHECK(begin->GetTotalNormalImpulse() > 0.0f);
		CHECK(begin->GetTotalNormalImpulse() == doctest::Approx(TotalNormalImpulse(info)));
	}

	TEST_CASE("Polled normals point from the first collider to the second")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 0.6f, 0.0f), 0.5f);
		const ColliderHandle ballCollider = ctx.ColliderOf(ball);

		ctx.Simulate(1.0f);

		ContactInfo fromBall;
		REQUIRE(ctx.world.GetContact(ballCollider, ground, fromBall));
		REQUIRE(fromBall.pointCount > 0);
		CHECK(fromBall.colliderA == ballCollider);
		CHECK(fromBall.points[0].normal.y == doctest::Approx(-1.0f).epsilon(0.01));

		ContactInfo fromGround;
		REQUIRE(ctx.world.GetContact(ground, ballCollider, fromGround));
		CHECK(fromGround.colliderA == ground);
		CHECK(fromGround.points[0].normal.y == doctest::Approx(1.0f).epsilon(0.01));

		// Under the ball, touching.
		CHECK(fromBall.points[0].position.y == doctest::Approx(0.0f).epsilon(0.02));
		CHECK(std::abs(fromBall.points[0].separation) < 0.02f);
	}

	TEST_CASE("Resting impulse is the weight over the step for any substep count")
	{
		for (const int substeps : { 2, 4, 8 })
		{
			CAPTURE(substeps);

			PhysicsWorldOptions options = PhysicsWorldOptions::Default();
			options.solverSubsteps = substeps;

			TestContext ctx(0, options);
			const ColliderHandle ground = ctx.AddGround();
			const float mass = 2.0f;
			const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 0.6f, 0.0f), 0.5f, mass);

			ctx.Simulate(1.0f);

			ContactInfo info;
			REQUIRE(ctx.world.GetContact(ctx.ColliderOf(ball), ground, info));
			CHECK(TotalNormalImpulse(info) == doctest::Approx(mass * options.gravity.Length() * TestContext::kDt).epsilon(0.1));
		}
	}

	TEST_CASE("No contact to poll for colliders apart")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 5.0f, 0.0f), 0.5f);

		ctx.Step();

		ContactInfo info;
		CHECK_FALSE(ctx.world.GetContact(ctx.ColliderOf(ball), ground, info));
		CHECK(info.pointCount == 0);
	}

	TEST_CASE("A begin event of a removed collider has no contact")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 2.0f, 0.0f), 0.5f);
		const ColliderHandle ballCollider = ctx.ColliderOf(ball);
		ctx.world.GetReference(ballCollider).SetEnableContactEvents(true);

		const bool began = ctx.SimulateUntil(2.0f, [&] { return FindBegin(ctx.world.GetContactEvents(), ballCollider, ground) != nullptr; });
		REQUIRE(began);

		// The events stay until the next step, but the contact goes with the body.
		ctx.world.Remove(ball);
		const ContactBeginEvent* begin = FindBegin(ctx.world.GetContactEvents(), ballCollider, ground);
		REQUIRE(begin != nullptr);

		ContactInfo info;
		CHECK_FALSE(begin->GetContact(info));
		CHECK(begin->GetTotalNormalImpulse() == 0.0f);

		// And it ends with the next step's events.
		ctx.Step();
		CHECK(HasEnd(ctx.world.GetContactEvents(), ballCollider, ground));
	}

	TEST_CASE("A sleeping contact can still be read")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 0.6f, 0.0f), 0.5f);

		const bool slept = ctx.SimulateUntil(5.0f, [&] { return ctx.Body(ball).IsSleeping(); });
		REQUIRE(slept);

		ContactInfo info;
		REQUIRE(ctx.world.GetContact(ctx.ColliderOf(ball), ground, info));
		CHECK(info.pointCount > 0);
		CHECK(TotalNormalImpulse(info) > 0.0f);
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
