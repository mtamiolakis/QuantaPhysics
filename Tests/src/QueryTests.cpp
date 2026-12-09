#include <doctest/doctest.h>

#include "TestContext.h"

#include <algorithm>
#include <cmath>
#include <vector>

using namespace Quanta;
using namespace QuantaTests;

TEST_SUITE("Raycasts")
{
	TEST_CASE("A ray down hits the ground")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		ctx.Step();   // the broad phase is up to date after a step

		RaycastResult hit;
		REQUIRE(ctx.world.Raycast(Math::Ray(Vector3(0.0f, 5.0f, 0.0f), Vector3(0.0f, -1.0f, 0.0f), 10.0f), LayerMask::All(), false, hit));
		CHECK(hit.GetCollider() == ground);
		CHECK(hit.distance == doctest::Approx(5.0f).epsilon(1e-4));
		CHECK(std::abs(hit.worldPosition.y) < 1e-4f);
		CHECK(hit.worldNormal.y == doctest::Approx(1.0f));
		CHECK(hit.GetColliderOwnerType() == OwnerType::None);
	}

	TEST_CASE("A ray that points away or is too short misses")
	{
		TestContext ctx;
		ctx.AddGround();
		ctx.Step();

		RaycastResult hit;
		CHECK_FALSE(ctx.world.Raycast(Math::Ray(Vector3(0.0f, 5.0f, 0.0f), Vector3(0.0f, 1.0f, 0.0f), 10.0f), LayerMask::All(), false, hit));
		CHECK_FALSE(ctx.world.Raycast(Math::Ray(Vector3(0.0f, 5.0f, 0.0f), Vector3(0.0f, -1.0f, 0.0f), 4.0f), LayerMask::All(), false, hit));
	}

	TEST_CASE("The layer mask filters what a ray hits")
	{
		TestContext ctx;
		ctx.AddGround(0, 3);
		ctx.Step();

		const Math::Ray down(Vector3(0.0f, 5.0f, 0.0f), Vector3(0.0f, -1.0f, 0.0f), 10.0f);
		RaycastResult hit;
		CHECK_FALSE(ctx.world.Raycast(down, LayerMask::AllExcept(3), false, hit));
		CHECK(ctx.world.Raycast(down, LayerMask::Only(3), false, hit));
	}

	TEST_CASE("Triggers are hit only when asked")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const ColliderHandle trigger = ctx.AddStaticSphere(Vector3(0.0f, 2.0f, 0.0f), 0.5f, 0, true);
		ctx.Step();

		const Math::Ray down(Vector3(0.0f, 5.0f, 0.0f), Vector3(0.0f, -1.0f, 0.0f), 10.0f);
		RaycastResult hit;

		REQUIRE(ctx.world.Raycast(down, LayerMask::All(), false, hit));
		CHECK(hit.GetCollider() == ground);

		REQUIRE(ctx.world.Raycast(down, LayerMask::All(), true, hit));
		CHECK(hit.GetCollider() == trigger);
		CHECK(hit.distance == doctest::Approx(2.5f).epsilon(1e-4));
	}

	TEST_CASE("RaycastAll returns every hit, nearest first")
	{
		TestContext ctx;
		const ColliderHandle near = ctx.AddStaticSphere(Vector3(2.0f, 0.0f, 0.0f), 0.5f);
		const ColliderHandle mid = ctx.AddStaticSphere(Vector3(4.0f, 0.0f, 0.0f), 0.5f);
		const ColliderHandle far = ctx.AddStaticSphere(Vector3(6.0f, 0.0f, 0.0f), 0.5f);
		ctx.Step();

		std::vector<RaycastResult> hits;
		const int count = ctx.world.RaycastAll(Math::Ray(Vector3::Zero(), Vector3(1.0f, 0.0f, 0.0f), 10.0f), LayerMask::All(), false, hits);

		REQUIRE(count == 3);
		CHECK(hits[0].GetCollider() == near);
		CHECK(hits[1].GetCollider() == mid);
		CHECK(hits[2].GetCollider() == far);
		CHECK(hits[0].distance == doctest::Approx(1.5f).epsilon(1e-4));
		CHECK(hits[2].distance == doctest::Approx(5.5f).epsilon(1e-4));
	}

	TEST_CASE("A ray hits a rigidbody and names it as the owner")
	{
		TestContext ctx(0, TestContext::ZeroGravity());
		ctx.AddBox(Vector3(0.0f, 0.0f, 5.0f), Vector3::One());
		ctx.Step();

		RaycastResult hit;
		REQUIRE(ctx.world.Raycast(Math::Ray(Vector3::Zero(), Vector3(0.0f, 0.0f, 1.0f), 10.0f), LayerMask::All(), false, hit));
		CHECK(hit.distance == doctest::Approx(4.5f).epsilon(1e-4));
		CHECK(hit.GetColliderOwnerType() == OwnerType::Rigidbody);
	}
}

TEST_SUITE("Overlaps")
{
	TEST_CASE("OverlapSphere finds the colliders it touches and nothing else")
	{
		TestContext ctx;
		const ColliderHandle a = ctx.AddStaticSphere(Vector3(0.0f, 0.0f, 0.0f), 0.5f);
		const ColliderHandle b = ctx.AddStaticSphere(Vector3(1.5f, 0.0f, 0.0f), 0.5f);
		const ColliderHandle away = ctx.AddStaticSphere(Vector3(10.0f, 0.0f, 0.0f), 0.5f);
		ctx.Step();

		std::vector<ColliderHandle> found;
		const int count = ctx.world.OverlapSphere(Sphere(SphereDescription(1.0f)), At(Vector3(0.75f, 0.0f, 0.0f)), LayerMask::All(), false, found);

		auto has = [&](ColliderHandle c) { return std::find(found.begin(), found.end(), c) != found.end(); };
		CHECK(count == 2);
		CHECK(has(a));
		CHECK(has(b));
		CHECK_FALSE(has(away));
	}
}