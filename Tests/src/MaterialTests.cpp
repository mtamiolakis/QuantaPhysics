#include <doctest/doctest.h>

#include "TestContext.h"

#include <algorithm>

using namespace Quanta;
using namespace QuantaTests;

namespace
{
	// A box on a 20° slope, both with 'friction'. Returns how far the box moved in 1.5 s.
	float SlideDistance(float friction)
	{
		TestContext ctx;
		const SurfaceMaterialHandle material = ctx.world.AddSurfaceMaterial(SurfaceMaterialDescription(friction, friction, 0.0f, 0.0f));

		const Quaternion tilt = Quaternion::FromEulerDegrees(0.0f, 0.0f, 20.0f);
		ctx.AddStaticBox(At(Vector3::Zero(), tilt), Vector3(20.0f, 1.0f, 20.0f), material);

		// On the slope's top face: half the slope's thickness plus half the box, along its normal.
		const Vector3 start = tilt.Rotate(Vector3(0.0f, 1.0f, 0.0f)) * 1.0f;
		const RigidbodyHandle box = ctx.AddBox(start, Vector3::One(), 1.0f, material);
		ctx.Body(box).SetRotation(tilt);

		ctx.Simulate(1.5f);
		return (ctx.Position(box) - start).Length();
	}

	// Drops a ball from 3 m on ground of the same restitution. Returns its highest point after it first lands.
	float BounceHeight(float restitution)
	{
		TestContext ctx;
		const SurfaceMaterialHandle material = ctx.world.AddSurfaceMaterial(SurfaceMaterialDescription(0.5f, 0.5f, restitution, 0.0f));
		ctx.AddGround(material);
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 3.0f, 0.0f), 0.5f, 1.0f, material);

		bool landed = false;
		float peak = 0.0f;
		for (int i = 0; i < 180; i++)
		{
			ctx.Step();
			const float y = ctx.Position(ball).y;
			if (!landed)
				landed = y < 0.6f;
			else
				peak = std::max(peak, y);
		}
		return peak;
	}
}

TEST_SUITE("Materials")
{
	TEST_CASE("Without friction a box slides down a 20 degree slope")
	{
		// g sin(20°) = 3.4 m/s²: about 3.8 m in 1.5 s.
		CHECK(SlideDistance(0.0f) > 2.0f);
	}

	TEST_CASE("With friction above tan(20 degrees) a box stays on the slope")
	{
		CHECK(SlideDistance(1.0f) < 0.05f);
	}

	TEST_CASE("Restitution 0 doesn't bounce")
	{
		CHECK(BounceHeight(0.0f) < 0.6f);
	}

	TEST_CASE("Restitution 1 bounces back up most of the way")
	{
		// Dropped 2.5 m (from the ball's bottom): it should get back more than half of it.
		CHECK(BounceHeight(1.0f) > 0.5f + 1.25f);
	}
}