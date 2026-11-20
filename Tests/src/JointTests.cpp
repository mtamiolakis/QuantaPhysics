#include <doctest/doctest.h>

#include "TestContext.h"

#include <algorithm>
#include <cmath>

using namespace Quanta;
using namespace QuantaTests;

TEST_SUITE("Joints")
{
	TEST_CASE("A distance joint keeps a swinging body at its length")
	{
		TestContext ctx;
		const RigidbodyHandle bob = ctx.AddSphere(Vector3(2.0f, 5.0f, 0.0f), 0.25f);
		const JointHandle joint = ctx.world.Add(DistanceJointDescription(bob, Vector3::Zero(), Vector3(0.0f, 5.0f, 0.0f), 2.0f));
		const DistanceJointRef ref = ctx.world.GetJointReference<DistanceJointRef>(joint);

		float worst = 0.0f;
		for (int i = 0; i < 180; i++)
		{
			ctx.Step();
			worst = std::max(worst, std::abs(ref.GetDistance() - 2.0f));
		}

		CHECK(worst < 0.02f);
		CHECK(ctx.Position(bob).y < 5.0f);   // it swung
	}

	TEST_CASE("A rope is slack below its length and taut at it")
	{
		TestContext ctx;
		const RigidbodyHandle bob = ctx.AddSphere(Vector3(0.0f, 4.0f, 0.0f), 0.25f);
		DistanceJointDescription desc(bob, Vector3::Zero(), Vector3(0.0f, 5.0f, 0.0f), 3.0f);
		desc.SetRange(0.0f, 3.0f);
		const DistanceJointRef ref = ctx.world.GetJointReference<DistanceJointRef>(ctx.world.Add(desc));

		ctx.Simulate(0.1f);
		CHECK(ctx.Velocity(bob).y < -0.5f);   // falling freely while slack

		ctx.Simulate(3.0f);
		CHECK(std::abs(ref.GetDistance() - 3.0f) < 0.02f);
	}

	TEST_CASE("A ball joint keeps its anchors together")
	{
		TestContext ctx;
		const RigidbodyHandle bob = ctx.AddBox(Vector3(1.0f, 5.0f, 0.0f), Vector3(0.5f, 0.5f, 0.5f));
		const JointHandle joint = ctx.world.Add(BallJointDescription(bob, At(Vector3(-1.0f, 0.0f, 0.0f)), At(Vector3(0.0f, 5.0f, 0.0f))));
		const BallJointRef ref = ctx.world.GetJointReference<BallJointRef>(joint);

		float worst = 0.0f;
		for (int i = 0; i < 180; i++)
		{
			ctx.Step();
			worst = std::max(worst, ref.GetSeparation());
		}

		CHECK(worst < 0.01f);
	}

	TEST_CASE("A fixed joint holds a body against gravity")
	{
		TestContext ctx;
		const Vector3 start(0.0f, 5.0f, 0.0f);
		const RigidbodyHandle box = ctx.AddBox(start, Vector3::One());
		ctx.world.Add(FixedJointDescription(box, Pose::Identity(), At(start)));

		ctx.Simulate(2.0f);

		CHECK((ctx.Position(box) - start).Length() < 0.01f);
		CHECK(std::abs(Quaternion::Dot(ctx.Body(box).GetRotation(), Quaternion::Identity())) > 0.9999f);
	}

	TEST_CASE("A hinge velocity motor spins at its target speed")
	{
		TestContext ctx(0, TestContext::ZeroGravity());
		const RigidbodyHandle box = ctx.AddBox(Vector3::Zero(), Vector3::One());
		HingeJointDescription desc(box, Pose::Identity(), Pose::Identity());
		desc.SetMotorVelocity(2.0f);
		const HingeJointRef ref = ctx.world.GetJointReference<HingeJointRef>(ctx.world.Add(desc));

		ctx.Simulate(1.0f);

		// About the hinge axis (x) only.
		const Vector3 w = ctx.Body(box).GetAngularVelocity();
		CHECK(ref.GetAngularVelocity() == doctest::Approx(2.0f).epsilon(0.01));
		CHECK(std::abs(w.x) == doctest::Approx(2.0f).epsilon(0.01));
		CHECK(std::abs(w.y) < 0.01f);
		CHECK(std::abs(w.z) < 0.01f);
	}

	TEST_CASE("A hinge position motor turns to its target angle")
	{
		TestContext ctx(0, TestContext::ZeroGravity());
		const RigidbodyHandle box = ctx.AddBox(Vector3::Zero(), Vector3::One());
		HingeJointDescription desc(box, Pose::Identity(), Pose::Identity());
		desc.SetMotorPosition(1.0f);
		const HingeJointRef ref = ctx.world.GetJointReference<HingeJointRef>(ctx.world.Add(desc));

		ctx.Simulate(2.0f);

		CHECK(std::abs(ref.GetAngle() - 1.0f) < 0.01f);
	}

	TEST_CASE("Hinge limits stop the swing")
	{
		TestContext ctx;
		// A rod hanging 1 m below its pivot, kicked about the hinge axis (x).
		const Vector3 spawnPos = Vector3(0.0f, 4.0f, 0.0f);
		const RigidbodyHandle rod = ctx.AddBox(spawnPos, Vector3(0.2f, 1.0f, 0.2f));
		HingeJointDescription desc(rod, At(Vector3(0.0f, 1.0f, 0.0f)), At(spawnPos + Vector3(0.0f, 1.0f, 0.0f)));
		desc.SetLimits(-0.5f, 0.5f);
		const HingeJointRef ref = ctx.world.GetJointReference<HingeJointRef>(ctx.world.Add(desc));
		
		// Apply impulse at the bottom of the rod
		ctx.Body(rod).ApplyImpulseAtPoint(Vector3(0.0f, 0.0f, 4.5f), Vector3(0.0f, 3.5f, 0.0f));

		float widest = 0.0f;
		for (int i = 0; i < 180; i++)
		{
			ctx.Step();
			widest = std::max(widest, std::abs(ref.GetAngle()));
		}

		// Note: A rigid limit hit at speed overshoots for a few substeps.
		CHECK(widest > 0.4f);           // it reached the limit
		CHECK(widest < 0.5f + 0.08f);   // and stopped there
	}

	TEST_CASE("Removing a body removes its joints")
	{
		TestContext ctx;
		const RigidbodyHandle box = ctx.AddBox(Vector3(0.0f, 5.0f, 0.0f), Vector3::One());
		const JointHandle joint = ctx.world.Add(BallJointDescription(box, Pose::Identity(), At(Vector3(0.0f, 5.0f, 0.0f))));
		REQUIRE(ctx.world.GetJointCount() == 1);

		ctx.world.Remove(box);

		CHECK(ctx.world.GetJointCount() == 0);
		CHECK_FALSE(ctx.world.GetJointReference<BallJointRef>(joint).IsValid());
	}
}