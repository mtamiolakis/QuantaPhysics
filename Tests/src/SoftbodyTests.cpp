#include <doctest/doctest.h>

#include "TestContext.h"

#include <cmath>

using namespace Quanta;
using namespace QuantaTests;

namespace
{
	// A corner tetrahedron with legs 'size' along x, y and z: 4 particles, 6 edges, 1 volume.
	SoftbodyDescription Tetrahedron(float size, float mass)
	{
		SoftbodyDescription desc;
		const Vector3 corners[4] = { Vector3(0.0f, 0.0f, 0.0f), Vector3(size, 0.0f, 0.0f), Vector3(0.0f, size, 0.0f), Vector3(0.0f, 0.0f, size) };
		for (const Vector3& c : corners)
			desc.particles.push_back({ c, mass / 4.0f });

		const int edges[6][2] = { { 0, 1 }, { 0, 2 }, { 0, 3 }, { 1, 2 }, { 1, 3 }, { 2, 3 } };
		for (const auto& e : edges)
			desc.distanceConstraints.push_back({ e[0], e[1], (corners[e[0]] - corners[e[1]]).Length(), 0 });

		desc.tetrahedronVolumeConstraints.push_back({ 0, 1, 2, 3, Math::TetrahedronVolume(corners[0], corners[1], corners[2], corners[3]), 0 });
		return desc;
	}

	// 'count' particles 'spacing' apart along +x, stiff edges between neighbours, particle 0 pinned.
	SoftbodyDescription PinnedRope(int count, float spacing, float particleMass)
	{
		SoftbodyDescription desc;
		desc.physicsMaterials[0].distanceConstraintCompliance = 0.0f;
		for (int i = 0; i < count; i++)
			desc.particles.push_back({ Vector3(i * spacing, 0.0f, 0.0f), particleMass, i == 0 });
		for (int i = 0; i + 1 < count; i++)
			desc.distanceConstraints.push_back({ i, i + 1, spacing, 0 });
		return desc;
	}

	Vector3 ParticlePosition(TestContext& ctx, SoftbodyHandle body, int index)
	{
		return ctx.world.GetSoftbodyRef(body).GetParticleRef(index).GetPosition();
	}

	Vector3 Centroid(TestContext& ctx, SoftbodyHandle body)
	{
		const SoftbodyRef ref = ctx.world.GetSoftbodyRef(body);
		Vector3 sum = Vector3::Zero();
		for (int i = 0; i < ref.GetParticleCount(); i++)
			sum = sum + ref.GetParticleRef(i).GetPosition();
		return sum * (1.0f / ref.GetParticleCount());
	}

	Quanta::ColliderHandle AddParticleCollider(TestContext& ctx, SoftbodyHandle body, float radius)
	{
		return ctx.world.AddCollider(ColliderDescription(body, ctx.world.AddSoftbodyParticlesShape(SoftbodyParticlesShapeDescription(body, radius))));
	}
}

TEST_SUITE("Softbodies")
{
	TEST_CASE("A free tetrahedron falls like a rigid body and keeps its shape")
	{
		TestContext ctx;
		SoftbodyDescription desc = Tetrahedron(0.5f, 1.0f);
		desc.particleDamping = 0.0f;
		const Vector3 spawn(0.0f, 10.0f, 0.0f);
		const SoftbodyHandle tet = ctx.world.AddSoftbody(desc, At(spawn));

		ctx.Simulate(1.0f);

		// Under 15 m/s (maxParticleVelocity), so nothing is clamped.
		const Vector3 start = spawn + Vector3(0.125f, 0.125f, 0.125f);   // the corners' average
		const Vector3 expected = TestContext::PredictPosition(start, Vector3::Zero(), ctx.world.GetWorldOptions().gravity, 1.0f);
		CHECK(std::abs(Centroid(ctx, tet).y - expected.y) < 0.05f);

		for (const DistanceConstraintDescription& c : desc.distanceConstraints)
		{
			CAPTURE(c.particleAIndex);
			CAPTURE(c.particleBIndex);
			const float length = (ParticlePosition(ctx, tet, c.particleAIndex) - ParticlePosition(ctx, tet, c.particleBIndex)).Length();
			CHECK(std::abs(length - c.restDistance) < 0.005f);
		}
	}

	TEST_CASE("A tetrahedron lands on the ground without passing through and keeps its volume")
	{
		TestContext ctx;
		ctx.AddGround();
		const SoftbodyDescription desc = Tetrahedron(0.5f, 1.0f);
		const SoftbodyHandle tet = ctx.world.AddSoftbody(desc, At(Vector3(0.0f, 1.0f, 0.0f)));
		constexpr float kRadius = 0.05f;
		AddParticleCollider(ctx, tet, kRadius);

		ctx.Simulate(3.0f);

		Vector3 p[4];
		for (int i = 0; i < 4; i++)
		{
			p[i] = ParticlePosition(ctx, tet, i);
			CAPTURE(i);
			CHECK(p[i].y > kRadius - 0.02f);
		}

		const float restVolume = desc.tetrahedronVolumeConstraints[0].restVolume;
		const float volume = Math::TetrahedronVolume(p[0], p[1], p[2], p[3]);
		CHECK(std::abs(volume - restVolume) < 0.1f * std::abs(restVolume));
	}

	TEST_CASE("A resting softbody falls asleep")
	{
		TestContext ctx;
		ctx.AddGround();
		const SoftbodyHandle tet = ctx.world.AddSoftbody(Tetrahedron(0.5f, 1.0f), At(Vector3(0.0f, 0.2f, 0.0f)));
		AddParticleCollider(ctx, tet, 0.05f);

		ctx.Simulate(5.0f);

		CHECK(ctx.world.GetSoftbodyRef(tet).IsSleeping());
	}

	TEST_CASE("A pinned rope swings down, keeps its pin and stays close to its length")
	{
		TestContext ctx;
		constexpr int kCount = 11;
		constexpr float kSpacing = 0.2f;
		const Vector3 pin(0.0f, 5.0f, 0.0f);
		const SoftbodyHandle rope = ctx.world.AddSoftbody(PinnedRope(kCount, kSpacing, 0.05f), At(pin));

		ctx.Simulate(3.0f);

		CHECK((ParticlePosition(ctx, rope, 0) - pin).Length() < 1e-5f);   // inverse mass 0: never moves
		CHECK(ParticlePosition(ctx, rope, kCount - 1).y < 4.0f);          // it swung down

		float length = 0.0f;
		for (int i = 0; i + 1 < kCount; i++)
			length += (ParticlePosition(ctx, rope, i + 1) - ParticlePosition(ctx, rope, i)).Length();

		// One solver pass per substep: a chain stretches a little while it swings.
		const float restLength = (kCount - 1) * kSpacing;
		CHECK(length > 0.95f * restLength);
		CHECK(length < 1.05f * restLength);
	}

	TEST_CASE("A distance joint pins a softbody particle to the world")
	{
		TestContext ctx;
		const Vector3 pin(0.0f, 5.0f, 0.0f);   // where particle 0 spawns
		const SoftbodyHandle tet = ctx.world.AddSoftbody(Tetrahedron(0.5f, 1.0f), At(pin));
		ctx.world.AddDistanceJoint(DistanceJointDescription(tet, 0, pin, 0.0f));

		ctx.Simulate(2.0f);

		CHECK((ParticlePosition(ctx, tet, 0) - pin).Length() < 0.01f);
		CHECK(Centroid(ctx, tet).y < pin.y);   // it hangs below the pin
	}

	TEST_CASE("A ray hits a softbody particle")
	{
		TestContext ctx(0, TestContext::ZeroGravity());
		const SoftbodyHandle tet = ctx.world.AddSoftbody(Tetrahedron(0.5f, 1.0f), At(Vector3::Zero()));
		AddParticleCollider(ctx, tet, 0.1f);
		ctx.Step();

		// Straight down: particle 2 at (0, 0.5, 0) is the first one in the way.
		RaycastResult hit;
		REQUIRE(ctx.world.Raycast(Math::Ray(Vector3(0.0f, 3.0f, 0.0f), Vector3(0.0f, -1.0f, 0.0f), 10.0f), LayerMask::All(), false, hit));
		CHECK(hit.GetColliderOwnerType() == OwnerType::Softbody);
		CHECK(hit.GetFeature() == ShapeFeature::SoftParticle);
		CHECK(hit.GetShapeParticleIndex() == 2);
		CHECK(hit.distance == doctest::Approx(3.0f - 0.5f - 0.1f).epsilon(1e-3));
	}

	TEST_CASE("Removing a softbody removes its colliders and joints")
	{
		TestContext ctx;
		const SoftbodyHandle tet = ctx.world.AddSoftbody(Tetrahedron(0.5f, 1.0f), At(Vector3(0.0f, 5.0f, 0.0f)));
		const ColliderHandle collider = AddParticleCollider(ctx, tet, 0.05f);
		ctx.world.AddDistanceJoint(DistanceJointDescription(tet, 0, Vector3(0.0f, 5.0f, 0.0f), 0.0f));
		ctx.Step();
		REQUIRE(ctx.world.GetSoftbodyCount() == 1);
		REQUIRE(ctx.world.GetJointCount() == 1);

		ctx.world.RemoveSoftbody(tet);
		ctx.Step();

		CHECK(ctx.world.GetSoftbodyCount() == 0);
		CHECK(ctx.world.GetJointCount() == 0);
		CHECK_FALSE(ctx.world.GetColliderRef(collider).IsValid());
		CHECK_FALSE(ctx.world.GetSoftbodyRef(tet).IsValid());
	}
}