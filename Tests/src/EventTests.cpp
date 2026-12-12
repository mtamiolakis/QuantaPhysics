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

	// The points of their contact now, normals from a to b.
	std::vector<ContactPointInfo> Points(const PhysicsWorld& world, const ColliderHandle a, const ColliderHandle b)
	{
		std::vector<ContactPointInfo> points(world.GetContactPointCount(a, b));
		points.resize(world.GetContactPoints(a, b, points.data(), (int)points.size()));
		return points;
	}

	std::vector<ContactPointInfo> Points(const ContactBeginEvent& e)
	{
		std::vector<ContactPointInfo> points(e.GetContactPointCount());
		points.resize(e.GetContactPoints(points.data(), (int)points.size()));
		return points;
	}

	float TotalNormalImpulse(const std::vector<ContactPointInfo>& points)
	{
		float total = 0.0f;
		for (const ContactPointInfo& p : points)
			total += p.normalImpulse;
		return total;
	}

	// A corner tetrahedron with legs 'size' along x, y and z: three particles on its base, one on top.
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

	ColliderHandle AddParticleCollider(TestContext& ctx, const SoftbodyHandle body, const float radius)
	{
		return ctx.world.AddCollider(ColliderDescription(body, ctx.world.AddSoftbodyParticlesShape(SoftbodyParticlesShapeDescription(body, radius))));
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
		ctx.world.GetColliderRef(ballCollider).SetContactEventsEnabled(true);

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
		CHECK(ctx.world.GetContactPointCount(ballCollider, ground) > 0);
	}

	TEST_CASE("A begin event reads its contact, lower handle first")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 2.0f, 0.0f), 0.5f);
		const ColliderHandle ballCollider = ctx.ColliderOf(ball);
		ctx.world.GetColliderRef(ballCollider).SetContactEventsEnabled(true);

		const ContactBeginEvent* begin = nullptr;
		ctx.SimulateUntil(2.0f, [&] { begin = FindBegin(ctx.world.GetContactEvents(), ballCollider, ground); return begin != nullptr; });
		REQUIRE(begin != nullptr);

		CHECK(begin->GetColliderA() < begin->GetColliderB());
		CHECK(begin->GetOther(ballCollider) == ground);
		CHECK(begin->GetOther(ground) == ballCollider);

		const std::vector<ContactPointInfo> points = Points(*begin);
		REQUIRE(!points.empty());
		CHECK(points.size() == (size_t)begin->GetContactPointCount());

		// Same points as polling the world from A to B, and the landing pushed.
		const std::vector<ContactPointInfo> polled = Points(ctx.world, begin->GetColliderA(), begin->GetColliderB());
		REQUIRE(polled.size() == points.size());
		CHECK(polled[0].normal.y == doctest::Approx(points[0].normal.y));
		CHECK(TotalNormalImpulse(points) > 0.0f);
		CHECK(TotalNormalImpulse(points) == doctest::Approx(TotalNormalImpulse(polled)));
	}

	TEST_CASE("Polled normals point from the first collider to the second")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 0.6f, 0.0f), 0.5f);
		const ColliderHandle ballCollider = ctx.ColliderOf(ball);

		ctx.Simulate(1.0f);

		const std::vector<ContactPointInfo> fromBall = Points(ctx.world, ballCollider, ground);
		REQUIRE(!fromBall.empty());
		CHECK(fromBall[0].normal.y == doctest::Approx(-1.0f).epsilon(0.01));

		const std::vector<ContactPointInfo> fromGround = Points(ctx.world, ground, ballCollider);
		REQUIRE(!fromGround.empty());
		CHECK(fromGround[0].normal.y == doctest::Approx(1.0f).epsilon(0.01));

		// Under the ball, touching.
		CHECK(fromBall[0].position.y == doctest::Approx(0.0f).epsilon(0.02));
		CHECK(std::abs(fromBall[0].separation) < 0.02f);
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

			const std::vector<ContactPointInfo> points = Points(ctx.world, ctx.ColliderOf(ball), ground);
			REQUIRE(!points.empty());
			CHECK(TotalNormalImpulse(points) == doctest::Approx(mass * options.gravity.Length() * TestContext::kDt).epsilon(0.1));
		}
	}

	TEST_CASE("No contact to poll for colliders apart")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 5.0f, 0.0f), 0.5f);

		ctx.Step();

		CHECK(ctx.world.GetContactPointCount(ctx.ColliderOf(ball), ground) == 0);

		ContactPointInfo point;
		CHECK(ctx.world.GetContactPoints(ctx.ColliderOf(ball), ground, &point, 1) == 0);
	}

	TEST_CASE("A begin event of a removed collider has no contact")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const RigidbodyHandle ball = ctx.AddSphere(Vector3(0.0f, 2.0f, 0.0f), 0.5f);
		const ColliderHandle ballCollider = ctx.ColliderOf(ball);
		ctx.world.GetColliderRef(ballCollider).SetContactEventsEnabled(true);

		const bool began = ctx.SimulateUntil(2.0f, [&] { return FindBegin(ctx.world.GetContactEvents(), ballCollider, ground) != nullptr; });
		REQUIRE(began);

		// The events stay until the next step, but the contact goes with the body.
		ctx.world.RemoveRigidbody(ball);
		const ContactBeginEvent* begin = FindBegin(ctx.world.GetContactEvents(), ballCollider, ground);
		REQUIRE(begin != nullptr);

		CHECK(begin->GetContactPointCount() == 0);

		ContactPointInfo point;
		CHECK(begin->GetContactPoints(&point, 1) == 0);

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

		const std::vector<ContactPointInfo> points = Points(ctx.world, ctx.ColliderOf(ball), ground);
		REQUIRE(!points.empty());
		CHECK(TotalNormalImpulse(points) > 0.0f);
	}

	TEST_CASE("Contact points fill up to the capacity")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const RigidbodyHandle box = ctx.AddBox(Vector3(0.0f, 0.6f, 0.0f), Vector3(1.0f, 1.0f, 1.0f));
		const ColliderHandle boxCollider = ctx.ColliderOf(box);

		ctx.Simulate(1.0f);

		// A box resting on its face has a point under each corner.
		REQUIRE(ctx.world.GetContactPointCount(boxCollider, ground) == 4);

		ContactPointInfo points[2];
		CHECK(ctx.world.GetContactPoints(boxCollider, ground, points, 2) == 2);
	}

	TEST_CASE("Mesh contact points name their triangle")
	{
		TestContext ctx;

		// A flat 10x10 quad: triangle 0 is the x > z half.
		const std::vector<Vector3> vertices = { Vector3(-5.0f, 0.0f, -5.0f), Vector3(5.0f, 0.0f, -5.0f), Vector3(5.0f, 0.0f, 5.0f), Vector3(-5.0f, 0.0f, 5.0f) };
		const ShapeHandle shape = ctx.world.AddTriangleMeshShape(TriangleMeshDescription(vertices, { 0, 2, 1, 0, 3, 2 }));
		const ColliderHandle mesh = ctx.world.AddCollider(ColliderDescription(shape, At(Vector3::Zero())));

		const RigidbodyHandle box = ctx.AddBox(Vector3(2.0f, 0.6f, -2.0f), Vector3(1.0f, 1.0f, 1.0f));
		const ColliderHandle boxCollider = ctx.ColliderOf(box);

		ctx.Simulate(1.0f);

		const std::vector<ContactPointInfo> points = Points(ctx.world, boxCollider, mesh);
		REQUIRE(!points.empty());

		const Vector3 a = vertices[0], b = vertices[2], c = vertices[1];
		for (const ContactPointInfo& p : points)
		{
			CHECK(p.featureA.feature == ShapeFeature::Convex);
			CHECK(p.featureB.feature == ShapeFeature::Triangle);
			CHECK(p.featureB.index == 0);

			// The barycentric rebuilds the point on the triangle.
			const Vector3& bar = p.featureB.barycentric;
			CHECK(bar.x + bar.y + bar.z == doctest::Approx(1.0f));
			const Vector3 onTriangle = bar.x * a + bar.y * b + bar.z * c;
			CHECK((onTriangle - p.position).Length() < 0.02f);
		}
	}

	TEST_CASE("A softbody landing begins a contact and leaving ends it")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const SoftbodyHandle tet = ctx.world.AddSoftbody(Tetrahedron(0.5f, 1.0f), At(Vector3(0.0f, 1.0f, 0.0f)));
		const ColliderHandle soft = AddParticleCollider(ctx, tet, 0.05f);
		ctx.world.GetColliderRef(soft).SetContactEventsEnabled(true);

		const bool began = ctx.SimulateUntil(2.0f, [&] { return FindBegin(ctx.world.GetContactEvents(), soft, ground) != nullptr; });
		REQUIRE(began);

		ctx.world.GetSoftbodyRef(tet).ApplyImpulse(Vector3(0.0f, 10.0f, 0.0f));
		const bool ended = ctx.SimulateUntil(1.0f, [&] { return HasEnd(ctx.world.GetContactEvents(), soft, ground); });
		CHECK(ended);
	}

	TEST_CASE("Soft contact points go from the first collider to the second")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const float mass = 1.0f;
		const SoftbodyHandle tet = ctx.world.AddSoftbody(Tetrahedron(0.5f, mass), At(Vector3(0.0f, 0.1f, 0.0f)));
		const ColliderHandle soft = AddParticleCollider(ctx, tet, 0.05f);

		ctx.Simulate(1.0f);

		const std::vector<ContactPointInfo> fromSoft = Points(ctx.world, soft, ground);
		REQUIRE(!fromSoft.empty());
		CHECK(fromSoft.size() == (size_t)ctx.world.GetContactPointCount(soft, ground));

		for (const ContactPointInfo& p : fromSoft)
		{
			CHECK(p.featureA.feature == ShapeFeature::SoftParticle);
			CHECK(p.featureA.index >= 0);
			CHECK(p.featureA.index < 4);
			CHECK(p.featureB.feature == ShapeFeature::Convex);
			CHECK(p.normal.y == doctest::Approx(-1.0f).epsilon(0.01));
		}

		const std::vector<ContactPointInfo> fromGround = Points(ctx.world, ground, soft);
		REQUIRE(fromGround.size() == fromSoft.size());
		CHECK(fromGround[0].featureB.feature == ShapeFeature::SoftParticle);
		CHECK(fromGround[0].normal.y == doctest::Approx(1.0f).epsilon(0.01));

		// Together the particles carry the weight over the step.
		CHECK(TotalNormalImpulse(fromSoft) == doctest::Approx(mass * ctx.world.GetWorldOptions().gravity.Length() * TestContext::kDt).epsilon(0.15));
	}

	TEST_CASE("Soft-soft contacts send events and read both soft features")
	{
		TestContext ctx;
		ctx.AddGround();

		// The upper one's corner 0 lands on the lower one's top corner (2).
		const float size = 0.5f;
		const float radius = 0.1f;
		const SoftbodyHandle lowerTet = ctx.world.AddSoftbody(Tetrahedron(size, 1.0f), At(Vector3(0.0f, radius, 0.0f)));
		const SoftbodyHandle upperTet = ctx.world.AddSoftbody(Tetrahedron(size, 1.0f), At(Vector3(0.0f, radius + size + 2.0f * radius + 0.05f, 0.0f)));
		const ColliderHandle lower = AddParticleCollider(ctx, lowerTet, radius);
		const ColliderHandle upper = AddParticleCollider(ctx, upperTet, radius);
		ctx.world.GetColliderRef(upper).SetContactEventsEnabled(true);

		const ContactBeginEvent* begin = nullptr;
		ctx.SimulateUntil(1.0f, [&] { begin = FindBegin(ctx.world.GetContactEvents(), upper, lower); return begin != nullptr; });
		REQUIRE(begin != nullptr);

		// From the upper body down to the lower one.
		const std::vector<ContactPointInfo> fromUpper = Points(ctx.world, upper, lower);
		REQUIRE(!fromUpper.empty());
		CHECK(fromUpper.size() == Points(*begin).size());

		const ContactPointInfo& p = fromUpper[0];
		CHECK(p.featureA.feature == ShapeFeature::SoftParticle);
		CHECK(p.featureA.index == 0);
		CHECK(p.featureB.feature == ShapeFeature::SoftParticle);
		CHECK(p.featureB.index == 2);
		CHECK(p.normal.y == doctest::Approx(-1.0f).epsilon(0.05));
		CHECK(p.separation < 0.05f);
		CHECK(TotalNormalImpulse(fromUpper) > 0.0f);

		// The other way round: the features swap and the normal flips.
		const std::vector<ContactPointInfo> fromLower = Points(ctx.world, lower, upper);
		REQUIRE(fromLower.size() == fromUpper.size());
		CHECK(fromLower[0].featureA.index == 2);
		CHECK(fromLower[0].featureB.index == 0);
		CHECK(fromLower[0].normal.y == doctest::Approx(1.0f).epsilon(0.05));
	}

	TEST_CASE("A sleeping softbody keeps its contact points and sends no end")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const SoftbodyHandle tet = ctx.world.AddSoftbody(Tetrahedron(0.5f, 1.0f), At(Vector3(0.0f, 0.1f, 0.0f)));
		const ColliderHandle soft = AddParticleCollider(ctx, tet, 0.05f);
		ctx.world.GetColliderRef(soft).SetContactEventsEnabled(true);

		bool ended = false;
		const bool slept = ctx.SimulateUntil(5.0f, [&]
			{
				ended = ended || HasEnd(ctx.world.GetContactEvents(), soft, ground);
				return ctx.world.GetSoftbodyRef(tet).IsSleeping();
			});
		REQUIRE(slept);

		// Asleep for a while: its contacts aren't regenerated, but the pair stays touching.
		for (int i = 0; i < 30; i++)
		{
			ctx.Step();
			ended = ended || HasEnd(ctx.world.GetContactEvents(), soft, ground);
		}
		REQUIRE(ctx.world.GetSoftbodyRef(tet).IsSleeping());
		CHECK_FALSE(ended);

		const std::vector<ContactPointInfo> points = Points(ctx.world, soft, ground);
		REQUIRE(!points.empty());
		CHECK(TotalNormalImpulse(points) > 0.0f);
	}

	TEST_CASE("A removed softbody's begin event has no points, and it ends with the next step")
	{
		TestContext ctx;
		const ColliderHandle ground = ctx.AddGround();
		const SoftbodyHandle tet = ctx.world.AddSoftbody(Tetrahedron(0.5f, 1.0f), At(Vector3(0.0f, 1.0f, 0.0f)));
		const ColliderHandle soft = AddParticleCollider(ctx, tet, 0.05f);
		ctx.world.GetColliderRef(soft).SetContactEventsEnabled(true);

		const bool began = ctx.SimulateUntil(2.0f, [&] { return FindBegin(ctx.world.GetContactEvents(), soft, ground) != nullptr; });
		REQUIRE(began);

		ctx.world.RemoveSoftbody(tet);
		const ContactBeginEvent* begin = FindBegin(ctx.world.GetContactEvents(), soft, ground);
		REQUIRE(begin != nullptr);
		CHECK(begin->GetContactPointCount() == 0);

		ContactPointInfo point;
		CHECK(begin->GetContactPoints(&point, 1) == 0);

		ctx.Step();
		CHECK(HasEnd(ctx.world.GetContactEvents(), soft, ground));
	}

	TEST_CASE("Soft contact points on a mesh name the mesh triangle")
	{
		TestContext ctx;

		// A flat 10x10 quad: triangle 0 is the x > z half.
		const std::vector<Vector3> vertices = { Vector3(-5.0f, 0.0f, -5.0f), Vector3(5.0f, 0.0f, -5.0f), Vector3(5.0f, 0.0f, 5.0f), Vector3(-5.0f, 0.0f, 5.0f) };
		const ShapeHandle shape = ctx.world.AddTriangleMeshShape(TriangleMeshDescription(vertices, { 0, 2, 1, 0, 3, 2 }));
		const ColliderHandle mesh = ctx.world.AddCollider(ColliderDescription(shape, At(Vector3::Zero())));

		// Its base corners are all on triangle 0.
		const SoftbodyHandle tet = ctx.world.AddSoftbody(Tetrahedron(0.5f, 1.0f), At(Vector3(2.0f, 0.1f, -2.0f)));
		const ColliderHandle soft = AddParticleCollider(ctx, tet, 0.05f);

		ctx.Simulate(1.0f);

		const std::vector<ContactPointInfo> points = Points(ctx.world, soft, mesh);
		REQUIRE(!points.empty());

		const Vector3 a = vertices[0], b = vertices[2], c = vertices[1];
		for (const ContactPointInfo& p : points)
		{
			CHECK(p.featureA.feature == ShapeFeature::SoftParticle);
			CHECK(p.featureB.feature == ShapeFeature::Triangle);
			CHECK(p.featureB.index == 0);

			// The barycentric rebuilds the point on the triangle.
			const Vector3& bar = p.featureB.barycentric;
			CHECK(bar.x + bar.y + bar.z == doctest::Approx(1.0f));
			const Vector3 onTriangle = bar.x * a + bar.y * b + bar.z * c;
			CHECK((onTriangle - p.position).Length() < 0.05f);
		}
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

			for (const TriggerBeginEvent& e : events.begin)
			{
				if (e.GetTrigger() != trigger || e.GetVisitor() != ballCollider)
					continue;

				begins++;
				const Collections::Span<ColliderHandle> overlaps = ctx.world.GetTriggerOverlaps(trigger);
				listedWhileInside = std::find(overlaps.begin(), overlaps.end(), ballCollider) != overlaps.end();
			}

			for (const TriggerEndEvent& e : events.end)
				if (e.GetTrigger() == trigger && e.GetVisitor() == ballCollider)
					ends++;
		}

		CHECK(begins == 1);
		CHECK(ends == 1);
		CHECK(listedWhileInside);
		CHECK(ctx.Position(ball).y < 3.0f);   // the trigger didn't stop it
	}
}
