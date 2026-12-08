#pragma once

#include <Quanta.h>

#include <atomic>

namespace QuantaTests
{
	using Quanta::Math::Vector3;
	using Quanta::Math::Quaternion;
	using Quanta::Math::Pose;

	// While one is alive, failed engine asserts are counted instead of failing the test.
	class ExpectAsserts
	{
	public:
		ExpectAsserts() { count.store(0); active.fetch_add(1); }
		~ExpectAsserts() { active.fetch_sub(1); }

		int Count() const { return count.load(); }

		// From the assert handler: true if the assert was expected.
		static bool Catch()
		{
			if (active.load() == 0)
				return false;

			count.fetch_add(1);
			return true;
		}

	private:
		static inline std::atomic<int> active{ 0 };
		static inline std::atomic<int> count{ 0 };
	};

	inline Pose At(const Vector3& position, const Quaternion& rotation = Quaternion::Identity())
	{
		return Pose(position, rotation);
	}

	// Holds a world and helpers for adding things to it.
	class TestContext
	{
	public:
		static constexpr float kDt = 1.0f / 60.0f;

		Quanta::PhysicsWorld world;

		// With worker count=0 we select the default option (hardware_threads-1)
		explicit TestContext(int workerCount = 0, const Quanta::PhysicsWorldOptions& options = Quanta::PhysicsWorldOptions::Default())
			: world(MakeConfig(workerCount), options)
		{}

		// The default options without gravity.
		static Quanta::PhysicsWorldOptions ZeroGravity()
		{
			Quanta::PhysicsWorldOptions options = Quanta::PhysicsWorldOptions::Default();
			options.gravity = Vector3::Zero();
			return options;
		}

		// ---- Static colliders ----

		// A static box whose top face is at y = 0.
		Quanta::ColliderHandle AddGround(Quanta::SurfaceMaterialHandle material = 0, int layer = 0, float size = 50.0f)
		{
			return AddStaticBox(At(Vector3(0.0f, -0.5f, 0.0f)), Vector3(size, 1.0f, size), material, layer);
		}

		Quanta::ColliderHandle AddStaticBox(const Pose& pose, const Vector3& size, Quanta::SurfaceMaterialHandle material = 0, int layer = 0, bool isTrigger = false)
		{
			const Quanta::ShapeHandle shape = world.AddBoxShape(Quanta::BoxDescription(size));
			return world.AddCollider(Quanta::ColliderDescription(shape, pose, material, layer, isTrigger));
		}

		Quanta::ColliderHandle AddStaticSphere(const Vector3& position, float radius, int layer = 0, bool isTrigger = false)
		{
			const Quanta::ShapeHandle shape = world.AddSphereShape(Quanta::SphereDescription(radius));
			return world.AddCollider(Quanta::ColliderDescription(shape, At(position), Quanta::SurfaceMaterialHandle(0), layer, isTrigger));
		}

		Quanta::ColliderHandle AddStaticCapsule(const Vector3& position, float radius, float height, int layer = 0, bool isTrigger = false)
		{
			const Quanta::ShapeHandle shape = world.AddCapsuleShape(Quanta::CapsuleDescription(radius, height));
			return world.AddCollider(Quanta::ColliderDescription(shape, At(position), Quanta::SurfaceMaterialHandle(0), layer, isTrigger));
		}

		// ---- Rigidbodies (one collider each, at the body's origin) ----

		Quanta::RigidbodyHandle AddBox(const Vector3& position, const Vector3& size, float mass = 1.0f, Quanta::SurfaceMaterialHandle material = 0, int layer = 0)
		{
			const Quanta::RigidbodyHandle body = AddBody(position, mass);
			world.AddCollider(Quanta::ColliderDescription(body, world.AddBoxShape(Quanta::BoxDescription(size)), Pose::Identity(), material, layer, false));
			return body;
		}

		Quanta::RigidbodyHandle AddSphere(const Vector3& position, float radius, float mass = 1.0f, Quanta::SurfaceMaterialHandle material = 0, int layer = 0)
		{
			const Quanta::RigidbodyHandle body = AddBody(position, mass);
			world.AddCollider(Quanta::ColliderDescription(body, world.AddSphereShape(Quanta::SphereDescription(radius)), Pose::Identity(), material, layer, false));
			return body;
		}

		Quanta::RigidbodyHandle AddCapsule(const Vector3& position, float radius, float height, float mass = 1.0f, Quanta::SurfaceMaterialHandle material = 0, int layer = 0)
		{
			const Quanta::RigidbodyHandle body = AddBody(position, mass);
			world.AddCollider(Quanta::ColliderDescription(body, world.AddCapsuleShape(Quanta::CapsuleDescription(radius, height)), Pose::Identity(), material, layer, false));
			return body;
		}

		Quanta::RigidbodyRef Body(Quanta::RigidbodyHandle body) { return world.GetRigidbodyRef(body); }

		// Returns the first collider of the given body
		Quanta::ColliderHandle ColliderOf(Quanta::RigidbodyHandle body) { return world.GetRigidbodyRef(body).GetAttachedColliders()[0]; }

		Vector3 Position(Quanta::RigidbodyHandle body) { return world.GetRigidbodyRef(body).GetPosition(); }
		Vector3 Velocity(Quanta::RigidbodyHandle body) { return world.GetRigidbodyRef(body).GetLinearVelocity(); }

		// ---- Stepping ----

		void Step() { world.TimeStep(kDt); }

		void Simulate(float seconds)
		{
			const int steps = (int)(seconds / kDt + 0.5f);
			for (int i = 0; i < steps; i++)
				Step();
		}

		// Steps until 'done' returns true (checked after each step), for at most 'seconds'. Returns whether it did.
		template <typename Done>
		bool SimulateUntil(float seconds, Done&& done)
		{
			const int steps = (int)(seconds / kDt + 0.5f);
			for (int i = 0; i < steps; i++)
			{
				Step();
				if (done())
					return true;
			}
			return false;
		}

		// Where a body under constant acceleration is after 'time'. Uses exact function.
		static Vector3 PredictPosition(const Vector3& start, const Vector3& velocity, const Vector3& acceleration, float time)
		{
			return start + velocity * time + acceleration * (0.5f * time * time);
		}

	private:
		static Quanta::PhysicsWorldConfiguration MakeConfig(int workerCount)
		{
			Quanta::PhysicsWorldConfiguration conf = Quanta::PhysicsWorldConfiguration::Default();
			if (workerCount > 0)
				conf.workerCount = workerCount;
			return conf;
		}

		Quanta::RigidbodyHandle AddBody(const Vector3& position, float mass)
		{
			Quanta::RigidbodyDescription desc;
			desc.SetMass(mass);
			return world.AddRigidbody(desc, At(position));
		}
	};
}