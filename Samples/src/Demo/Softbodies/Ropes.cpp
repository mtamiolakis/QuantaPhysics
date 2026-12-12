#include "Ropes.h"

#include <Demo/Common/DemoUtilities.h>

#include <cmath>
#include <imgui.h>

namespace QuantaRenderer::Demos
{
	Ropes::Ropes()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;
		namespace qm = Quanta::Math;

		Application::context.cameraView.position = { 0.0f, 4.5f, 13.0f };
		Application::context.cameraView.target = { 0.0f, 2.0f, 0.0f };

		auto opts = physicsWorld.GetWorldOptions();
		opts.solverSubsteps = 12;
		physicsWorld.SetWorldOptions(opts);

		floor = Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), 20.0f, 20.0f);

		// Pinned at one end, swinging down.
		{
			std::vector<qm::Vector3> points;
			for (int i = 0; i < 30; i++)
				points.push_back({ -7.0f + 0.1f * i, 4.0f, 0.0f });

			const uint32_t pinned[] = { 0 };
			Utilities::SkinnedRopeOptions options;
			options.pinnedPoints = { pinned, 1 };
			options.selfCollision = true;
			Utilities::SpawnSkinnedRope(physicsWorld, points, 0.5f, qm::Pose::Identity(), ::SKYBLUE, ropes[0], options);
		}

		// Pinned at both ends, sagging, with two balls dropped on it.
		{
			std::vector<qm::Vector3> points;
			for (int i = 0; i < 31; i++)
			{
				const float t = i / 30.0f;
				points.push_back({ -3.5f + 3.0f * t, 3.5f - 2.4f * t * (1.0f - t), 0.0f });
			}

			const uint32_t pinned[] = { 0, 30 };
			Utilities::SkinnedRopeOptions options;
			options.pinnedPoints = { pinned, 2 };
			options.selfCollision = true;
			Utilities::SpawnSkinnedRope(physicsWorld, points, 0.5f, qm::Pose::Identity(), ::ORANGE, ropes[1], options);

			balls[0] = Utilities::SpawnSphere(&physicsWorld, qm::Pose(qm::Vector3(-2.0f, 5.0f, 0.0001f), qm::Quaternion::Identity()), 0.2f);
			balls[1] = Utilities::SpawnSphere(&physicsWorld, qm::Pose(qm::Vector3(-2.0f, 5.6f, -0.0001f), qm::Quaternion::Identity()), 0.2f);
		}

		// A closed loop hanging on a static bar.
		{
			bar = physicsWorld.AddCollider(ColliderDescription(physicsWorld.AddCapsuleShape(CapsuleDescription(0.08f, 1.0f)),
				qm::Pose(qm::Vector3(1.0f, 2.9f, 0.0f), qm::Quaternion::FromEulerDegrees(90.0f, 0.0f, 0.0f)), 0, 0, false));

			std::vector<qm::Vector3> points;
			for (int i = 0; i < 48; i++)
			{
				const float angle = 2.0f * qm::kPi * i / 48.0f;
				points.push_back({ 1.0f + 0.6f * std::cos(angle), 2.5f + 0.6f * std::sin(angle), 0.0f });
			}

			Utilities::SkinnedRopeOptions options;
			options.closed = true;
			options.selfCollision = true;
			Utilities::SpawnSkinnedRope(physicsWorld, points, 0.5f, qm::Pose::Identity(), ::PINK, ropes[2], options);
		}

		// Soft noodles dropped upright into a box, leaning a little so they fall over and tangle.
		{
			const qm::Vector3 center(4.0f, 0.3f, 0.0f);
			const ShapeHandle sideX = physicsWorld.AddBoxShape(BoxDescription(qm::Vector3(0.1f, 0.6f, 1.8f)));
			const ShapeHandle sideZ = physicsWorld.AddBoxShape(BoxDescription(qm::Vector3(1.6f, 0.6f, 0.1f)));
			walls.push_back(physicsWorld.AddCollider(ColliderDescription(sideX, qm::Pose(center + qm::Vector3(0.85f, 0.0f, 0.0f), qm::Quaternion::Identity()), 0, 0, false)));
			walls.push_back(physicsWorld.AddCollider(ColliderDescription(sideX, qm::Pose(center + qm::Vector3(-0.85f, 0.0f, 0.0f), qm::Quaternion::Identity()), 0, 0, false)));
			walls.push_back(physicsWorld.AddCollider(ColliderDescription(sideZ, qm::Pose(center + qm::Vector3(0.0f, 0.0f, 0.85f), qm::Quaternion::Identity()), 0, 0, false)));
			walls.push_back(physicsWorld.AddCollider(ColliderDescription(sideZ, qm::Pose(center + qm::Vector3(0.0f, 0.0f, -0.85f), qm::Quaternion::Identity()), 0, 0, false)));

			Utilities::SkinnedRopeOptions options;
			options.selfCollision = true;
			options.bendCompliance = .01f;

			for (int n = 0; n < 25; n++)
			{
				const qm::Vector3 base = center + qm::Vector3(-0.5f + 0.25f * (n % 5), 0.5f + 0.15f * (n % 3), -0.5f + 0.25f * (n / 5));
				const qm::Vector3 lean(0.08f * std::cos(2.4f * n), 0.0f, 0.08f * std::sin(2.4f * n));

				std::vector<qm::Vector3> points;
				for (int i = 0; i < 30; i++)
				{
					const float t = i / 14.0f;
					points.push_back(base + qm::Vector3(0.0f, 1.4f * t, 0.0f) + t * lean);
				}

				Utilities::SkinnedRope noodle;
				if (Utilities::SpawnSkinnedRope(physicsWorld, points, .5f, qm::Pose::Identity(), ::Color{ 240, 210, 120, 255 }, noodle, options))
					noodles.push_back(noodle);
			}
		}

		// A spinning crate hung by four ropes near the middle of its lid: the ropes twist together and unwind it.
		// Each rope's last particle is joined to the lid, with collision kept on so the ropes still rest on the crate.
		{
			const qm::Vector3 center(7.0f, 1.6f, 0.0f);
			crate = Utilities::SpawnCube(&physicsWorld, qm::Pose(center, qm::Quaternion::Identity()), qm::Vector3(1.5f, 0.54f, 1.5f));
			physicsWorld.GetRigidbodyRef(crate).SetSleepVelocityThreshold(0.05f);
			physicsWorld.GetRigidbodyRef(crate).SetSleepTime(2.0f);
			physicsWorld.GetRigidbodyRef(crate).SetMass(5.0f);
			physicsWorld.GetRigidbodyRef(crate).SetAngularVelocity(qm::Vector3(0.0f, 7.0f, 0.0f));
			physicsWorld.GetRigidbodyRef(crate).SetAngularDamping(0.01f);

			for (int c = 0; c < 4; c++)
			{
				const qm::Vector3 anchor((c & 1) ? 0.1f : -0.1f, 0.3f, (c & 2) ? 0.1f : -0.1f);

				std::vector<qm::Vector3> points;
				for (int i = 0; i < 26; i++)
					points.push_back(center + anchor + qm::Vector3(0.0f, 2.5f - 0.1f * i, 0.0f));

				const uint32_t pinned[] = { 0 };
				Utilities::SkinnedRopeOptions options;
				options.pinnedPoints = { pinned, 1 };
				options.bendCompliance = 1.0f;
				if (Utilities::SpawnSkinnedRope(physicsWorld, points, 1.0f, qm::Pose::Identity(), ::BEIGE, crateRopes[c], options))
				{
					auto jointDesc = DistanceJointDescription(crateRopes[c].body, 25, crate, anchor, 0.0f);
					jointDesc.enableCollision = true;
					physicsWorld.AddDistanceJoint(jointDesc);
				}
			}
		}
	}

	Ropes::~Ropes()
	{
		for (Utilities::SkinnedRope& rope : ropes)
			UnloadModel(rope.model);
		for (Utilities::SkinnedRope& noodle : noodles)
			UnloadModel(noodle.model);
		for (Utilities::SkinnedRope& rope : crateRopes)
			UnloadModel(rope.model);
	}

	void Ropes::SubmitDemo(RenderList& list)
	{
		SubmitColliderShape(list, floor, GRAY);
		SubmitColliderShape(list, bar, GRAY);
		for (Quanta::ColliderHandle wall : walls)
			SubmitColliderShape(list, wall, GRAY);

		for (Quanta::RigidbodyHandle ball : balls)
			SubmitRigidbodyColliderShapes(list, ball, LIGHTGRAY);
		SubmitRigidbodyColliderShapes(list, crate, BROWN);

		for (Utilities::SkinnedRope& rope : ropes)
		{
			if (rope.body.IsValid())
				Utilities::SubmitSkinned(rope, physicsWorld, list);
		}

		for (Utilities::SkinnedRope& noodle : noodles)
		{
			if (noodle.body.IsValid())
				Utilities::SubmitSkinned(noodle, physicsWorld, list);
		}

		for (Utilities::SkinnedRope& rope : crateRopes)
		{
			if (rope.body.IsValid())
				Utilities::SubmitSkinned(rope, physicsWorld, list);
		}
	}

	void Ropes::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("Ropes: chains of particles with segment collision shapes, drawn as tubes bound to their segments.");
		ImGui::TextWrapped("Left to right: a rope pinned at one end, one pinned at both ends with balls dropped on it, a closed loop on a bar, "
			"a box of soft noodles that fall over and tangle, and a spinning crate hung by four ropes that twist together.");
	}
}
