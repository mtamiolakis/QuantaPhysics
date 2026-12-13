#include "Stacking.h"

#include <Demo/Common/DemoUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// Each box in the tower.
		const Quanta::Math::Vector3 kTowerBoxSize(1.0f, 1.0f, 1.0f);

		// Beams in the beam tower: long along one axis, square across.
		constexpr float kBeamLength = 5.0f;
		constexpr float kBeamThickness = 0.5f;

		// Capsules in the capsule tower, lying on their side.
		constexpr float kLogRadius = 0.5f;
		constexpr float kLogLength = 1.5f;

		// Width and length of the floor.
		constexpr float kFloorSize = 30.0f;
	}

	Stacking::Stacking()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		// Where the camera starts.
		Application::context.cameraView.position = { 0.0f , 15.0f, 35.0f };
		Application::context.cameraView.target = { 0.0f, 5.0f, 0.0f };

		// Floor
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3(0.0f, 0.0f, 0.0f), kFloorSize, kFloorSize);

		SpawnTower(Math::Pose({0.0f, 0.01f, 0.0f}, Math::Quaternion::Identity()), 20);

		SpawnBeamTower(Math::Pose({ -6.0f, 0.01f, 0.0f }, Math::Quaternion::Identity()), 20);

		SpawnLogTower(Math::Pose({ 5.0f, 0.01f, 0.0f }, Math::Quaternion::Identity()), 20);
	}

	void Stacking::SubmitDemo(RenderList& list)
	{
		// Floor
		SubmitColliderShape(list, floor, GRAY);

		// Boxes
		for (int i = 0; i < boxes.size(); i++)
		{
			SubmitRigidbodyColliderShapes(list, boxes[i], ORANGE);
		}

		// Beams
		for (const Quanta::RigidbodyHandle beam : beams)
			SubmitRigidbodyColliderShapes(list, beam, SKYBLUE);

		// Logs
		for (const Quanta::RigidbodyHandle log : logs)
			SubmitRigidbodyColliderShapes(list, log, BROWN);
	}

	void Stacking::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("A tower of 30 cubes, with a log cabin tower of beams and a tower of capsules lying on their side next to it. They stand still without swaying or creeping.");
	}

	void Stacking::SpawnTower(const Quanta::Math::Pose& spawnPose, int towerHeight)
	{
		using namespace Quanta;

		// A small gap, so each box starts just above the one below and settles onto it.
		const float gapY = 0.001f * kTowerBoxSize.y;
		const float stepY = kTowerBoxSize.y + gapY;

		for (int i = 0; i < towerHeight; i++)
		{
			// In the tower's own frame: standing on y = 0, centered on its axis.
			const Math::Vector3 local(0.0f, 0.5f * kTowerBoxSize.y + gapY + i * stepY, 0.0f);

			const Math::Pose pose(spawnPose.LocalToWorld(local), spawnPose.rotation);
			boxes.push_back(Utilities::SpawnCube(&physicsWorld, pose, kTowerBoxSize));
		}
	}

	void Stacking::SpawnBeamTower(const Quanta::Math::Pose& spawnPose, int layers)
	{
		using namespace Quanta;

		const ShapeHandle beamAlongX = physicsWorld.AddBoxShape(BoxDescription(Math::Vector3(kBeamLength, kBeamThickness, kBeamThickness)));
		const ShapeHandle beamAlongZ = physicsWorld.AddBoxShape(BoxDescription(Math::Vector3(kBeamThickness, kBeamThickness, kBeamLength)));

		const float gapY = 0.001f;
		const float stepY = kBeamThickness + gapY;
		const float offset = 1.5f;   // Each beam's distance from the tower's axis

		// Two beams per layer, crossing the layer below, like a log cabin.
		for (int i = 0; i < layers; i++)
		{
			const bool even = (i % 2) == 0;
			for (int k = 0; k < 2; k++)
			{
				const float side = k == 0 ? -offset : offset;
				const Math::Vector3 local(even ? 0.0f : side, 0.5f * kBeamThickness + gapY + i * stepY, even ? side : 0.0f);

				const RigidbodyHandle body = physicsWorld.AddRigidbody(RigidbodyDescription::Dynamic(), Math::Pose(spawnPose.LocalToWorld(local), spawnPose.rotation));
				physicsWorld.AddCollider(ColliderDescription(body, even ? beamAlongX : beamAlongZ, Math::Pose::Identity()));
				beams.push_back(body);
			}
		}
	}

	void Stacking::SpawnLogTower(const Quanta::Math::Pose& spawnPose, int layers)
	{
		using namespace Quanta;

		const ShapeHandle logShape = physicsWorld.AddCapsuleShape(CapsuleDescription(kLogRadius, kLogLength));

		// The capsule's axis is Y: lay it along X.
		const Math::Quaternion alongX = Math::Quaternion::FromEulerDegrees(0.0f, 0.0f, 90.0f);

		const float gapY = 0.001f;
		const float stepY = 2.0f * kLogRadius + gapY;

		// One capsule per layer, each parallel to the one below and resting along its top.
		for (int i = 0; i < layers; i++)
		{
			const Math::Vector3 local(0.0f, kLogRadius + gapY + i * stepY, 0.0f);

			const RigidbodyHandle body = physicsWorld.AddRigidbody(RigidbodyDescription::Dynamic(), Math::Pose(spawnPose.LocalToWorld(local), spawnPose.rotation * alongX));
			physicsWorld.AddCollider(ColliderDescription(body, logShape, Math::Pose::Identity()));
			logs.push_back(body);
		}
	}
}