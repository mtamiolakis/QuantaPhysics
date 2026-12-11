#include "Stacking.h"

#include <Demo/Common/DemoUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// Each box in the tower.
		const Quanta::Math::Vector3 kTowerBoxSize(1.0f, 1.0f, 1.0f);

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

		Quanta::PhysicsWorldOptions options = physicsWorld.GetWorldOptions();
		options.solverSubsteps = 6;
		physicsWorld.SetWorldOptions(options);

		// Floor
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3(0.0f, 0.0f, 0.0f), kFloorSize, kFloorSize);

		SpawnTower(Math::Pose({0.0f, 0.01f, 0.0f}, Math::Quaternion::Identity()), 20);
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
	}

	void Stacking::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("A tower of 20 cubes, solved with 6 substeps. It stands still without swaying or creeping.");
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
}