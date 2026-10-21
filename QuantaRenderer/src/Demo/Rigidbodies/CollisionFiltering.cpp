#include "CollisionFiltering.h"

#include <Demo/Common/DemoUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// The box size used for towers.
		const Quanta::Math::Vector3 kBoxSize(1.0f, 1.0f, 1.0f);

		// The grid size in number of boxes
		const int kBoxGridSize = 3; // kBoxGridSize * kBoxGridSize grid size

		// The width&length of the floor box
		constexpr float kFloorSize = 15.0f;
		
		// The spawn height of the first box grid
		constexpr float kBoxHeight = 5.5f;
	}

	CollisionFiltering::CollisionFiltering()
		: PhysicsDemo(Quanta::PhysicsWorldMemoryAllocationOptions::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		// Where the camera starts: beside the row.
		Application::context.cameraView.position = { 0.0f , 7.0f, 20.0f };
		Application::context.cameraView.target = { 0.0f, 5.0f, 0.0f };

		// Floor
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize);

		// Layer 1
		{
			// Spawn floor
			layer1Floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3(0.0f, 0.1f, 0.0f), kBoxGridSize * (kBoxSize.x + 0.1f), kBoxGridSize * (kBoxSize.z + 0.1f), 1);

			// Spawn boxes
			SpawnBoxesInGrid(layer1Onlyboxes, Math::Pose(Math::Vector3(0.0f, kBoxHeight, 0.0f), Math::Quaternion::Identity()), 1);
		}

		// Layer 2
		{
			// Spawn floor
			layer2Floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3(0.0f, 2.1f, 0.0f), kBoxGridSize * (kBoxSize.x + 0.1f), kBoxGridSize * (kBoxSize.z + 0.1f), 2);

			// Spawn boxes
			SpawnBoxesInGrid(layer2Onlyboxes, Math::Pose(Math::Vector3(0.0f, kBoxHeight + (kBoxSize.y + 0.1f), 0.0f), Math::Quaternion::Identity()), 2);
		}

		// Layer 3
		{
			// Spawn floor
			layer3Floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3(0.0f, 4.2f, 0.0f), kBoxGridSize * (kBoxSize.x + 0.1f), kBoxGridSize * (kBoxSize.z + 0.1f), 3);

			// Spawn boxes
			SpawnBoxesInGrid(layer3Onlyboxes, Math::Pose(Math::Vector3(0.0f, kBoxHeight + 2.0f * (kBoxSize.y + 0.1f), 0.0f), Math::Quaternion::Identity()), 3);
		}


		// Adjust collision matrix
		physicsWorld.options.collisionMatrix.Set(1, 2, false);
		physicsWorld.options.collisionMatrix.Set(1, 3, false);

		physicsWorld.options.collisionMatrix.Set(2, 3, false);
		physicsWorld.options.collisionMatrix.Set(2, 1, false);

		physicsWorld.options.collisionMatrix.Set(3, 2, false);
		physicsWorld.options.collisionMatrix.Set(3, 1, false);
	}

	void CollisionFiltering::Submit(RenderList& list) const
	{
		// Floor
		SubmitColliderShape(list, floor, GRAY);

		// Layer 1
		SubmitColliderShape(list, layer1Floor, BLUE);
		for (int i = 0; i < layer1Onlyboxes.size(); i++)
		{
			SubmitRigidbodyColliderShapes(list, layer1Onlyboxes[i], BLUE);
		}

		// Layer 2
		SubmitColliderShape(list, layer2Floor, MAGENTA);
		for (int i = 0; i < layer2Onlyboxes.size(); i++)
		{
			SubmitRigidbodyColliderShapes(list, layer2Onlyboxes[i], MAGENTA);
		}

		// Layer 3
		SubmitColliderShape(list, layer3Floor, ORANGE);
		for (int i = 0; i < layer3Onlyboxes.size(); i++)
		{
			SubmitRigidbodyColliderShapes(list, layer3Onlyboxes[i], ORANGE);
		}
	}

	void CollisionFiltering::DrawHelpGUI()
	{
		// Draw Description text of the scene.
		ImGui::SeparatorText("Description");

		ImGui::Text("Quanta enables easy collision filtering through the CollisionMatrix.\nAssign each object a layer and enable/disable the colliding layers in the CollisionMatrix.");
		ImGui::Spacing();
		ImGui::Text("Blue		-> Layer 1");
		ImGui::Text("Magenta	-> Layer 2");
		ImGui::Text("Orange		-> Layer 3");
		ImGui::Text("Each layer collides only with itself and Layer 0");
		ImGui::Spacing();

		PhysicsDemo::DrawHelpGUI();
	}

	void CollisionFiltering::SpawnBoxesInGrid(std::vector<Quanta::RigidbodyHandle>& list, Quanta::Math::Pose& spawnPose, int layer)
	{
		using namespace Quanta;

		// Gaps between neighbours, so boxes don't start touching; and a small one above the surface.
		const float gapXZ = 0.1f * kBoxSize.x;
		const float gapY = 0.005f * kBoxSize.y;

		const float stepX = kBoxSize.x + gapXZ;
		const float stepZ = kBoxSize.z + gapXZ;

		for (int x = 0; x < kBoxGridSize; x++)
		{
			for (int z = 0; z < kBoxGridSize; z++)
			{
				// In the grid's own frame: centred on the origin in x and z, standing on y = 0.
				const Math::Vector3 local(
					(x - 0.5f * (kBoxGridSize - 1)) * stepX,
					0.5f * kBoxSize.y + gapY,
					(z - 0.5f * (kBoxGridSize - 1)) * stepZ);

				const Math::Pose pose(spawnPose.LocalToWorld(local), spawnPose.rotation);
				const RigidbodyHandle box = Utilities::SpawnCube(&physicsWorld, pose, kBoxSize, layer);

				list.push_back(box);
			}
		}
	}
}