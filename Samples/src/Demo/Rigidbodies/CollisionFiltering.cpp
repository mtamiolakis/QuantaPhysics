#include "CollisionFiltering.h"

#include <Demo/Common/DemoUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// Each box in the grids.
		const Quanta::Math::Vector3 kBoxSize(1.0f, 1.0f, 1.0f);

		// Boxes per side of each grid.
		constexpr int kBoxGridSize = 3;

		// Width and length of the floor.
		constexpr float kFloorSize = 15.0f;

		// The spawn height of the first box grid
		constexpr float kBoxHeight = 5.5f;
	}

	CollisionFiltering::CollisionFiltering()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		// Where the camera starts.
		Application::context.cameraView.position = { 0.0f , 7.0f, 20.0f };
		Application::context.cameraView.target = { 0.0f, 5.0f, 0.0f };

		// Floor, on layer 0.
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize);

		// Each layer: a platform, and a grid of boxes dropped from above all the platforms.
		// Layer 1
		{
			layer1Floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3(0.0f, 0.1f, 0.0f), kBoxGridSize * (kBoxSize.x + 0.1f), kBoxGridSize * (kBoxSize.z + 0.1f), 1);

			SpawnBoxesInGrid(layer1Onlyboxes, Math::Pose(Math::Vector3(0.0f, kBoxHeight, 0.0f), Math::Quaternion::Identity()), 1);
		}

		// Layer 2
		{
			layer2Floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3(0.0f, 2.1f, 0.0f), kBoxGridSize * (kBoxSize.x + 0.1f), kBoxGridSize * (kBoxSize.z + 0.1f), 2);

			SpawnBoxesInGrid(layer2Onlyboxes, Math::Pose(Math::Vector3(0.0f, kBoxHeight + (kBoxSize.y + 0.1f), 0.0f), Math::Quaternion::Identity()), 2);
		}

		// Layer 3
		{
			layer3Floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3(0.0f, 4.2f, 0.0f), kBoxGridSize * (kBoxSize.x + 0.1f), kBoxGridSize * (kBoxSize.z + 0.1f), 3);

			SpawnBoxesInGrid(layer3Onlyboxes, Math::Pose(Math::Vector3(0.0f, kBoxHeight + 2.0f * (kBoxSize.y + 0.1f), 0.0f), Math::Quaternion::Identity()), 3);
		}

		// Layers 1, 2 and 3 don't collide with each other. Set is symmetric: Set(1, 2) also covers (2, 1).
		Quanta::PhysicsWorldOptions options = physicsWorld.GetWorldOptions();
		options.collisionMatrix.Set(1, 2, false);
		options.collisionMatrix.Set(1, 3, false);
		options.collisionMatrix.Set(2, 3, false);
		physicsWorld.SetWorldOptions(options);
	}

	void CollisionFiltering::SubmitDemo(RenderList& list)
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

	void CollisionFiltering::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("Each collider has a layer, and the world's collision matrix decides which layers collide. "
			"Here each colored layer collides only with itself and with layer 0 (the gray floor), "
			"so every grid of boxes falls through the other layers' platforms and lands on its own.");
		ImGui::Spacing();
		ImGui::BulletText("Blue: layer 1");
		ImGui::BulletText("Magenta: layer 2");
		ImGui::BulletText("Orange: layer 3");
	}

	void CollisionFiltering::SpawnBoxesInGrid(std::vector<Quanta::RigidbodyHandle>& list, const Quanta::Math::Pose& spawnPose, int layer)
	{
		using namespace Quanta;

		// Gaps between neighbors, so boxes don't start touching; and a small one above the surface.
		const float gapXZ = 0.1f * kBoxSize.x;
		const float gapY = 0.005f * kBoxSize.y;

		const float stepX = kBoxSize.x + gapXZ;
		const float stepZ = kBoxSize.z + gapXZ;

		for (int x = 0; x < kBoxGridSize; x++)
		{
			for (int z = 0; z < kBoxGridSize; z++)
			{
				// In the grid's own frame: centered on the origin in x and z, standing on y = 0.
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