#include "AxisLocks.h"

#include <Demo/Common/DemoUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		constexpr float kBucketWidth = 10.0f;
		constexpr float kWallHeight = 8.5f;
		constexpr int kColumns = 8;
		constexpr int kRows = 15;

		constexpr float kShelfX = 14.0f;
	}

	AxisLocks::AxisLocks()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		Application::context.cameraView.position = { 7.0f, 7.0f, 30.0f };
		Application::context.cameraView.target = { 7.0f, 4.0f, 0.0f };

		// Bucket: a floor and two walls.
		statics.push_back(Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kBucketWidth, 2.0f));

		const ShapeHandle wall = physicsWorld.AddBoxShape(BoxDescription(Math::Vector3(0.5f, kWallHeight, 2.0f)));
		for (const float x : { -0.5f * kBucketWidth, 0.5f * kBucketWidth })
			statics.push_back(physicsWorld.AddCollider(ColliderDescription(wall, Math::Pose(Math::Vector3(x, 0.5f * kWallHeight, 0.0f), Math::Quaternion::Identity()))));

		// Shapes in the XY plane: no motion along Z, no turning about X or Y.
		MotionLocks plane;
		plane.linearZ = true;
		plane.angularX = true;
		plane.angularY = true;

		for (int row = 0; row < kRows; row++)
		{
			for (int column = 0; column < kColumns; column++)
			{
				const float x = -0.5f * kBucketWidth + 1.0f + column * (kBucketWidth - 2.0f) / (kColumns - 1);
				const Math::Pose pose(Math::Vector3(x, 2.0f + row * 1.2f, 0.0f), Math::Quaternion::FromEulerDegrees(0.0f, 0.0f, 25.0f * (row + column)));

				RigidbodyHandle body;
				switch ((row + column) % 3)
				{
				case 0:  body = Utilities::SpawnCube(&physicsWorld, pose, Math::Vector3(0.8f, 0.6f, 0.8f)); break;
				case 1:  body = Utilities::SpawnSphere(&physicsWorld, pose, 0.4f); break;
				default: body = Utilities::SpawnCapsule(&physicsWorld, pose, 0.25f, 0.6f); break;
				}

				physicsWorld.GetRigidbodyRef(body).SetMotionLocks(plane);
				planeBodies.push_back(body);
			}
		}

		// Shelf: one box per lock, and a free one to compare.
		statics.push_back(Utilities::SpawnFloor(&physicsWorld, Math::Vector3(kShelfX, 0.0f, 0.0f), 16.0f, 4.0f));

		const char* names[] = { "Free", "Linear X", "Linear Y", "Linear Z", "Angular X", "Angular Y", "Angular Z" };
		for (int i = 0; i < 7; i++)
		{
			const Math::Pose pose(Math::Vector3(kShelfX - 6.0f + 2.0f * i, 0.5f, 0.0f), Math::Quaternion::Identity());
			const RigidbodyHandle body = Utilities::SpawnUnitCube(&physicsWorld, pose);

			if (i > 0)
			{
				MotionLocks locks;
				bool* axes[] = { &locks.linearX, &locks.linearY, &locks.linearZ, &locks.angularX, &locks.angularY, &locks.angularZ };
				*axes[i - 1] = true;
				physicsWorld.GetRigidbodyRef(body).SetMotionLocks(locks);
			}

			shelfBodies.push_back(body);
			shelfLabels.push_back(names[i]);
		}
	}

	void AxisLocks::SubmitDemo(RenderList& list)
	{
		for (const Quanta::ColliderHandle collider : statics)
			SubmitColliderShape(list, collider, GRAY);

		for (const Quanta::RigidbodyHandle body : planeBodies)
			SubmitRigidbodyColliderShapes(list, body, ORANGE);

		for (size_t i = 0; i < shelfBodies.size(); i++)
		{
			SubmitRigidbodyColliderShapes(list, shelfBodies[i], i == 0 ? SKYBLUE : ORANGE);

			Quanta::Math::Vector3 position = physicsWorld.GetRigidbodyRef(shelfBodies[i]).GetPosition();
			position.y += 1.0f;
			SubmitLabel(list, position, shelfLabels[i], WHITE);
		}
	}

	void AxisLocks::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("Left: a bucket of shapes locked to the XY plane, as in a 2D game: they move only along x and y and turn only about z.");
		ImGui::TextWrapped("Right: one box per motion lock, and a free one (blue) to compare. Grab them to feel what each lock holds.");
	}
}
