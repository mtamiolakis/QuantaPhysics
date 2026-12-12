#include "Pyramid.h"

#include <Demo/Common/DemoUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// Each box: wide and deep, half as tall.
		const Quanta::Math::Vector3 kPyramidBoxSize(1.0f, 0.5f, 1.0f);

		// Width and length of the floor.
		constexpr float kFloorSize = 100.0f;
	}

	Pyramid::Pyramid()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		// Where the camera starts.
		Application::context.cameraView.position = { 0.0f , 15.0f, 35.0f };
		Application::context.cameraView.target = { 0.0f, 5.0f, 0.0f };

		Quanta::PhysicsWorldOptions options = physicsWorld.GetWorldOptions();
		options.solverSubsteps = 12;
		physicsWorld.SetWorldOptions(options);

		// Floor
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize);

		SpawnPyramid(Math::Pose(Math::Vector3::Zero(), Math::Quaternion::Identity()), 50);
	}

	void Pyramid::SubmitDemo(RenderList& list)
	{
		// Floor
		SubmitColliderShape(list, floor, GRAY);

		// Boxes
		for (int i = 0; i < boxes.size(); i++)
		{
			SubmitRigidbodyColliderShapes(list, boxes[i], ORANGE);
		}
	}

	void Pyramid::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("A pyramid of 1275 boxes, 50 at the base, solved with 12 substeps. It stands still under its own weight, without sliding apart.");
	}

	void Pyramid::SpawnPyramid(const Quanta::Math::Pose& spawnPose, int baseSize)
	{
		using namespace Quanta;

		// Small gaps, so boxes start apart and settle onto each other instead of starting in contact.
		const float gapX = 0.01f * kPyramidBoxSize.x;
		const float gapY = 0.005f * kPyramidBoxSize.y;

		const float stepX = kPyramidBoxSize.x + gapX;
		const float stepY = kPyramidBoxSize.y + gapY;

		// Row 0 is the base; each row above has one box less and sits centered on the row below.
		for (int row = 0; row < baseSize; row++)
		{
			const int count = baseSize - row;

			for (int i = 0; i < count; i++)
			{
				// In the pyramid's own frame: centered on x = 0, standing on y = 0.
				const Math::Vector3 local(
					(i - 0.5f * (count - 1)) * stepX,
					0.5f * kPyramidBoxSize.y + gapY + row * stepY,
					0.0f);

				const Math::Pose pose(spawnPose.LocalToWorld(local), spawnPose.rotation);
				boxes.push_back(Utilities::SpawnCube(&physicsWorld, pose, kPyramidBoxSize));
			}
		}
	}
}