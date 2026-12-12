#include "Dominoes.h"

#include <Demo/Common/DemoUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// A domino: thin along the row (x), tall (y), wide (z). In meters.
		const Quanta::Math::Vector3 kDominoSize(0.1f, 1.0f, 0.5f);
		constexpr float kDominoMass = 1.0f;

		constexpr int kDominoCount = 20;

		// Between neighboring dominoes. Less than the height, so each one reaches the next.
		constexpr float kDominoSpacing = 0.5f;

		// The first domino leans this far (degrees) towards the row, so it starts falling.
		constexpr float kFirstTilt = 15.0f;

		// Dominoes start this far above the floor, not touching it.
		constexpr float kGap = 0.0012f;

		// Width and length of the floor.
		constexpr float kFloorSize = 15.0f;
	}

	Dominoes::Dominoes()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		// Where the camera starts: beside the row.
		Application::context.cameraView.position = { 0.0f , 3.5f, 10.0f };
		Application::context.cameraView.target = { 0.0f, 0.5f, 0.0f };

		// Floor
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize);

		// The row, centered on the origin.
		const float startX = -0.5f * (kDominoCount - 1) * kDominoSpacing;

		// The first domino leans towards the row, resting on its front bottom edge.
		{
			const float tilt = kFirstTilt * Math::kDegToRad;
			const float halfThickness = 0.5f * kDominoSize.x;
			const float halfHeight = 0.5f * kDominoSize.y;

			// It turns around the bottom edge on the row's side.
			const float pivotX = startX + halfThickness;

			// Its center, (-halfThickness, halfHeight) from the pivot, turned by the tilt.
			const Math::Vector3 center(
				pivotX - halfThickness * cosf(tilt) + halfHeight * sinf(tilt),
				halfThickness * sinf(tilt) + halfHeight * cosf(tilt) + kGap,
				0.0f);

			dominoes.push_back(Utilities::SpawnCube(&physicsWorld, Math::Pose(center, Math::Quaternion::FromEulerDegrees(0.0f, 0.0f, -kFirstTilt)), kDominoSize));
		}

		// The rest stand upright.
		for (int i = 1; i < kDominoCount; i++)
		{
			const Math::Vector3 center(startX + i * kDominoSpacing, 0.5f * kDominoSize.y + kGap, 0.0f);
			dominoes.push_back(Utilities::SpawnCube(&physicsWorld, Math::Pose(center, Math::Quaternion::Identity()), kDominoSize));
		}
	}

	void Dominoes::SubmitDemo(RenderList& list)
	{
		// Floor
		SubmitColliderShape(list, floor, GRAY);

		// Dominoes
		for (int i = 0; i < dominoes.size(); i++)
		{
			SubmitRigidbodyColliderShapes(list, dominoes[i], ORANGE);
		}
	}

	void Dominoes::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("A row of 20 dominoes. The first one leans over and starts falling, toppling the rest one by one.");
	}
}