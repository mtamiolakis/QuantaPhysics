#include "Restitution.h"

#include <Demo/Common/DemoUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// Width and length of the floor.
		constexpr float kFloorSize = 50.0f;

		constexpr float kBallRadius = 0.5f;
	}

	Restitution::Restitution()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		// Where the camera starts.
		Application::context.cameraView.position = { -20.0f , 25.0f, 0.0f };
		Application::context.cameraView.target = { 0.0f, 5.0f, 0.0f };

		// The floor's material has zero restitution and combines by Maximum, so each ball's own value is what acts.
		const SurfaceMaterialDescription floorMatDesc(0.0f, 0.0f, 0.0f, 0.0f, Quanta::CombineMode::Maximum, Quanta::CombineMode::Maximum, Quanta::CombineMode::Maximum);
		const SurfaceMaterialHandle floorMatHandle = physicsWorld.AddSurfaceMaterial(floorMatDesc);
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize, 0, floorMatHandle);

		// Balls in a row, dropped from 3 m, restitution 0.2 to 1.0.
		float restitution = 0.2f;
		Math::Vector3 pos = { -(2.0f * kBallRadius + 0.1f) / 2.0f, kBallRadius + 3.0f, -4.0f };

		for (int i = 0; i < 5; i++)
		{
			const SurfaceMaterialDescription matDesc(1.0f, 1.0f, restitution, 0.0f);
			const SurfaceMaterialHandle matHandle = physicsWorld.AddSurfaceMaterial(matDesc);

			balls.push_back(Utilities::SpawnSphere(&physicsWorld, Math::Pose(pos, Math::Quaternion::Identity()), kBallRadius, 0, matHandle));
			labels.push_back(TextFormat("Restitution: %.1f", restitution));

			pos.x += 2.0f * kBallRadius + 1.2f;
			restitution += 0.2f;
		}
	}

	void Restitution::SubmitDemo(RenderList& list)
	{
		// Floor
		SubmitColliderShape(list, floor, GRAY);

		// Balls, each with its label following it.
		for (size_t i = 0; i < balls.size(); i++)
		{
			SubmitRigidbodyColliderShapes(list, balls[i], ORANGE);

			Quanta::Math::Vector3 pos = physicsWorld.GetRigidbodyRef(balls[i]).GetPosition();
			pos.y += kBallRadius + 0.35f;
			SubmitLabel(list, pos, labels[i], WHITE);
		}
	}

	void Restitution::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("Balls dropped from 3 m, with restitution from 0.2 to 1.0: 0 stops dead, 1 bounces back to where it fell from. "
			"The floor's material combines by Maximum, so each ball's own restitution is what acts.");
	}
}