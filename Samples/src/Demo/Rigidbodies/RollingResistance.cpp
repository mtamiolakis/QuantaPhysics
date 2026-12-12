#include "RollingResistance.h"

#include <Demo/Common/DemoUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// Width and length of the floor.
		constexpr float kFloorSize = 50.0f;

		constexpr float kBallRadius = 0.5f;

		const Quanta::Math::Vector3 kInitialAngularVelocity = {45.0f, 0.0f, 0.0f};
	}

	RollingResistance::RollingResistance()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		// Where the camera starts.
		Application::context.cameraView.position = { -20.0f , 25.0f, 0.0f };
		Application::context.cameraView.target = { 0.0f, 5.0f, 0.0f };

		// The floor's material has zero rolling resistance and combines by Maximum, so each ball's own value is what acts.
		const SurfaceMaterialDescription floorMatDesc(0.0f, 0.0f, 0.0f, 0.0f, Quanta::CombineMode::Maximum, Quanta::CombineMode::Maximum, Quanta::CombineMode::Maximum);
		const SurfaceMaterialHandle floorMatHandle = physicsWorld.AddSurfaceMaterial(floorMatDesc);
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize, 0, floorMatHandle);

		// Balls in a row, spun on the floor, rolling resistance 0 to 0.8.
		float rollingResistance = 0.0f;
		Math::Vector3 pos = {- (2.0f * kBallRadius + 0.1f) / 2.0f, kBallRadius + 0.01f, -4.0f};

		for (int i = 0; i < 5; i++)
		{
			const SurfaceMaterialDescription matDesc(1.0f, 1.0f, 0.0f, rollingResistance);
			const SurfaceMaterialHandle matHandle = physicsWorld.AddSurfaceMaterial(matDesc);

			RigidbodyHandle ball = Utilities::SpawnSphere(&physicsWorld, Math::Pose(pos, Math::Quaternion::Identity()), kBallRadius, 0, matHandle);

			// A spin: friction with the floor turns it into rolling.
			physicsWorld.GetRigidbodyRef(ball).SetAngularVelocity(kInitialAngularVelocity);
			balls.push_back(ball);

			labels.push_back({ Math::Vector3(pos.x, pos.y + kBallRadius + 0.5f, pos.z), TextFormat("Rolling Resistance: %.1f", rollingResistance)});
			
			pos.x += 2.0f * kBallRadius + 1.2f;
			rollingResistance += 0.2f;
		}
	}

	void RollingResistance::SubmitDemo(RenderList& list)
	{
		// Floor
		SubmitColliderShape(list, floor, GRAY);

		// Balls
		for (Quanta::RigidbodyHandle handle : balls)
		{
			SubmitRigidbodyColliderShapes(list, handle, ORANGE);
		}

		// Labels
		for (Label& label : labels)
		{
			SubmitLabel(list, label.position, label.text, WHITE);
		}
	}

	void RollingResistance::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("Balls spun on the floor, with rolling resistance from 0 to 0.8. Without it a ball rolls on forever; "
			"with it, the ball slows to a stop sooner the higher the value. The floor's material combines by Maximum, so each ball's own value is what acts.");
	}
}