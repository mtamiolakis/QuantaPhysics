#include "Restitution.h"

#include <Demo/Common/DemoUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// The width&length of the floor box
		constexpr float kFloorSize = 50.0f;

		constexpr float kBallRadius = 0.5f;
	}

	Restitution::Restitution()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		// Where the camera starts: beside the row.
		Application::context.cameraView.position = { -20.0f , 25.0f, 0.0f };
		Application::context.cameraView.target = { 0.0f, 5.0f, 0.0f };

		// Floor
		// Add material first, set Combine Mode to Maximum so that only the ball's value (>0) affects the result
		const SurfaceMaterialDescription floorMatDesc(0.0f, 0.0f, 0.0f, 0.0f, Quanta::CombineMode::Maximum, Quanta::CombineMode::Maximum, Quanta::CombineMode::Maximum);
		const SurfaceMaterialHandle floorMatHandle = physicsWorld.AddSurfaceMaterial(floorMatDesc);
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize, 0, floorMatHandle);


		// Balls
		float restitution = 0.2f;
		Math::Vector3 pos = { -(2.0f * kBallRadius + 0.1f) / 2.0f, kBallRadius + 3.0f, -4.0f };

		for (int i = 0; i < 5; i++)
		{
			// Add material first
			const SurfaceMaterialDescription matDesc(1.0f, 1.0f, restitution, 0.0f);
			const SurfaceMaterialHandle matHandle = physicsWorld.AddSurfaceMaterial(matDesc);

			RigidbodyHandle ball = Utilities::SpawnSphere(&physicsWorld, Math::Pose(pos, Math::Quaternion::Identity()), kBallRadius, 0, matHandle);

			balls.push_back(ball);

			// Add label
			labels.push_back({ Math::Vector3::Zero(), TextFormat("Restitution: %.1f", restitution)});

			pos.x += 2.0f * kBallRadius + 1.2f;
			restitution += 0.2f;
		}

	}

	void Restitution::Submit(RenderList& list)
	{
		// Floor
		SubmitColliderShape(list, floor, GRAY);

		// Balls
		for (int i=0; i<balls.size(); i++)
		{
			SubmitRigidbodyColliderShapes(list, balls[i], ORANGE);

			const Quanta::RigidbodyRef b = physicsWorld.GetRigidbodyRef(balls[i]);
			Quanta::Math::Vector3 pos = b.GetPosition();
			pos.y += kBallRadius + 0.35f;
			SubmitLabel(list, pos, labels[i].text, WHITE);
		}

	}
}