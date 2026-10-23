#include "Restitution.h"

#include <Demo/Common/DemoUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// The width&length of the floor box
		constexpr float kFloorSize = 50.0f;

		constexpr float kBallRadius = 0.5f;

		const Quanta::Math::Vector3 kInitialAngularVelocity = { 45.0f, 0.0f, 0.0f };
	}

	Restitution::Restitution()
		: PhysicsDemo(Quanta::PhysicsWorldMemoryAllocationOptions::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		// Where the camera starts: beside the row.
		Application::context.cameraView.position = { -20.0f , 25.0f, 0.0f };
		Application::context.cameraView.target = { 0.0f, 5.0f, 0.0f };

		// Floor
		// Add material first
		const SurfaceMaterialDescription floorMatDesc(1.0f, 1.0f, 0.0f, 0.0f);
		const SurfaceMaterialHandle floorMatHandle = physicsWorld.Add(floorMatDesc);
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize, 0, floorMatHandle);

		// Balls
		float restitution = 0.2f;
		Math::Vector3 pos = { -(2.0f * kBallRadius + 0.1f) / 2.0f, kBallRadius + 1.0f, -4.0f };

		for (int i = 0; i < 5; i++)
		{
			// Add material first
			const SurfaceMaterialDescription matDesc(1.0f, 1.0f, restitution, 0.0f);
			const SurfaceMaterialHandle matHandle = physicsWorld.Add(matDesc);

			RigidbodyHandle ball = Utilities::SpawnSphere(&physicsWorld, Math::Pose(pos, Math::Quaternion::Identity()), kBallRadius, 0, matHandle);

			balls.push_back(ball);

			// Add label
			labels.push_back({ Math::Vector3(pos.x, pos.y + kBallRadius + 0.5f, pos.z), TextFormat("Restitution: %.1f", restitution) });

			pos.x += 2.0f * kBallRadius + 1.2f;
			restitution += 0.2f;
		}

	}

	void Restitution::Submit(RenderList& list)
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
}