#include "Hammock.h"

#include <random>

namespace QuantaRenderer::Demos
{
	namespace qm = Quanta::Math;

	namespace
	{
		constexpr float kFloorSize = 30.0f;

		constexpr float kHammockHeight = 5.0f;
		constexpr float kHammockSpacing = 5.0f;   // m, along x
		constexpr float kHammockMass = 2.0f;
		constexpr float kDropHeight = 6.0f;

		// Simulated low resolution, drawn high resolution.
		constexpr const char* kClothSimulationPath = "./resources/ClothLargeLow.glb";
		constexpr const char* kClothRenderPath = "./resources/ClothLarge.glb";

		constexpr const char* kRockMeshPath = "./resources/Rock.glb";
	}

	Hammock::Hammock()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		Quanta::PhysicsWorldOptions options = physicsWorld.GetWorldOptions();
		options.solverSubsteps = 6;
		physicsWorld.SetWorldOptions(options);

		Application::context.cameraView.position = { 0.0f, 11.0f, 13.0f };
		Application::context.cameraView.target = { 0.0f, 5.0f, 0.0f };

		floor = Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), kFloorSize, kFloorSize);

		// Middle: balls.
		for (int i = 0; i < 3; i++)
		{
			const qm::Pose pose(qm::Vector3(0.0f, kDropHeight + 0.7f * i, 0.0f), qm::Quaternion::Identity());
			rigidbodies.push_back(Utilities::SpawnSphere(&physicsWorld, pose, 0.3f));
			physicsWorld.GetRigidbodyRef(rigidbodies.back()).SetMass(0.5f);
		}
		SpawnHammock(qm::Vector3(0.0f, kHammockHeight, 0.0f), SKYBLUE);

		// Right: cubes.
		for (int i = 0; i < 3; i++)
		{
			const qm::Pose pose(qm::Vector3(kHammockSpacing, kDropHeight + 0.7f * i, 0.0f), qm::Quaternion::Identity());
			rigidbodies.push_back(Utilities::SpawnCube(&physicsWorld, pose, qm::Vector3(0.5f, 0.5f, 0.5f)));
			physicsWorld.GetRigidbodyRef(rigidbodies.back()).SetMass(0.5f);
		}
		SpawnHammock(qm::Vector3(kHammockSpacing, kHammockHeight, 0.0f), PINK);

		// Left: small rocks of random sizes, heavier the bigger. Seeded: the same rocks every run.
		std::mt19937 random{ 12345 };
		std::uniform_real_distribution<float> sizeRange(0.05f, 0.2f);

		float y = kDropHeight;
		for (int i = 0; i < 15; i++)
		{
			const float size = sizeRange(random);
			const float mass = 0.05f + 0.5f * size;

			rigidbodies.push_back(Utilities::SpawnConvexHull(&physicsWorld, kRockMeshPath, qm::Pose(qm::Vector3(-kHammockSpacing, y, 0.0f), qm::Quaternion::Identity()), size, mass));
			y += size + 0.1f;
		}
		SpawnHammock(qm::Vector3(-kHammockSpacing, kHammockHeight, 0.0f), LIME);
	}

	Hammock::~Hammock()
	{
		for (Utilities::SkinnedCloth& hammock : hammocks)
			UnloadModel(hammock.model);
	}

	void Hammock::SpawnHammock(const qm::Vector3& position, Color color)
	{
		// Pinned at its four corners: the particles furthest out along each diagonal of the XZ plane.
		Utilities::SkinnedClothOptions clothOptions;
		clothOptions.pinDirections = { qm::Vector3(1.0f, 0.0f, 1.0f), qm::Vector3(1.0f, 0.0f, -1.0f), qm::Vector3(-1.0f, 0.0f, 1.0f), qm::Vector3(-1.0f, 0.0f, -1.0f) };

		Utilities::SkinnedCloth hammock;
		if (Utilities::SpawnSkinnedCloth(physicsWorld, kClothSimulationPath, kClothRenderPath, kHammockMass, qm::Pose(position, qm::Quaternion::Identity()), color, hammock, clothOptions))
			hammocks.push_back(hammock);
	}

	void Hammock::SubmitDemo(RenderList& list)
	{
		SubmitColliderShape(list, floor, GRAY);

		for (const Quanta::RigidbodyHandle body : rigidbodies)
			SubmitRigidbodyColliderShapes(list, body, ORANGE);

		for (Utilities::SkinnedCloth& hammock : hammocks)
			Utilities::SubmitSkinned(hammock, physicsWorld, list, true);
	}

	void Hammock::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("Three hammocks: cloths pinned at their four corners, with balls, cubes and rocks dropped on them. "
			"The cloths collide with their triangles, and the coupling is two way: the bodies stretch the cloth, and the cloth holds them up.");
	}
}