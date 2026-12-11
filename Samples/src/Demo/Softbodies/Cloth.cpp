#include "Cloth.h"

namespace QuantaRenderer::Demos
{
	namespace qm = Quanta::Math;

	namespace
	{
		constexpr float kFloorSize = 30.0f;

		constexpr int kClothCount = 5;
		constexpr float kClothMass = 0.5f;
		const qm::Vector3 kFirstClothPosition(0.0f, 5.0f, 0.0f);
		constexpr float kClothSpacing = 1.0f;   // m, upward

		// Simulated low resolution, drawn high resolution.
		constexpr const char* kClothSimulationPath = "./resources/ClothLargeLow.glb";
		constexpr const char* kClothRenderPath = "./resources/ClothLarge.glb";

		// A distinct color per index: hues spaced by the golden ratio, so neighbors differ strongly.
		Color IndexColor(int index)
		{
			const float hue = std::fmod((float)index * 0.618033988f, 1.0f) * 360.0f;
			return ColorFromHSV(hue, 0.65f, 0.95f);
		}
	}

	Cloth::Cloth()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		Quanta::PhysicsWorldOptions options = physicsWorld.GetWorldOptions();
		options.solverSubsteps = 6;
		physicsWorld.SetWorldOptions(options);

		Application::context.cameraView.position = { 0.0f, 8.0f, 15.0f };
		Application::context.cameraView.target = { 0.0f, 0.0f, 0.0f };

		floor = Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), kFloorSize, kFloorSize);

		ball = Utilities::SpawnSphere(&physicsWorld, qm::Pose(qm::Vector3(0.0f, 1.0f, 0.0f), qm::Quaternion::Identity()), 0.7f);
		physicsWorld.GetRigidbodyRef(ball).SetMass(5.0f);

		// Particles with self collision: the cloths fold onto themselves and each other without passing through.
		Utilities::SkinnedClothOptions clothOptions;
		clothOptions.collider = Utilities::ClothCollider::Particles;
		clothOptions.contactRadius = 0.07f;
		clothOptions.selfCollision = true;

		for (int i = 0; i < kClothCount; i++)
		{
			const qm::Pose pose(kFirstClothPosition + qm::Vector3(0.0f, i * kClothSpacing, 0.0f), qm::Quaternion::Identity());

			Utilities::SkinnedCloth cloth;
			if (Utilities::SpawnSkinnedCloth(physicsWorld, kClothSimulationPath, kClothRenderPath, kClothMass, pose, IndexColor(i), cloth, clothOptions))
				cloths.push_back(cloth);
		}
	}

	Cloth::~Cloth()
	{
		for (Utilities::SkinnedCloth& cloth : cloths)
			UnloadModel(cloth.model);
	}

	void Cloth::SubmitDemo(RenderList& list)
	{
		SubmitColliderShape(list, floor, GRAY);
		SubmitRigidbodyColliderShapes(list, ball, ORANGE);

		for (Utilities::SkinnedCloth& cloth : cloths)
			Utilities::SubmitSkinned(cloth, physicsWorld, list, true);
	}

	void Cloth::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("Five cloths dropped on a heavy ball. Each is simulated as a low resolution mesh and drawn as a high resolution one bound to its triangles. "
			"They collide with spheres on their particles, self collision included, so they drape over the ball and fold onto each other.");
	}
}