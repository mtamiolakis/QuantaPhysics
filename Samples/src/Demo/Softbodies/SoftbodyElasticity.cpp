#include "SoftbodyElasticity.h"

#include <Demo/Common/DemoUtilities.h>

#include <imgui.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		namespace qm = Quanta::Math;

		constexpr const char* kJellyPath = "./resources/Jelly.msh";
		constexpr const char* kJellyMeshPath = "./resources/Jelly.glb";
		constexpr float kJellyScale = 0.3f;
		constexpr float kJellyMass = 1.0f;
		constexpr float kContactRadius = 0.03f;
		constexpr float kSpacing = 1.5f;

		// The file is z-up: stood up so that z points up the world's y.
		const qm::Quaternion kStandUp = qm::Quaternion::FromEulerDegrees(-90.0f, 0.0f, 0.0f);
		constexpr float kSpawnHeight = 0.5f;

		constexpr float kDistanceCompliance = 0.2f;
		constexpr float kVolumeCompliance = 0.00000001f;

		constexpr float kYoungModulus = 50000.0f;
		constexpr float kPoissonRatio = 0.45f;
	}

	SoftbodyElasticity::SoftbodyElasticity()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		Application::context.cameraView.position = { 0.0f, 2.5f, 4.5f };
		Application::context.cameraView.target = { 0.0f, 0.5f, 0.0f };

		auto opts = physicsWorld.GetWorldOptions();
		opts.solverSubsteps = 6;
		physicsWorld.SetWorldOptions(opts);

		floor = Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), 20.0f, 20.0f);

		Utilities::SkinnedSoftbodyOptions volumeOptions;
		volumeOptions.contactRadius = kContactRadius;
		volumeOptions.distanceCompliance = kDistanceCompliance;
		volumeOptions.volumeCompliance = kVolumeCompliance;
		volumeOptions.contactRadius = 0.01f;

		Utilities::SpawnSkinnedSoftbody(physicsWorld, kJellyPath, kJellyMeshPath, kJellyScale, kJellyMass,
			qm::Pose(qm::Vector3(-0.5f * kSpacing, kSpawnHeight, 0.0f), kStandUp), ::SKYBLUE, volumeJelly, volumeOptions);

		// The same tetrahedra, with an elasticity constraint each instead of the edges and volumes.
		Utilities::SkinnedSoftbodyOptions elasticityOptions;
		elasticityOptions.build.edgeConstraints = false;
		elasticityOptions.build.volumeConstraints = false;
		elasticityOptions.build.elasticityConstraints = true;
		elasticityOptions.contactRadius = kContactRadius;
		elasticityOptions.youngModulus = kYoungModulus;
		elasticityOptions.poissonRatio = kPoissonRatio;
		elasticityOptions.contactRadius = 0.01f;

		Utilities::SpawnSkinnedSoftbody(physicsWorld, kJellyPath, kJellyMeshPath, kJellyScale, kJellyMass,
			qm::Pose(qm::Vector3(0.5f * kSpacing, kSpawnHeight, 0.0f), kStandUp), ::PINK, elasticityJelly, elasticityOptions);
	}

	SoftbodyElasticity::~SoftbodyElasticity()
	{
		UnloadModel(volumeJelly.model);
		UnloadModel(elasticityJelly.model);
	}

	void SoftbodyElasticity::Submit(RenderList& list)
	{
		SubmitColliderShape(list, floor, GRAY);

		if (volumeJelly.body.IsValid())
			Utilities::SubmitSkinned(volumeJelly, physicsWorld, list);
		if (elasticityJelly.body.IsValid())
			Utilities::SubmitSkinned(elasticityJelly, physicsWorld, list);
	}

	void SoftbodyElasticity::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("The same jelly twice. Left (blue): edge and volume constraints. "
			"Right (pink): tetrahedron elasticity constraints, set by Young's modulus and Poisson ratio.");
		ImGui::TextWrapped("Ctrl + click a jelly to change its material in the Inspector.");
	}
}
