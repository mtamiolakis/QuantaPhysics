#include "MeshBinding.h"

namespace QuantaRenderer::Demos
{
	namespace qm = Quanta::Math;

	namespace
	{
		constexpr float kFloorSize = 10.0f;

		const qm::Pose kSpawnPose(qm::Vector3(0.0f, 5.0f, 0.0f), qm::Quaternion::Identity());

		// Simulated with the coarse tetrahedra, drawn with the detailed surface.
		constexpr const char* kTetMeshPath = "./resources/QLow.msh";
		constexpr const char* kSurfaceMeshPath = "./resources/Q.glb";
	}

	MeshBinding::MeshBinding()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		Quanta::PhysicsWorldOptions options = physicsWorld.GetWorldOptions();
		options.solverSubsteps = 6;
		physicsWorld.SetWorldOptions(options);

		Application::context.cameraView.position = { 0.0f, 8.0f, 15.0f };
		Application::context.cameraView.target = { 0.0f, 0.0f, 0.0f };

		floor = Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), kFloorSize, kFloorSize);

		Utilities::SkinnedSoftbodyOptions softbodyOptions;
		softbodyOptions.contactRadius = 0.02f;
		softbodyOptions.distanceCompliance = 0.1f;
		softbodyOptions.volumeCompliance = 0.0f;
		Utilities::SpawnSkinnedSoftbody(physicsWorld, kTetMeshPath, kSurfaceMeshPath, 1.0f, 1.0f, kSpawnPose, ORANGE, softbody, softbodyOptions);
	}

	MeshBinding::~MeshBinding()
	{
		UnloadModel(softbody.model);
	}

	void MeshBinding::SubmitDemo(RenderList& list)
	{
		SubmitColliderShape(list, floor, GRAY);

		if (showRenderMesh && softbody.body.IsValid())
			Utilities::SubmitSkinned(softbody, physicsWorld, list);
	}

	void MeshBinding::DrawDemoDebug()
	{
		if (!showSimulationMesh || !softbody.body.IsValid())
			return;

		// The tetrahedral mesh's edges: one per distance constraint.
		const Quanta::SoftbodyRef ref = physicsWorld.GetSoftbodyRef(softbody.body);
		const Quanta::Collections::StridedSpan particlesPos = ref.GetParticlePositions();

		for (int i = 0; i < ref.GetDistanceConstraintCount(); i++)
		{
			const auto edge = ref.GetDistanceConstraintRef(i);
			DrawLine3D(ToRaylib(particlesPos[edge.GetParticleAIndex()]), ToRaylib(particlesPos[edge.GetParticleBIndex()]), Fade(SKYBLUE, 0.6f));
		}
	}

	void MeshBinding::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("A softbody simulated as a coarse tetrahedral mesh (.msh) and drawn with a detailed surface mesh (.glb). "
			"TetrahedralMeshEmbedding binds each surface vertex to the tetrahedron it's in (or the nearest one), and moves it with the particles every frame.");
		ImGui::TextWrapped("Show the simulation mesh to see how few particles move the detailed surface.");
	}

	void MeshBinding::DrawDemoGUI()
	{
		ImGui::SeparatorText("Visualization Options");

		ImGui::Checkbox("Show render mesh", &showRenderMesh);
		ImGui::Checkbox("Show simulation mesh", &showSimulationMesh);
	}
}