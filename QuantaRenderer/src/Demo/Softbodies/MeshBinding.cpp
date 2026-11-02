#include "MeshBinding.h"

#include <Demo/Common/DemoUtilities.h>
#include <Rendering/MeshUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// The width&length of the floor box
		constexpr const float kFloorSize = 10.0f;

		const Quanta::Math::Pose kSoftbodySpawnPose = Quanta::Math::Pose(Quanta::Math::Vector3(0.0f, 5.0f, 0.0f), Quanta::Math::Quaternion::Euler(-90.0f, 0.0f, 0.0f));

		constexpr const char* kSurfaceMeshPath = "./resources/Jelly.glb";

		constexpr const char* kTetMeshPath = "./resources/Jelly_low.msh";
	}

	MeshBinding::MeshBinding()
		: PhysicsDemo(Quanta::PhysicsWorldMemoryAllocationOptions::Default(), Quanta::PhysicsWorldOptions::Default()), softbody(0)
	{
		using namespace Quanta;

		physicsWorld.options.solverSubsteps = 6;

		// Where the camera starts: beside the row.
		Application::context.cameraView.position = { 0.0f , 8.0f, 15.0f };
		Application::context.cameraView.target = { 0.0f, 0.0f, 0.0f };

		// Floor
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize);

		// Tet Mesh
		SoftbodyDescription softbodyDesc;
		QuantaRenderer::Demos::Utilities::ImportSoftbody(kTetMeshPath, 1.0f, 1.0f, softbodyDesc);

		softbodyDesc.physicsMaterials[0].distanceConstraintCompliance = 0.15f;
		softbodyDesc.physicsMaterials[0].volumeConstraintCompliance = 0.001f;


		// Surface Mesh
		surfaceMeshModel = LoadModel(kSurfaceMeshPath);

		embeddings.resize(surfaceMeshModel.meshCount);

		for (int m = 0; m < surfaceMeshModel.meshCount; m++)
		{
			WeldMeshVertices(surfaceMeshModel.meshes[m]);
			embeddings[m].Bind(softbodyDesc,
				reinterpret_cast<const Quanta::Math::Vector3*>(surfaceMeshModel.meshes[m].vertices), surfaceMeshModel.meshes[m].vertexCount);
		}

		// Now add the body to the physics world
		softbody = physicsWorld.Add(softbodyDesc, kSoftbodySpawnPose);

		auto descPart = SoftbodyParticlesShapeDescription(softbody, 0.05f);

		ShapeHandle shape = physicsWorld.Add(descPart);

		// Add collider
		physicsWorld.Add(ColliderDescription(softbody, shape));
	}

	MeshBinding::~MeshBinding()
	{
		UnloadModel(surfaceMeshModel);
	}

	void MeshBinding::Submit(RenderList& list)
	{
		// Floor
		SubmitColliderShape(list, floor, GRAY);

		// Softbody
		if (showRenderMesh)
		{
			// Update embedded mesh
			for (int m = 0; m < surfaceMeshModel.meshCount; m++)
			{
				Mesh& mesh = surfaceMeshModel.meshes[m];

				embeddings[m].Deform(reinterpret_cast<Quanta::Math::Vector3*>(mesh.vertices), softbody, physicsWorld.softbodies);
				SmoothShade(mesh);

				UpdateMeshBuffer(mesh, 0, mesh.vertices, mesh.vertexCount * 3 * sizeof(float), 0);   // positions
				UpdateMeshBuffer(mesh, 2, mesh.normals, mesh.vertexCount * 3 * sizeof(float), 0);    // normals

				// Submit for drawing
				list.meshes.push_back({ &mesh, MatrixIdentity(), ORANGE });
			}
		}
	}

	void MeshBinding::DrawHelpGUI()
	{
		// Draw Description text of the scene.
		ImGui::SeparatorText("Description");

		ImGui::Text("Quanta provides helpers for binding surface mesh to simulated softbodies.");

		PhysicsDemo::DrawHelpGUI();
	}

	::Vector3 ToRaylib(const Quanta::Math::Vector3& v)
	{
		return { v.x, v.y, v.z };
	}

	void MeshBinding::DrawDebug()
	{
		if (showSimulationMesh)
		{
			const Quanta::SoftbodyRef ref = const_cast<Quanta::PhysicsWorld&>(physicsWorld).GetReference(softbody);

			const Quanta::Particle* particles = ref.GetInternalParticles();
			const Quanta::DistanceConstraint* edges = ref.GetInternalDistanceConstraints();
			const int edgeCount = ref.DistanceConstraintCount();

			for (int i = 0; i < edgeCount; i++)
				DrawLine3D(ToRaylib(particles[edges[i].a].pos), ToRaylib(particles[edges[i].b].pos), Fade(SKYBLUE, 0.6f));
		}
	}

	void MeshBinding::DrawGUI()
	{
		PhysicsDemo::DrawGUI();

		ImGui::SeparatorText("Visualization Options");

		ImGui::Checkbox("Show Render Mesh", &showRenderMesh);
		ImGui::Checkbox("Show Simulation Mesh", &showSimulationMesh);

		ImGui::Spacing();
	}
}