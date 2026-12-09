#include "MeshBinding.h"

#include <Demo/Common/DemoUtilities.h>
#include <Rendering/MeshUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// The width&length of the floor box
		constexpr const float kFloorSize = 10.0f;

		const Quanta::Math::Pose kSoftbodySpawnPose = Quanta::Math::Pose(Quanta::Math::Vector3(0.0f, 5.0f, 0.0f), Quanta::Math::Quaternion::Identity());

		constexpr const float kSoftbodyScale = 1.0f;
		constexpr const char* kSurfaceMeshPath = "./resources/Q.glb";
		constexpr const char* kTetMeshPath = "./resources/QLow.msh";
	}

	MeshBinding::MeshBinding()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default()), softbody(0)
	{
		using namespace Quanta;

		Quanta::PhysicsWorldOptions options = physicsWorld.GetWorldOptions();
		options.solverSubsteps = 6;
		physicsWorld.SetWorldOptions(options);

		// Where the camera starts: beside the row.
		Application::context.cameraView.position = { 0.0f , 8.0f, 15.0f };
		Application::context.cameraView.target = { 0.0f, 0.0f, 0.0f };

		// Floor
		floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize);

		// Tet Mesh
		SoftbodyDescription softbodyDesc;
		SoftbodyBuildOutput build;
		QuantaRenderer::Demos::Utilities::ImportSoftbody(kTetMeshPath, kSoftbodyScale, 1.0f, softbodyDesc, &build);

		softbodyDesc.physicsMaterials[0].distanceConstraintCompliance = 0.1f;
		softbodyDesc.physicsMaterials[0].tetrahedronVolumeConstraintCompliance = 0.0f;


		// Surface Mesh
		surfaceMeshModel = LoadModel(kSurfaceMeshPath);

		// Scale model
		for (int i = 0; i < surfaceMeshModel.meshCount; i++)
			ScaleMesh(surfaceMeshModel.meshes[i], kSoftbodyScale);

		embeddings.resize(surfaceMeshModel.meshCount);

		for (int m = 0; m < surfaceMeshModel.meshCount; m++)
		{
			WeldMeshVertices(surfaceMeshModel.meshes[m]);
			embeddings[m].Bind(softbodyDesc,
				reinterpret_cast<const Quanta::Math::Vector3*>(surfaceMeshModel.meshes[m].vertices), surfaceMeshModel.meshes[m].vertexCount);
		}

		// Now add the body to the physics world
		softbody = physicsWorld.AddSoftbody(softbodyDesc, kSoftbodySpawnPose);

		//auto descPart = SoftbodyParticlesShapeDescription(softbody, 0.05f, false);
		auto descPart = SoftbodyTrianglesShapeDescription(softbody, build.shapeIndices, 0.02f, false);

		ShapeHandle shape = physicsWorld.AddSoftbodyTrianglesShape(descPart);

		// Add collider
		physicsWorld.AddCollider(ColliderDescription(softbody, shape));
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

				embeddings[m].Deform(reinterpret_cast<Quanta::Math::Vector3*>(mesh.vertices), physicsWorld.GetSoftbodyRef(softbody));
				SmoothShade(mesh);

				UpdateMeshBuffer(mesh, 0, mesh.vertices, mesh.vertexCount * 3 * sizeof(float), 0);   // positions
				UpdateMeshBuffer(mesh, 2, mesh.normals, mesh.vertexCount * 3 * sizeof(float), 0);    // normals

				// Submit for drawing
				list.meshes.push_back({ &mesh, MatrixIdentity(), ORANGE });
			}
		}
	}

	void MeshBinding::DrawDescription()
	{
		// Draw Description text of the scene.
		ImGui::SeparatorText("Description");

		ImGui::Text("Quanta provides helpers for binding surface mesh to simulated softbodies.");
	}

	::Vector3 ToRaylib(const Quanta::Math::Vector3& v)
	{
		return { v.x, v.y, v.z };
	}

	void MeshBinding::DrawDemoDebug()
	{
		if (showSimulationMesh)
		{
			const Quanta::SoftbodyRef ref = physicsWorld.GetSoftbodyRef(softbody);

			const Quanta::Collections::StridedSpan particlesPos = ref.GetParticlePositions();
			const int edgeCount = ref.GetDistanceConstraintCount();

			for (int i = 0; i < edgeCount; i++)
			{
				auto distanceConstraintRef = ref.GetDistanceConstraintRef(i);
				DrawLine3D(ToRaylib(particlesPos[distanceConstraintRef.GetParticleAIndex()]), ToRaylib(particlesPos[distanceConstraintRef.GetParticleBIndex()]), Fade(SKYBLUE, 0.6f));
			}
		}
	}

	void MeshBinding::DrawDemoGUI()
	{
		ImGui::SeparatorText("Visualization Options");

		ImGui::Checkbox("Show Render Mesh", &showRenderMesh);
		ImGui::Checkbox("Show Simulation Mesh", &showSimulationMesh);

		ImGui::Spacing();
	}
}