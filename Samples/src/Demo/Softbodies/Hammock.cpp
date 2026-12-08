#include "Hammock.h"

#include <Demo/Common/DemoUtilities.h>
#include <Rendering/MeshUtilities.h>

#include <random>

namespace QuantaRenderer::Demos
{
	namespace
	{
		// The width&length of the floor box
		constexpr const float kFloorSize = 30.0f;


		constexpr const float kSoftbodyScale = 1.0f;
		const Quanta::Math::Pose kClothSpawnPose = Quanta::Math::Pose(Quanta::Math::Vector3(0.0f, 5.0f, 0.0f), Quanta::Math::Quaternion::Identity());
		constexpr const char* kClothSimulationPath = "./resources/ClothLargeLow.glb";
		constexpr const char* kClothRenderPath = "./resources/ClothLarge.glb";

		constexpr const char* kRockMeshPath = "./resources/Rock.glb";

		// A distinct color per index: hues spaced by the golden ratio, so neighbours differ strongly.
		inline Color IndexColor(uint32_t index, float saturation = 0.65f, float value = 0.95f)
		{
			const float hue = std::fmod((float)index * 0.618033988f, 1.0f) * 360.0f;
			return ColorFromHSV(hue, saturation, value);
		}
	}

	Hammock::Hammock()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;
		namespace qm = Quanta::Math;

		Quanta::PhysicsWorldOptions options = physicsWorld.GetWorldOptions();
		options.solverSubsteps = 6;
		physicsWorld.SetWorldOptions(options);

		// Where the camera starts: beside the row.
		Application::context.cameraView.position = { 0.0f , 11.0f, 13.0f };
		Application::context.cameraView.target = { 0.0f, 5.0f, 0.0f };

		// Floor
		staticColliders.push_back(Utilities::SpawnFloor(&physicsWorld, Math::Vector3::Zero(), kFloorSize, kFloorSize));

		// --- Cloth 1 ---
		// Ball
		qm::Vector3 spawnPos = { 0.0f, 6.0f, 0.0f };
		for (int i = 0; i < 3; i++)
		{
			rigidbodies.push_back(Utilities::SpawnSphere(&physicsWorld, qm::Pose(spawnPos, qm::Quaternion::Identity()), 0.3f));
			physicsWorld.GetRigidbodyRef(rigidbodies[rigidbodies.size() - 1]).SetMass(0.5f);
			spawnPos.y += 0.7f;
		}

		// Cloth
		qm::Pose clothSpawnPose = kClothSpawnPose;
		SpawnCloth(kClothSimulationPath, kClothRenderPath, kClothSpawnPose);


		// --- Cloth 2 ---
		// Cubes
		spawnPos = { 5.0f, 6.0f, 0.0f };
		for (int i = 0; i < 3; i++)
		{
			rigidbodies.push_back(Utilities::SpawnCube(&physicsWorld, qm::Pose(spawnPos, qm::Quaternion::Identity()), { 0.5f, .5f, .5f }));
			physicsWorld.GetRigidbodyRef(rigidbodies[rigidbodies.size() - 1]).SetMass(0.5f);
			spawnPos.y += 0.7f;
		}

		// Cloth
		clothSpawnPose.position.x = 5.0f;
		SpawnCloth(kClothSimulationPath, kClothRenderPath, clothSpawnPose);

		// --- Cloth 3 ---
		// Rocks
		std::mt19937 random{ 12345 };
		std::uniform_real_distribution<float> sizeRange(0.05f, 0.2f);

		spawnPos = { -5.0f, 6.0f, 0.0f };
		for (int i = 0; i < 15; i++)
		{
			const float size = sizeRange(random);
			const float t = (size - 0.1f) / (0.3f - 0.1f);   // 0 for the smallest, 1 for the largest
			const float mass = 0.1f + t * (0.2f - 0.1f);

			rigidbodies.push_back(Utilities::SpawnConvexHull(&physicsWorld, kRockMeshPath, qm::Pose(spawnPos, qm::Quaternion::Identity()), size, mass));
			spawnPos.y += size + 0.1f;
		}

		// Cloth
		clothSpawnPose.position.x = -5.0f;
		SpawnCloth(kClothSimulationPath, kClothRenderPath, clothSpawnPose);
	}

	Hammock::~Hammock()
	{
		for (Model& m : surfaceMeshModels)
			UnloadModel(m);
	}

	void Hammock::Submit(RenderList& list)
	{
		// Static colliders
		for (auto col : staticColliders)
			SubmitColliderShape(list, col, GRAY);

		// Rigidbodies
		for (auto rb : rigidbodies)
			SubmitRigidbodyColliderShapes(list, rb, ORANGE);

		// Softbodies
		for (auto sb : softbodies)
			SubmitSoftbodyColliderShapes(list, sb, ORANGE);

		// Cloths
		for (int i = 0; i < surfaceMeshModels.size(); i++)
		{
			if (!cloths[i].IsValid())
				continue;

			for (int m = 0; m < surfaceMeshModels[i].meshCount; m++)
			{
				Mesh& mesh = surfaceMeshModels[i].meshes[m];

				clothEmbeddings[i][m].Deform(reinterpret_cast<Quanta::Math::Vector3*>(mesh.vertices), physicsWorld.GetSoftbodyRef(cloths[i]));
				SmoothShade(mesh);

				UpdateMeshBuffer(mesh, 0, mesh.vertices, mesh.vertexCount * 3 * sizeof(float), 0);   // positions
				UpdateMeshBuffer(mesh, 2, mesh.normals, mesh.vertexCount * 3 * sizeof(float), 0);    // normals

				list.meshes.push_back({ &mesh, MatrixIdentity(), IndexColor(i), true });
			}
		}
	}

	void Hammock::DrawDescription()
	{
		// Draw Description text of the scene.
		ImGui::SeparatorText("Description");

		ImGui::Text("Quanta provides helpers for binding surface mesh to simulated softbodies.");
	}

	void Hammock::DrawDemoGUI()
	{
	}

	void Hammock::SpawnCloth(const char* clothSimPath, const char* clothRenderMeshPath, Quanta::Math::Pose spawnPose)
	{
		using namespace Quanta;
		namespace qm = Quanta::Math;

		// Cloth

		// 1. Simulation mesh (low resolution)
		Model simulationModel = LoadModel(kClothSimulationPath);
		Mesh& simulationMesh = simulationModel.meshes[0];
		WeldMeshVertices(simulationMesh);

		const qm::Vector3* vertices = reinterpret_cast<const qm::Vector3*>(simulationMesh.vertices);
		std::vector<uint32_t> indices(simulationMesh.indices, simulationMesh.indices + simulationMesh.triangleCount * 3);

		SoftbodyDescription clothDesc;
		SoftbodyBuildOutput clothBuild;
		ClothOptions clothOptions;
		clothOptions.mass = 2.0f;
		if (ClothBuilder::Build({ vertices, simulationMesh.vertexCount }, indices, clothOptions, clothDesc, &clothBuild) == ClothResult::Success)
		{
			const std::vector<uint32_t>& clothTriangles = clothBuild.shapeIndices;

			// 2. Render mesh (high resolution), bound in the same local space as the description, before spawning
			int modelIndex = surfaceMeshModels.size();
			surfaceMeshModels.push_back(LoadModel(kClothRenderPath));
			int meshCount = surfaceMeshModels[modelIndex].meshCount;
			clothEmbeddings.push_back(std::vector<Quanta::Utilities::TriangleMeshEmbedding>());
			clothEmbeddings[modelIndex].resize(meshCount);

			for (int m = 0; m < surfaceMeshModels[modelIndex].meshCount; m++)
			{
				WeldMeshVertices(surfaceMeshModels[modelIndex].meshes[m]);   // Indexed, with a dynamic buffer for the per-frame update
				clothEmbeddings[modelIndex][m].Bind(clothDesc, clothTriangles,
					reinterpret_cast<const qm::Vector3*>(surfaceMeshModels[modelIndex].meshes[m].vertices), surfaceMeshModels[modelIndex].meshes[m].vertexCount);
			}

			// Pin the four corners: the particles furthest out along each diagonal of the XZ plane.
			const qm::Vector3 diagonals[4] = { qm::Vector3(1.0f, 0.0f, 1.0f), qm::Vector3(1.0f, 0.0f, -1.0f), qm::Vector3(-1.0f, 0.0f, 1.0f), qm::Vector3(-1.0f, 0.0f, -1.0f) };
			std::vector<uint32_t> corners;
			for (const qm::Vector3& diagonal : diagonals)
				ParticleSelection::Furthest(clothDesc, diagonal, 0.0f, corners);

			clothDesc.PinParticles(corners);

			// 3. Spawn cloth
			clothDesc.physicsMaterials[0].dihedralBendConstraintCompliance = 250.0f;
			clothDesc.physicsMaterials[0].distanceConstraintCompliance = 0.0f;
			clothDesc.physicsMaterials[0].tetrahedronVolumeConstraintCompliance = 0.0f;
			auto cloth = physicsWorld.AddSoftbody(clothDesc, spawnPose);
			cloths.push_back(cloth);

			// 4. Collision
			//const ShapeHandle clothShape = physicsWorld.AddSoftbodyParticlesShape(SoftbodyParticlesShapeDescription(cloth, 0.07f, false));
			const ShapeHandle clothShape = physicsWorld.AddSoftbodyTrianglesShape(SoftbodyTrianglesShapeDescription(cloth, clothTriangles, 0.02f, false, true));
			physicsWorld.AddCollider(ColliderDescription(cloth, clothShape));
		}

		UnloadModel(simulationModel);
	}
}