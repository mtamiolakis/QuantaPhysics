#include "TerrainMesh.h"

#include <Demo/Common/DemoUtilities.h>
#include <Rendering/MeshUtilities.h>

#include <imgui.h>
#include <raylib.h>
#include <raymath.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		namespace qm = Quanta::Math;

		constexpr const char* kTerrainPath = "./resources/Terrain.glb";

		constexpr float kTerrainScale = 1.5f;

		constexpr float kFloorSize = 80.0f;

		::Vector3 ToRaylib(const qm::Vector3& v)
		{
			return { v.x, v.y, v.z };
		}
	}

	TerrainMesh::TerrainMesh()
		: PhysicsDemo(Quanta::PhysicsWorldMemoryAllocationOptions::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		Application::context.cameraView.position = { 0.0f, 35.0f, 50.0f };
		Application::context.cameraView.target = { 0.0f, 0.0f, 0.0f };

		terrainModel = LoadModel(kTerrainPath);

		TriangleMeshDescription desc;

		for (int m = 0; m < terrainModel.meshCount; m++)
		{
			Mesh& mesh = terrainModel.meshes[m];

			const uint32_t first = (uint32_t)desc.vertices.size();

			for (int v = 0; v < mesh.vertexCount; v++)
			{
				desc.vertices.push_back(kTerrainScale * qm::Vector3(mesh.vertices[3 * v], mesh.vertices[3 * v + 1], mesh.vertices[3 * v + 2]));
			}

			for (int i = 0; i < 3 * mesh.triangleCount; i++)
			{
				desc.indices.push_back(first + (mesh.indices != nullptr ? (uint32_t)mesh.indices[i] : (uint32_t)i));
			}

			desc.activeEdgeAngle = 10.0f * qm::kDegToRad;

			desc.Weld();
		}

		terrainShape = physicsWorld.Add(desc);
		terrain = physicsWorld.Add(ColliderDescription(terrainShape, qm::Pose::Identity()));

		DropSpheres();
	}

	TerrainMesh::~TerrainMesh()
	{
		UnloadModel(terrainModel);
	}

	void TerrainMesh::DropSpheres()
	{
		using namespace Quanta;

		const TriangleMesh& mesh = physicsWorld.shapes.Get<TriangleMesh>(terrainShape);
		const qm::Vector3 min = mesh.localBounds.min + qm::Vector3::FromNumber(5.0f);
		const qm::Vector3 max = mesh.localBounds.max - qm::Vector3::FromNumber(5.0f);

		// A grid over the terrain, kept a sphere away from its edges, jittered so they don't land in lockstep.
		std::uniform_real_distribution<float> jitter(-0.25f, 0.25f);

		const float spanX = (max.x - min.x) - 4.0f * sphereRadius;
		const float spanZ = (max.z - min.z) - 4.0f * sphereRadius;
		const float y = max.y + dropHeight;

		for (int i = 0; i < gridSize; i++)
		{
			for (int j = 0; j < gridSize; j++)
			{
				const float u = gridSize > 1 ? (float)i / (float)(gridSize - 1) : 0.5f;
				const float v = gridSize > 1 ? (float)j / (float)(gridSize - 1) : 0.5f;

				const qm::Vector3 position(
					min.x + 2.0f * sphereRadius + u * spanX + jitter(random),
					y + jitter(random),
					min.z + 2.0f * sphereRadius + v * spanZ + jitter(random));

				spheres.push_back(Utilities::SpawnSphere(&physicsWorld, qm::Pose(position, qm::Quaternion::Identity()), sphereRadius));
			}
		}
	}

	void TerrainMesh::RemoveSpheres()
	{
		// Removing a body also removes its collider.
		for (const Quanta::RigidbodyHandle sphere : spheres)
			physicsWorld.Remove(sphere);

		spheres.clear();
	}

	void TerrainMesh::Submit(RenderList& list)
	{
		if (showTerrain)
		{
			SubmitColliderShape(list, terrain, DARKGREEN);
		}

		for (const Quanta::RigidbodyHandle sphere : spheres)
			SubmitRigidbodyColliderShapes(list, sphere, ORANGE);
	}

	void TerrainMesh::DrawDebug()
	{
		if (!showActiveEdges)
			return;

		// Active edges in red.
		const Quanta::TriangleMesh& mesh = physicsWorld.shapes.Get<Quanta::TriangleMesh>(terrainShape);
		const qm::Vector3 lift(0.0f, 0.02f, 0.0f);   // just above the surface, so it isn't hidden in it

		for (uint32_t t = 0; t < mesh.TriangleCount(); t++)
		{
			qm::Vector3 corners[3];
			mesh.GetTriangle(t, corners[0], corners[1], corners[2]);

			for (int e = 0; e < 3; e++)
			{
				if (mesh.IsEdgeActive(t, e))
					DrawLine3D(ToRaylib(corners[e] + lift), ToRaylib(corners[(e + 1) % 3] + lift), RED);
			}
		}
	}

	void TerrainMesh::DrawHelpGUI()
	{
		ImGui::SeparatorText("Description");

		ImGui::TextWrapped("A static triangle mesh terrain. Spheres are dropped on it, roll down its slopes and settle in its valleys.");

		PhysicsDemo::DrawHelpGUI();
	}

	void TerrainMesh::DrawGUI()
	{
		PhysicsDemo::DrawGUI();

		ImGui::SeparatorText("Spheres");

		ImGui::SliderInt("Grid size", &gridSize, 1, 30);
		ImGui::SliderFloat("Radius", &sphereRadius, 0.1f, 2.0f);
		ImGui::SliderFloat("Drop height", &dropHeight, 0.0f, 20.0f);

		if (ImGui::Button("Drop", ImVec2(150, 20)))
			DropSpheres();

		if (ImGui::Button("Remove all", ImVec2(150, 20)))
			RemoveSpheres();

		ImGui::Text("Spheres: %d", (int)spheres.size());

		ImGui::SeparatorText("Visualization Options");

		ImGui::Checkbox("Show terrain", &showTerrain);
		ImGui::Checkbox("Show active edges", &showActiveEdges);
	}
}
