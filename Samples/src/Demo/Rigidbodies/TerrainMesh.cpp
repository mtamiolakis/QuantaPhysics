#include "TerrainMesh.h"

#include <Demo/Common/DemoUtilities.h>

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
	}

	TerrainMesh::TerrainMesh()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		Application::context.cameraView.position = { 0.0f, 35.0f, 50.0f };
		Application::context.cameraView.target = { 0.0f, 0.0f, 0.0f };

		terrain = Utilities::SpawnTriangleMesh(&physicsWorld, kTerrainPath, kTerrainScale, qm::Vector3::Zero());
		if (!terrain.IsValid())
			return;

		terrainShape = physicsWorld.GetColliderRef(terrain).GetShape();

		DropSpheres();
	}

	void TerrainMesh::DropSpheres()
	{
		using namespace Quanta;

		if (!terrainShape.IsValid())
			return;

		auto terrainShapeRef = physicsWorld.GetTriangleMeshShapeRef(terrainShape);
		const qm::Vector3 min = terrainShapeRef.GetLocalBounds().min + qm::Vector3::FromNumber(5.0f);
		const qm::Vector3 max = terrainShapeRef.GetLocalBounds().max - qm::Vector3::FromNumber(5.0f);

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
			physicsWorld.RemoveRigidbody(sphere);

		spheres.clear();
	}

	void TerrainMesh::SubmitDemo(RenderList& list)
	{
		if (showTerrain && terrain.IsValid())
			SubmitColliderShape(list, terrain, DARKGREEN);

		for (const Quanta::RigidbodyHandle sphere : spheres)
			SubmitRigidbodyColliderShapes(list, sphere, ORANGE);
	}

	void TerrainMesh::DrawDemoDebug()
	{
		if (!showActiveEdges || !terrainShape.IsValid())
			return;

		// Active edges in red.
		const auto mesh = physicsWorld.GetTriangleMeshShapeRef(terrainShape);
		const qm::Vector3 lift(0.0f, 0.02f, 0.0f);   // just above the surface, so it isn't hidden in it

		for (int t = 0; t < mesh.GetTriangleCount(); t++)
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

	void TerrainMesh::DrawDescription()
	{
		ImGui::SeparatorText("Description");

		ImGui::TextWrapped("A static triangle mesh terrain. Spheres are dropped on it, roll down its slopes and settle in its valleys. "
			"Show active edges to see the edges sharper than the mesh's active edge angle. Contacts on the other edges use the face normal, so bodies roll over them without bumps.");
	}

	void TerrainMesh::DrawDemoGUI()
	{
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
