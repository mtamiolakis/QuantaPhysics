#include "ConvexHull.h"

#include <Demo/Common/DemoUtilities.h>
#include <Rendering/MeshUtilities.h>

namespace QuantaRenderer::Demos
{
	namespace
	{
		constexpr const char* kTerrain = "./resources/SimpleTerrain.glb";
		constexpr float kTerrainScale = 0.5f;

		constexpr const char* kModelPath = "./resources/Rock.glb";
		constexpr const float kModelScale = .4f;
		const Quanta::Math::Pose kSpawnPose = { {0.0f, 2.5f, 0.0f}, Quanta::Math::Quaternion::Identity()};
		constexpr const float kVerticalSpacing = 0.3f;
	}

	ConvexHull::ConvexHull()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		// Where the camera starts.
		Application::context.cameraView.position = { 0.0f , 15.0f, 35.0f };
		Application::context.cameraView.target = { 0.0f, 2.0f, 0.0f };

		// Terrain
		floor = Utilities::SpawnTriangleMesh(&physicsWorld, kTerrain, kTerrainScale, { 0.0f, 0.0f, 0.0f }, 20.0f * Math::kDegToRad);

		// One hull shape from the rock model, shared by every rock.
		Model m = LoadModel(kModelPath);
		for (int i = 0; i < m.meshCount; i++)
			ScaleMesh(m.meshes[i], kModelScale);

		ConvexHullBuilder builder;
		ConvexHullDescription desc;

		if (Succeeded(builder.Build(reinterpret_cast<Math::Vector3*>(m.meshes[0].vertices), m.meshes[0].vertexCount, desc, convexCenter)))
			convexShape = physicsWorld.AddConvexHullShape(desc);

		UnloadModel(m);

		SpawnRocks(gridHeight);
	}

	void ConvexHull::SubmitDemo(RenderList& list)
	{
		// Floor
		SubmitColliderShape(list, floor, DARKGREEN);

		if (!showMesh)
			return;

		// Rocks
		for (int i = 0; i < bodies.size(); i++)
		{
			SubmitRigidbodyColliderShapes(list, bodies[i], BROWN);
		}
	}

	void ConvexHull::SpawnRocks(int layers)
	{
		if (!convexShape.IsValid())
			return;

		const auto spawned = Utilities::SpawnGrid(&physicsWorld, convexShape, convexCenter, kSpawnPose.position, 15, layers, 15, Quanta::Math::Vector3(.8f, .8f, .8f));
		bodies.insert(bodies.end(), spawned.begin(), spawned.end());
	}

	void ConvexHull::RemoveRocks()
	{
		// Removing a body also removes its collider. The shape is shared, and stays.
		for (const Quanta::RigidbodyHandle body : bodies)
			physicsWorld.RemoveRigidbody(body);

		bodies.clear();
	}

	void ConvexHull::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("Rocks with convex hull shapes, built from a model's vertices with ConvexHullBuilder, dropped on a triangle mesh terrain.");
		ImGui::TextWrapped("Choose how many layers of rocks and press Spawn to drop another grid of them.");
	}

	void ConvexHull::DrawDemoGUI()
	{
		ImGui::SeparatorText("Spawn Settings");

		ImGui::SliderInt("Layers", &gridHeight, 1, 50);
		ImGui::SetItemTooltip("Layers of 15 x 15 rocks per spawn.");

		if (ImGui::Button(bodies.size() == 0 ? "Spawn" : "Spawn More"))
		{
			SpawnRocks(gridHeight);
		}

		ImGui::BeginDisabled(bodies.empty());
		if (ImGui::Button("Remove all"))
		{
			RemoveRocks();
		}
		ImGui::EndDisabled();

		ImGui::Text("%d rocks", (int)bodies.size());

		ImGui::Checkbox("Show rocks", &showMesh);
	}
}