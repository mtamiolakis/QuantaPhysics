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

		// Where the camera starts: beside the row.
		Application::context.cameraView.position = { 0.0f , 15.0f, 35.0f };
		Application::context.cameraView.target = { 0.0f, 2.0f, 0.0f };
		
		PhysicsWorldOptions options = physicsWorld.GetWorldOptions();
		options.solverSubsteps = 4;
		physicsWorld.SetWorldOptions(options);

		// Floor
		//floor = Utilities::SpawnFloor(&physicsWorld, Math::Vector3(0.0f, 0.1f, 0.0f), kFloorSize, kFloorSize);
		floor = Utilities::SpawnTriangleMesh(&physicsWorld, kTerrain, kTerrainScale, {0.0f, 0.0f, 0.0f}, 20.0f * Quanta::Math::kRadToDeg);

		// Load model
		Model m = LoadModel(kModelPath);
		for (int i = 0; i < m.meshCount; i++)
			ScaleMesh(m.meshes[i], kModelScale);

		// Build hull
		ConvexHullBuilder builder;
		ConvexHullDescription desc;

		if (Succeeded(builder.Build(reinterpret_cast<Math::Vector3*>(m.meshes[0].vertices), m.meshes[0].vertexCount, desc, convexCenter)))
		{
			// Add the hull shape to the world
			convexShape = physicsWorld.AddConvexHullShape(desc);
		}

		UnloadModel(m);

		// Spawn Initial
		SpawnRocks(10);
	}

	void ConvexHull::Submit(RenderList& list)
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

	void ConvexHull::SpawnRocks(int gridHeight)
	{
		if (!convexShape.IsValid())
			return;

		auto spawned = Utilities::SpawnGrid(&physicsWorld, convexShape, convexCenter, kSpawnPose.position, 15, 15, gridHeight, Quanta::Math::Vector3(.8f, .8f, .8f));

		bodies.insert(bodies.begin(), spawned.begin(), spawned.end());
	}
	
	void ConvexHull::RemoveRocks()
	{
		for (int i = bodies.size() - 1; i >= 0; i--)
		{
			physicsWorld.RemoveRigidbody(bodies[i]);
		}
		bodies.clear();
	}

	void ConvexHull::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("Rocks, with convex hull collision shapes, dropped on Terrain, using a TriangleMesh as collision shape.");
		ImGui::TextWrapped("Choose the type, the collision type and how many, then press Spawn: they're dropped in from above "
			"a few at a time until there are that many. The step time is shown under Benchmark.");
		ImGui::Spacing();
		ImGui::TextWrapped("Ctrl + click a body to inspect it in the Inspector.");
	}

	void ConvexHull::DrawDemoGUI()
	{
		ImGui::SeparatorText("Spawn Settings");

		ImGui::SliderInt("Spawn Grid Height", &gridHeight, 1, 50);

		if (ImGui::Button(bodies.size() == 0 ? "Spawn" : "Spawn More"))
		{
			SpawnRocks(gridHeight);
		}

		if (bodies.size() == 0)
			ImGui::BeginDisabled();
		if (ImGui::Button("Remove all"))
		{
			RemoveRocks();
		}
		if (bodies.size() == 0)
			ImGui::EndDisabled();

		ImGui::Checkbox("Show rocks", &showMesh);
	}
}