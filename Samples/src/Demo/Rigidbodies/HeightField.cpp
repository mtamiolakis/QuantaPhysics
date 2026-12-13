#include "HeightField.h"

#include <Demo/Common/DemoUtilities.h>
#include <Rendering/MeshUtilities.h>

namespace QuantaRenderer::Demos
{
	HeightField::HeightField()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		Application::context.cameraView.position = { 0.0f, 25.0f, 40.0f };
		Application::context.cameraView.target = { 0.0f, 3.0f, 0.0f };

		// 513 x 513 samples, 0.2 m apart: a 102.4 m square, centered on the origin.
		HeightFieldDescription desc = Utilities::LoadHeightField("./resources/heightmap.r16", 0.2f, 20.0f);
		if (!desc.heights.empty())
		{
			// A round hole, 3 m in radius, in the valley next to the drop: bodies that roll down into it fall through.
			for (int z = 0; z < desc.countZ - 1; z++)
			{
				for (int x = 0; x < desc.countX - 1; x++)
				{
					const float dx = 0.2f * (x + 0.5f) - 51.2f - 10.0f;
					const float dz = 0.2f * (z + 0.5f) - 51.2f + 3.0f;
					if (dx * dx + dz * dz < 3.0f * 3.0f)
						desc.SetHole(x, z);
				}
			}

			terrain = physicsWorld.AddCollider(ColliderDescription(physicsWorld.AddHeightFieldShape(desc), Math::Pose({ -51.2f, 0.0f, -51.2f }, Math::Quaternion::Identity()), 0, 0, false));
		}

		Model model = LoadModel("./resources/Rock.glb");
		ScaleMesh(model.meshes[0], 0.5f);

		ConvexHullBuilder builder;
		ConvexHullDescription hull;
		if (Succeeded(builder.Build(reinterpret_cast<Math::Vector3*>(model.meshes[0].vertices), model.meshes[0].vertexCount, hull, rockCenter)))
			rockShape = physicsWorld.AddConvexHullShape(hull);

		UnloadModel(model);

		Spawn();
	}

	void HeightField::SubmitDemo(RenderList& list)
	{
		SubmitColliderShape(list, terrain, DARKGREEN);

		for (const Quanta::RigidbodyHandle body : bodies)
			SubmitRigidbodyColliderShapes(list, body, BROWN);
	}

	void HeightField::Spawn()
	{
		using namespace Quanta;

		if (!rockShape.IsValid())
			return;

		// A 10 x 10 grid per layer.
		for (int y = 0; y < layers; y++)
		{
			for (int z = 0; z < 10; z++)
			{
				for (int x = 0; x < 10; x++)
				{
					const Math::Vector3 position(1.5f * (x - 4.5f), 8.0f + 1.5f * y, 1.5f * (z - 4.5f));
					const RigidbodyHandle body = physicsWorld.AddRigidbody(RigidbodyDescription::Dynamic(), Math::Pose(position, Math::Quaternion::Identity()));
					physicsWorld.AddCollider(ColliderDescription(body, rockShape, Math::Pose(rockCenter, Math::Quaternion::Identity())));
					bodies.push_back(body);
				}
			}
		}
	}

	void HeightField::RemoveAll()
	{
		for (const Quanta::RigidbodyHandle body : bodies)
			physicsWorld.RemoveRigidbody(body);

		bodies.clear();
	}

	void HeightField::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("A height field terrain built from a 16-bit height map, with rocks dropped on it.");
		ImGui::TextWrapped("Choose how many layers and press Spawn to drop more.");
	}

	void HeightField::DrawDemoGUI()
	{
		ImGui::SeparatorText("Spawn Settings");

		ImGui::SliderInt("Layers", &layers, 1, 40);
		ImGui::SetItemTooltip("Layers of 10 x 10 bodies per spawn.");

		if (ImGui::Button("Spawn"))
			Spawn();

		ImGui::BeginDisabled(bodies.empty());
		if (ImGui::Button("Remove all"))
			RemoveAll();
		ImGui::EndDisabled();

		ImGui::Text("%d bodies", (int)bodies.size());
	}
}
