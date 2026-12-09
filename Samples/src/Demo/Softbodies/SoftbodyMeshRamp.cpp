#include "SoftbodyMeshRamp.h"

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

		constexpr const char* kRampPath = "./resources/Ramp.glb";
		constexpr int kRampMeshIndex = 0;     // The ramp is the file's first mesh. Placed and scaled in Blender: used as it is.

		constexpr float kFloorSize = 60.0f;
		constexpr float kFloorDepth = 1.0f;   // below the ramp's lowest point (y = 0)

		constexpr const char* kTorusTetMeshPath = "./resources/Torus.msh";
		constexpr const char* kTorusSurfacePath = "./resources/Torus.glb";
		constexpr float kTorusScale = 0.6f;
		constexpr float kTorusMass = 1.0f;

		// Near the top of the ramp's right end, halfway across, stood up on the surface.
		const qm::Vector3 kSpawnPosition(13.4f, 9.8f, -3.6f);

		constexpr float kDistanceCompliance = 0.04f;
		constexpr float kVolumeCompliance = 0.00000001f;

		::Vector3 ToRaylib(const qm::Vector3& v)
		{
			return { v.x, v.y, v.z };
		}
	}

	SoftbodyMeshRamp::SoftbodyMeshRamp()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		Application::context.cameraView.position = { 0.0f, 18.0f, 30.0f };
		Application::context.cameraView.target = { 0.0f, 3.0f, -3.7f };

		PhysicsWorldOptions options = physicsWorld.GetWorldOptions();
		options.solverSubsteps = 6;
		physicsWorld.SetWorldOptions(options);

		// The ramp, welded: an importer may split vertices along seams, and the collision mesh needs triangles that
		// share their vertices to find which edges are inner edges.
		rampModel = LoadModel(kRampPath);

		Mesh& mesh = rampModel.meshes[kRampMeshIndex];

		TriangleMeshDescription desc;
		for (int v = 0; v < mesh.vertexCount; v++)
			desc.vertices.push_back(qm::Vector3(mesh.vertices[3 * v], mesh.vertices[3 * v + 1], mesh.vertices[3 * v + 2]));

		for (int i = 0; i < 3 * mesh.triangleCount; i++)
			desc.indices.push_back(mesh.indices != nullptr ? (uint32_t)mesh.indices[i] : (uint32_t)i);

		desc.Weld();

		// Static: a collider without a body.
		rampShape = physicsWorld.AddTriangleMeshShape(desc);
		ramp = physicsWorld.AddCollider(ColliderDescription(rampShape, qm::Pose::Identity()));

		LoadTorus();
		SpawnTorus();
	}

	SoftbodyMeshRamp::~SoftbodyMeshRamp()
	{
		for (Instance& instance : instances)
			UnloadModel(instance.model);

		UnloadModel(rampModel);
	}

	void SoftbodyMeshRamp::LoadTorus()
	{
		torusValid = false;
		if (!Utilities::ImportSoftbody(kTorusTetMeshPath, kTorusScale, kTorusMass, torusDesc, &torusBuild))
			return;

		for (Quanta::SoftPhysicsMaterialDescription& material : torusDesc.physicsMaterials)
		{
			material.distanceConstraintCompliance = kDistanceCompliance;
			material.tetrahedronVolumeConstraintCompliance = kVolumeCompliance;
		}

		// Bind the surface mesh once, in the file's frame like the tetrahedra: every spawn welds its own copy the same way,
		// so the same vertices get the same bindings.
		Model model = LoadModel(kTorusSurfacePath);
		torusEmbeddings.resize(model.meshCount);

		for (int m = 0; m < model.meshCount; m++)
		{
			Mesh& mesh = model.meshes[m];
			WeldMeshVertices(mesh);

			// The tetrahedra were scaled on import: scale the surface to match.
			qm::Vector3* vertices = reinterpret_cast<qm::Vector3*>(mesh.vertices);
			for (int v = 0; v < mesh.vertexCount; v++)
				vertices[v] = kTorusScale * vertices[v];

			torusEmbeddings[m].Bind(torusDesc, vertices, mesh.vertexCount);
		}

		UnloadModel(model);
		torusValid = true;
	}

	void SoftbodyMeshRamp::SpawnTorus()
	{
		using namespace Quanta;

		if (!torusValid)
			return;

		Instance instance = {};
		instance.body = physicsWorld.AddSoftbody(torusDesc, qm::Pose(kSpawnPosition, qm::Quaternion::Identity()));

		// Its surface triangles collide: the mesh against their corners.
		instance.shape = physicsWorld.AddSoftbodyTrianglesShape(SoftbodyTrianglesShapeDescription(instance.body, torusBuild.shapeIndices, 0.01f));
		physicsWorld.AddCollider(ColliderDescription(instance.body, instance.shape));

		// Its own copy of the surface mesh, welded like the one the embedding was bound to.
		instance.model = LoadModel(kTorusSurfacePath);
		for (int m = 0; m < instance.model.meshCount; m++)
			WeldMeshVertices(instance.model.meshes[m]);

		instances.push_back(instance);
	}

	void SoftbodyMeshRamp::RemoveTori()
	{
		// Removing softbody and its collider's shape
		for (Instance& instance : instances)
		{
			physicsWorld.RemoveSoftbody(instance.body);
			physicsWorld.RemoveShape(instance.shape);
			UnloadModel(instance.model);
		}

		instances.clear();
	}

	void SoftbodyMeshRamp::Submit(RenderList& list)
	{
		if (showRamp)
			SubmitColliderShape(list, ramp, GRAY);

		if (!showRenderMesh)
			return;

		for (Instance& instance : instances)
		{
			for (int m = 0; m < instance.model.meshCount && m < (int)torusEmbeddings.size(); m++)
			{
				Mesh& mesh = instance.model.meshes[m];

				torusEmbeddings[m].Deform(reinterpret_cast<qm::Vector3*>(mesh.vertices), physicsWorld.GetSoftbodyRef(instance.body));
				SmoothShade(mesh);

				UpdateMeshBuffer(mesh, 0, mesh.vertices, mesh.vertexCount * 3 * sizeof(float), 0);   // positions
				UpdateMeshBuffer(mesh, 2, mesh.normals, mesh.vertexCount * 3 * sizeof(float), 0);    // normals

				list.meshes.push_back({ &mesh, MatrixIdentity(), ORANGE });
			}
		}
	}

	void SoftbodyMeshRamp::DrawDemoDebug()
	{
		if (showActiveEdges)
		{
			auto shapeRef = physicsWorld.GetTriangleMeshShapeRef(rampShape);
			const qm::Vector3 lift(0.0f, 0.02f, 0.0f);   // just above the surface, so it isn't hidden in it

			for (int t = 0; t < shapeRef.GetTriangleCount(); t++)
			{
				qm::Vector3 corners[3];
				shapeRef.GetTriangle(t, corners[0], corners[1], corners[2]);

				for (int e = 0; e < 3; e++)
				{
					if (shapeRef.IsEdgeActive(t, e))
						DrawLine3D(ToRaylib(corners[e] + lift), ToRaylib(corners[(e + 1) % 3] + lift), RED);
				}
			}
		}
	}

	void SoftbodyMeshRamp::DrawDescription()
	{
		ImGui::SeparatorText("Description");

		ImGui::TextWrapped("Soft tori stood up like wheels on a U-shaped triangle mesh ramp: they roll down one side and up the other.");
	}

	void SoftbodyMeshRamp::DrawDemoGUI()
	{
		ImGui::SeparatorText("Tori");

		if (ImGui::Button("Spawn torus", ImVec2(150, 20)))
			SpawnTorus();

		if (ImGui::Button("Remove all", ImVec2(150, 20)))
			RemoveTori();

		ImGui::Text("Tori: %d", (int)instances.size());

		ImGui::SeparatorText("Visualization Options");

		ImGui::Checkbox("Show ramp", &showRamp);
		ImGui::Checkbox("Show render mesh", &showRenderMesh);
		ImGui::Checkbox("Show active edges", &showActiveEdges);
	}
}
