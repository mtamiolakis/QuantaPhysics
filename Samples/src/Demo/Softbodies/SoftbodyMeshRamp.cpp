#include "SoftbodyMeshRamp.h"

#include <Demo/Common/DemoUtilities.h>
#include <Rendering/MeshUtilities.h>

#include <imgui.h>
#include <raylib.h>
#include <raymath.h>

#include <cmath>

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
		constexpr float kTorusRimRadius = 1.5f * kTorusScale;
		constexpr float kTorusMass = 1.0f;

		constexpr float kDistanceCompliance = 0.04f;
		constexpr float kVolumeCompliance = 0.00000001f;

		::Vector3 ToRaylib(const qm::Vector3& v)
		{
			return { v.x, v.y, v.z };
		}

		// The mesh's top surface under (x, z), in its own space: the height and normal of the highest triangle there.
		// False when (x, z) is off the mesh.
		bool SampleTopSurface(const Quanta::TriangleMesh& mesh, float x, float z, float& height, qm::Vector3& normal)
		{
			bool found = false;

			for (uint32_t t = 0; t < mesh.TriangleCount(); t++)
			{
				qm::Vector3 a, b, c;
				mesh.GetTriangle(t, a, b, c);

				// Barycentric coordinates in the xz plane.
				const float d = (b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z);
				if (std::abs(d) < 1e-9f)
					continue;   // Vertical: no top surface

				const float u = ((b.z - c.z) * (x - c.x) + (c.x - b.x) * (z - c.z)) / d;
				const float v = ((c.z - a.z) * (x - c.x) + (a.x - c.x) * (z - c.z)) / d;
				const float w = 1.0f - u - v;
				if (u < 0.0f || v < 0.0f || w < 0.0f)
					continue;

				const float y = u * a.y + v * b.y + w * c.y;
				if (!found || y > height)
				{
					height = y;
					normal = mesh.normals[t];
					found = true;
				}
			}

			return found;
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
		rampShape = physicsWorld.Add(desc);
		ramp = physicsWorld.Add(ColliderDescription(rampShape, qm::Pose::Identity()));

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
		if (!Utilities::ImportSoftbody(kTorusTetMeshPath, kTorusScale, kTorusMass, torusDesc))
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

		const TriangleMesh& mesh = physicsWorld.shapes.Get<TriangleMesh>(rampShape);
		const float z = mesh.localBounds.min.z + startZ * (mesh.localBounds.max.z - mesh.localBounds.min.z);

		float height;
		qm::Vector3 normal;
		if (!SampleTopSurface(mesh, startX, z, height, normal))
			return;

		// Stood up
		const qm::Vector3 center = qm::Vector3(startX, height, z) + (kTorusRimRadius + 0.05f) * normal;

		Instance instance = {};
		instance.body = physicsWorld.Add(torusDesc, qm::Pose(center, qm::Quaternion::Identity()));

		// Its surface triangles collide: the mesh against their corners.
		instance.shape = physicsWorld.Add(SoftbodyTrianglesShapeDescription(instance.body, 0.01f));
		physicsWorld.Add(ColliderDescription(instance.body, instance.shape));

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
			physicsWorld.Remove(instance.body);
			physicsWorld.Remove(instance.shape);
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

				torusEmbeddings[m].Deform(reinterpret_cast<qm::Vector3*>(mesh.vertices), instance.body, physicsWorld.softbodies);
				SmoothShade(mesh);

				UpdateMeshBuffer(mesh, 0, mesh.vertices, mesh.vertexCount * 3 * sizeof(float), 0);   // positions
				UpdateMeshBuffer(mesh, 2, mesh.normals, mesh.vertexCount * 3 * sizeof(float), 0);    // normals

				list.meshes.push_back({ &mesh, MatrixIdentity(), ORANGE });
			}
		}
	}

	void SoftbodyMeshRamp::DrawDemoDebug()
	{
		if (showSimulationMesh)
		{
			for (const Instance& instance : instances)
			{
				const Quanta::SoftbodyRef ref = const_cast<Quanta::PhysicsWorld&>(physicsWorld).GetReference(instance.body);

				const Quanta::Particle* particles = ref.GetInternalParticles();
				const Quanta::DistanceConstraint* edges = ref.GetInternalDistanceConstraints();
				const int edgeCount = ref.DistanceConstraintCount();

				for (int i = 0; i < edgeCount; i++)
					DrawLine3D(ToRaylib(particles[edges[i].a].pos), ToRaylib(particles[edges[i].b].pos), Fade(SKYBLUE, 0.6f));
			}
		}

		if (showActiveEdges)
		{
			// Active edges in red: the only edges that push along their own normal. The rest push along the face.
			const Quanta::TriangleMesh& mesh = physicsWorld.shapes.Get<Quanta::TriangleMesh>(rampShape);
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
	}

	void SoftbodyMeshRamp::DrawDescription()
	{
		ImGui::SeparatorText("Description");

		ImGui::TextWrapped("Soft tori stood up like wheels on a U-shaped triangle mesh ramp: they roll down one side and up the other.");
	}

	void SoftbodyMeshRamp::DrawDemoGUI()
	{
		ImGui::SeparatorText("Tori");

		ImGui::SliderFloat("Start x", &startX, -14.5f, 14.5f);
		ImGui::SliderFloat("Start across", &startZ, 0.15f, 0.85f);

		if (ImGui::Button("Spawn torus", ImVec2(150, 20)))
			SpawnTorus();

		if (ImGui::Button("Remove all", ImVec2(150, 20)))
			RemoveTori();

		ImGui::Text("Tori: %d", (int)instances.size());

		ImGui::SeparatorText("Visualization Options");

		ImGui::Checkbox("Show ramp", &showRamp);
		ImGui::Checkbox("Show render mesh", &showRenderMesh);
		ImGui::Checkbox("Show simulation mesh", &showSimulationMesh);
		ImGui::Checkbox("Show active edges", &showActiveEdges);
	}
}
