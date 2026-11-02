#include "SoftbodyBowl.h"

#include <Demo/Common/DemoUtilities.h>
#include <Rendering/MeshUtilities.h>

#include <imgui.h>
#include <raylib.h>

#include <chrono>
#include <cmath>

namespace QuantaRenderer::Demos
{
	namespace
	{
		namespace qm = Quanta::Math;

		constexpr float kFloorSize = 20.0f;
		constexpr float kPi = 3.14159265358979323846f;

		// ---- The bowl: four walls leaning out from a square on the floor ----
		constexpr float kBowlBottom = 1.0f;          // the side of the floor square between the walls' lower edges
		constexpr float kWallLength = 4.0f;          // up the slope
		constexpr float kWallThickness = 0.3f;
		constexpr float kWallAngle = 45.0f;          // degrees from the floor

		const Color kWallColor = { 170, 175, 185, 200 };

		// ---- The softbody types ----
		struct SoftbodyTypeInfo
		{
			const char* name;
			const char* tetMeshPath;
			const char* surfaceMeshPath;
			float scale;                  // the files are a few metres across: scaled to about 1 m
			float mass;                   // kg
			qm::Vector3 center;           // the middle of the mesh, in the file's frame (unscaled)
			Color color;
		};

		// The files are z-up; spawns are turned so that z points up the world's y.
		const SoftbodyTypeInfo kTypes[] =
		{
			{ "Jelly", "./resources/Jelly_low.msh", "./resources/Jelly.glb", 0.3f, 1.0f, qm::Vector3(0.0f, 0.0f, 1.084f), { 230, 90, 140, 255 } },
			{ "Torus", "./resources/Torus.msh", "./resources/Torus.glb", 0.35f, 0.6f, qm::Vector3(0.0f, 0.0f, 0.0f), { 80, 190, 180, 255 } },
			{ "Ball",  "./resources/Ball.msh",  "./resources/Ball.glb",  0.5f, 1.0f, qm::Vector3(0.0f, 0.0f, 0.0f), ORANGE },
		};

		constexpr float kDistanceCompliance = 0.01f;
		constexpr float kVolumeCompliance = 0.00000001f;

		// ---- Spawning: a 2 x 2 grid of spots above the bowl's opening ----
		constexpr int kMaxSoftbodies = 30;
		constexpr int kSpotCount = 4;
		constexpr float kSpotOffset = 0.9f;          // from the bowl's axis, along x and z
		constexpr float kSpawnHeight = 4.5f;         // above the walls' tops (2.8 m)
		constexpr float kSpawnInterval = 0.6f;       // s of simulation between tries, so each batch falls clear of the spots
		const qm::Vector3 kSpotSize(1.3f, 1.3f, 1.3f); // fits the largest type, turned any way

		const char* kCollisionTypeNames[] = { "Particles", "Surface particles", "Surface triangles" };

		::Vector3 ToRaylibVector(const qm::Vector3& v)
		{
			return { v.x, v.y, v.z };
		}
	}

	SoftbodyBowl::SoftbodyBowl()
		: PhysicsDemo(Quanta::PhysicsWorldMemoryAllocationOptions::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		Application::context.cameraView.position = { 0.0f, 8.0f, 11.0f };
		Application::context.cameraView.target = { 0.0f, 1.5f, 0.0f };

		floor = Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), kFloorSize, kFloorSize);

		SpawnBowl();

		for (int i = 0; i < kTypeCount; i++)
			LoadType(i);

		simulate = true;
	}

	SoftbodyBowl::~SoftbodyBowl()
	{
		for (Instance& instance : instances)
			UnloadModel(instance.model);
	}

	void SoftbodyBowl::SpawnBowl()
	{
		using namespace Quanta;

		const float angle = kWallAngle * kPi / 180.0f;
		const float c = std::cos(angle);
		const float s = std::sin(angle);

		// Wide enough to close the corners at the top; past the corners, each wall is hidden behind its neighbours.
		const float wallWidth = kBowlBottom + 2.0f * kWallLength * c + 2.0f * kWallThickness;
		const ShapeHandle wallShape = physicsWorld.Add(BoxDescription(qm::Vector3(kWallLength, kWallThickness, wallWidth)));

		// The wall on the +x side: its local x up the slope, its local y the inner surface's normal.
		// Its inner lower edge is on the floor, at the edge of the bottom square.
		const qm::Quaternion tilt = qm::Quaternion::Euler(0.0f, 0.0f, kWallAngle);
		const qm::Vector3 center(0.5f * kBowlBottom + 0.5f * kWallLength * c + 0.5f * kWallThickness * s,
			0.5f * kWallLength * s - 0.5f * kWallThickness * c -.1f, 0.0f);

		// The other three: the same wall turned about the bowl's axis.
		for (int i = 0; i < 4; i++)
		{
			const qm::Quaternion yaw = qm::Quaternion::Euler(0.0f, 90.0f * i, 0.0f);
			const qm::Pose pose(yaw.Rotate(center), yaw * tilt);

			bowlWalls.push_back(physicsWorld.Add(ColliderDescription(wallShape, pose, 0, 0, false)));
		}
	}

	void SoftbodyBowl::LoadType(int typeIndex)
	{
		const SoftbodyTypeInfo& info = kTypes[typeIndex];
		SoftbodyType& type = types[typeIndex];

		type.valid = false;
		if (!Utilities::ImportSoftbody(info.tetMeshPath, info.scale, info.mass, type.desc))
			return;

		for (Quanta::SoftPhysicsMaterialDescription& material : type.desc.physicsMaterials)
		{
			material.distanceConstraintCompliance = kDistanceCompliance;
			material.volumeConstraintCompliance = kVolumeCompliance;
		}

		// Bind the surface mesh once, in the file's frame like the tetrahedra: every spawn welds its own copy the same way,
		// so the same vertices get the same bindings.
		Model model = LoadModel(info.surfaceMeshPath);
		type.embeddings.resize(model.meshCount);

		for (int m = 0; m < model.meshCount; m++)
		{
			Mesh& mesh = model.meshes[m];
			WeldMeshVertices(mesh);

			// The tetrahedra were scaled on import: scale the surface to match.
			qm::Vector3* vertices = reinterpret_cast<qm::Vector3*>(mesh.vertices);
			for (int v = 0; v < mesh.vertexCount; v++)
				vertices[v] = info.scale * vertices[v];

			type.embeddings[m].Bind(type.desc, vertices, mesh.vertexCount);
		}

		UnloadModel(model);
		type.valid = true;
	}

	void SoftbodyBowl::Step(const float dt)
	{
		// Feed softbodies in while below the target: a batch into whichever spots are free, then wait for it to fall clear.
		if (spawnTarget > 0)
		{
			spawnTimer -= dt;
			if (spawnTimer <= 0.0f)
			{
				SpawnSoftbodies(spawnTarget - (int)instances.size());
				spawnTimer = kSpawnInterval;
			}

			if ((int)instances.size() >= spawnTarget)
				spawnTarget = 0;
		}

		// Time the physics step alone (not the spawning), smoothed over about the last 20 steps.
		const auto start = std::chrono::steady_clock::now();
		PhysicsDemo::Step(dt);
		const float milliseconds = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - start).count();

		stepMilliseconds = stepMilliseconds > 0.0f ? stepMilliseconds + 0.05f * (milliseconds - stepMilliseconds) : milliseconds;
	}

	int SoftbodyBowl::SpawnSoftbodies(int count)
	{
		const Quanta::BoxDescription spot = Quanta::BoxDescription(kSpotSize);
		std::vector<Quanta::ColliderHandle> overlapping;
		int spawned = 0;

		for (int i = 0; i < kSpotCount && spawned < count && (int)instances.size() < kMaxSoftbodies; i++)
		{
			const float x = (i % 2 == 0) ? -kSpotOffset : kSpotOffset;
			const float z = (i / 2 == 0) ? -kSpotOffset : kSpotOffset;
			const qm::Vector3 center(x, kSpawnHeight, z);

			// Skip a spot something is still in.
			overlapping.clear();
			if (physicsWorld.OverlapBox(spot, qm::Pose(center, qm::Quaternion::Identity()), Quanta::LayerMask::All(), false, overlapping) > 0)
				continue;

			const int typeIndex = selectedType < kTypeCount ? selectedType : std::uniform_int_distribution<int>(0, kTypeCount - 1)(random);
			if (!types[typeIndex].valid)
				continue;

			SpawnSoftbody(typeIndex, center);
			spawned++;
		}

		return spawned;
	}

	void SoftbodyBowl::SpawnSoftbody(int typeIndex, const qm::Vector3& center)
	{
		using namespace Quanta;

		const SoftbodyTypeInfo& info = kTypes[typeIndex];
		const SoftbodyType& type = types[typeIndex];

		// Stood up (the file's z onto the world's y), then tipped and turned at random, so they don't land in neat stacks.
		std::uniform_real_distribution<float> yawDegrees(0.0f, 360.0f);
		std::uniform_real_distribution<float> tiltDegrees(0.0f, 60.0f);
		const qm::Quaternion rotation = qm::Quaternion::Euler(0.0f, yawDegrees(random), 0.0f)
			* qm::Quaternion::Euler(tiltDegrees(random), 0.0f, 0.0f)
			* qm::Quaternion::Euler(-90.0f, 0.0f, 0.0f);

		// The pose is the file's origin: move it so the mesh's middle lands on the spot.
		const qm::Vector3 origin = center - rotation.Rotate(info.scale * info.center);

		Instance instance = {};
		instance.type = typeIndex;
		instance.body = physicsWorld.Add(type.desc, qm::Pose(origin, rotation));

		if (collisionType == 0)
		{
			if (autoContactRadius)
			{
				instance.shape = physicsWorld.Add(SoftbodyParticlesShapeDescription(instance.body));
			}
			else
			{
				instance.shape = physicsWorld.Add(SoftbodyParticlesShapeDescription(instance.body, contactRadius));
			}
		}
		else if (collisionType == 1)
		{
			auto bodyRef = physicsWorld.GetReference(instance.body);
			std::vector<uint32_t> shapeTris;
			bodyRef.ComputeSurfaceTriangles(shapeTris);

			std::vector<uint32_t> shapePart;
			bodyRef.ComputeTriangleParticles(shapeTris, shapePart);

			if (autoContactRadius)
			{
				instance.shape = physicsWorld.Add(SoftbodyParticlesShapeDescription(instance.body, shapePart));
			}
			else
			{
				instance.shape = physicsWorld.Add(SoftbodyParticlesShapeDescription(instance.body, shapePart, contactRadius));
			}
		}
		else if (collisionType == 2)
		{
			if (autoContactRadius)
			{
				instance.shape = physicsWorld.Add(SoftbodyTrianglesShapeDescription(instance.body));
			}
			else
			{
				instance.shape = physicsWorld.Add(SoftbodyTrianglesShapeDescription(instance.body, contactRadius));
			}
		}

		physicsWorld.Add(ColliderDescription(instance.body, instance.shape));

		// Its own copy of the surface mesh, welded like the one the embedding was bound to.
		// The vertices are overwritten from the particles every frame, so they aren't scaled here.
		instance.model = LoadModel(info.surfaceMeshPath);
		for (int m = 0; m < instance.model.meshCount; m++)
			WeldMeshVertices(instance.model.meshes[m]);

		instances.push_back(instance);
	}

	void SoftbodyBowl::RemoveSoftbodies()
	{
		// Removing a softbody also removes its collider.
		for (Instance& instance : instances)
		{
			physicsWorld.Remove(instance.body);
			physicsWorld.Remove(instance.shape);
			UnloadModel(instance.model);
		}

		instances.clear();
		spawnTarget = 0;
	}

	// ---- Drawing ----

	void SoftbodyBowl::Submit(RenderList& list)
	{
		SubmitColliderShape(list, floor, GRAY);

		for (const Quanta::ColliderHandle wall : bowlWalls)
			SubmitColliderShape(list, wall, kWallColor);

		if (!showRenderMesh)
			return;

		for (Instance& instance : instances)
		{
			const SoftbodyType& type = types[instance.type];

			for (int m = 0; m < instance.model.meshCount && m < (int)type.embeddings.size(); m++)
			{
				Mesh& mesh = instance.model.meshes[m];

				type.embeddings[m].Deform(reinterpret_cast<qm::Vector3*>(mesh.vertices), instance.body, physicsWorld.softbodies);
				SmoothShade(mesh);

				UpdateMeshBuffer(mesh, 0, mesh.vertices, mesh.vertexCount * 3 * sizeof(float), 0);   // positions
				UpdateMeshBuffer(mesh, 2, mesh.normals, mesh.vertexCount * 3 * sizeof(float), 0);    // normals

				list.meshes.push_back({ &mesh, MatrixIdentity(), kTypes[instance.type].color });
			}
		}
	}

	void SoftbodyBowl::DrawDebug()
	{
		if (!showSimulationMesh)
			return;

		for (const Instance& instance : instances)
		{
			const Quanta::SoftbodyRef ref = physicsWorld.GetReference(instance.body);

			const Quanta::Particle* particles = ref.GetInternalParticles();
			const Quanta::DistanceConstraint* edges = ref.GetInternalDistanceConstraints();
			const int edgeCount = ref.DistanceConstraintCount();

			for (int i = 0; i < edgeCount; i++)
				DrawLine3D(ToRaylibVector(particles[edges[i].a].pos), ToRaylibVector(particles[edges[i].b].pos), Fade(SKYBLUE, 0.6f));
		}
	}

	void SoftbodyBowl::DrawHelpGUI()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("A bowl of four static, inclined boxes, filled with softbodies: jellies, tori and balls. "
			"Each is simulated as a tetrahedral mesh and drawn with a surface mesh embedded in its tetrahedra.");
		ImGui::TextWrapped("Choose the type, the collision type and how many, then press Spawn: they're dropped in from above "
			"a few at a time until there are that many. The step time is shown under Benchmark.");

		ImGui::TextWrapped("Click a body to inspect it in the Inspector.");

		PhysicsDemo::DrawHelpGUI();
	}

	void SoftbodyBowl::DrawGUI()
	{
		PhysicsDemo::DrawGUI();

		ImGui::SeparatorText("Spawn Settings");

		const char* typeNames[kTypeCount + 1];
		for (int i = 0; i < kTypeCount; i++)
			typeNames[i] = kTypes[i].name;
		typeNames[kTypeCount] = "Random";

		ImGui::Combo("Type", &selectedType, typeNames, kTypeCount + 1);
		ImGui::Combo("Collision", &collisionType, kCollisionTypeNames, IM_ARRAYSIZE(kCollisionTypeNames));

		ImGui::Checkbox("Automatic Contact Radius", &autoContactRadius);

		if (!autoContactRadius)
		{
			ImGui::SliderFloat("Thickness", &contactRadius, 0.005f, 0.1f, "%.3f m");
			ImGui::SetItemTooltip("The particle radius, or the surface thickness for triangles.");
		}
		ImGui::TextDisabled("Applied to the next spawns.");

		ImGui::SeparatorText("Softbodies");

		ImGui::SliderInt("Softbodies", &targetCount, 1, kMaxSoftbodies);
		ImGui::SetItemTooltip("How many Spawn fills the bowl up to. They're dropped in a few at a time, from above the bowl.");

		ImGui::BeginDisabled((int)instances.size() >= targetCount);
		if (ImGui::Button("Spawn"))
		{
			spawnTarget = targetCount;
			spawnTimer = 0.0f;   // the first batch straight away
		}
		ImGui::EndDisabled();

		ImGui::SameLine();
		if (ImGui::Button("Remove all"))
			RemoveSoftbodies();

		if (spawnTarget > 0)
			ImGui::Text("Spawning: %d / %d%s", (int)instances.size(), spawnTarget, simulate ? "" : " (paused)");
		else
			ImGui::Text("%d in the bowl", (int)instances.size());

		ImGui::SeparatorText("Benchmark");
		int particles = 0;
		for (const Instance& instance : instances)
			particles += physicsWorld.GetReference(instance.body).ParticleCount();
		ImGui::Text("%d softbodies, %d particles, %d substeps", (int)instances.size(), particles, physicsWorld.options.solverSubsteps);
		ImGui::Text("Step: %.2f ms", stepMilliseconds);
		ImGui::SetItemTooltip("The physics step alone, smoothed over the last ~20 steps. Holds its last value while paused.");

		ImGui::SeparatorText("Visualization Options");
		ImGui::Checkbox("Show Render Mesh", &showRenderMesh);
		ImGui::Checkbox("Show Simulation Mesh", &showSimulationMesh);
	}
}
