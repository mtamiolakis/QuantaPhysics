#include "SoftbodyTumbler.h"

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

		constexpr float kFloorSize = 30.0f;
		constexpr float kPi = 3.14159265358979323846f;

		// ---- The drum: the ragdoll tumbler's, its axis along z, through its centre ----
		const qm::Vector3 kDrumCenter(0.0f, 5.0f, 0.0f);
		constexpr float kDrumRadius = 3.0f;          // inside
		constexpr float kDrumDepth = 3.0f;           // inside, along the axis
		constexpr float kWallThickness = 0.2f;
		constexpr int kWallSegments = 24;
		constexpr float kDrumMass = 1000.0f;         // kg: heavy next to the softbodies, so they don't swing it about

		// Lifters: ribs on the inside wall that carry the softbodies up.
		constexpr int kLifterCount = 3;
		const qm::Vector3 kLifterSize(0.3f, 0.4f, kDrumDepth);   // x across, y inward from the wall

		const Color kDrumWallColor = { 170, 175, 185, 255 };
		const Color kBackColor = { 110, 115, 125, 255 };
		const Color kLifterColor = { 230, 150, 60, 255 };

		// ---- The softbody types: the softbody bowl's ----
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

		constexpr float kDistanceCompliance = 0.04f;
		constexpr float kVolumeCompliance = 0.00000001f;

		// ---- Spawning: a 2 x 2 grid of spots in the upper half of the drum ----
		// The spots' corners stay within 2.4 m of the axis, inside the lifters' tips (2.5 m) and clear of the end plates,
		// so the only thing that can be in a spot is another softbody.
		constexpr int kMaxSoftbodies = 50;
		constexpr int kInitialSoftbodies = 20;
		constexpr int kSpotCount = 4;
		constexpr float kSpotX = 0.75f;              // either side of the axis, across the drum
		constexpr float kSpotZ = 0.7f;               // either side of the drum's middle, along the axis
		constexpr float kSpotY = 1.2f;               // above the drum's centre
		constexpr float kSpawnInterval = 0.6f;       // s of simulation between tries, so each batch falls clear of the spots
		const qm::Vector3 kSpotSize(1.3f, 1.3f, 1.3f); // fits the largest type, turned any way

		const char* kCollisionTypeNames[] = { "Particles", "Surface particles", "Surface triangles" };

		// A box whose local y points away from the drum's axis at 'angle' (radians from +x, about z), centred 'radius' out.
		qm::Pose RadialPose(float angle, float radius)
		{
			const float degrees = angle * 180.0f / kPi;
			return qm::Pose(qm::Vector3(radius * std::cos(angle), radius * std::sin(angle), 0.0f), qm::Quaternion::Euler(0.0f, 0.0f, degrees - 90.0f));
		}

		::Vector3 ToRaylibVector(const qm::Vector3& v)
		{
			return { v.x, v.y, v.z };
		}
	}

	SoftbodyTumbler::SoftbodyTumbler()
		: PhysicsDemo(Quanta::PhysicsWorldMemoryAllocationOptions::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		Application::context.cameraView.position = { 0.0f, 5.0f, 13.0f };
		Application::context.cameraView.target = { 0.0f, 4.0f, 0.0f };

		// The ragdoll tumbler's settings.
		physicsWorld.options.solverSubsteps = 10;

		floor = Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), kFloorSize, kFloorSize);

		SpawnDrum();

		for (int i = 0; i < kTypeCount; i++)
			LoadType(i);

		// Fed in from the first step, a batch at a time.
		spawnTarget = kInitialSoftbodies;
		spawnTimer = 0.0f;

		simulate = true;
	}

	SoftbodyTumbler::~SoftbodyTumbler()
	{
		for (Instance& instance : instances)
			UnloadModel(instance.model);
	}

	void SoftbodyTumbler::SpawnDrum()
	{
		using namespace Quanta;

		// One dynamic body: its colliders below give it its centre of mass and inertia (both automatic).
		RigidbodyDescription desc = {};
		desc.SetMass(kDrumMass);
		drum = physicsWorld.Add(desc, qm::Pose(kDrumCenter, qm::Quaternion::Identity()));

		auto addBox = [&](const qm::Vector3& size, const qm::Pose& localPose, Color color, bool drawn)
			{
				const ColliderHandle collider = physicsWorld.Add(ColliderDescription(drum, physicsWorld.Add(BoxDescription(size)), localPose));
				if (drawn)
					drumParts.push_back({ collider, color });
			};

		// The wall: flat boxes around the axis, each a little wider than its share of the circle so there are no gaps.
		const float wallRadius = kDrumRadius + 0.5f * kWallThickness;
		const float segmentWidth = 1.02f * 2.0f * wallRadius * std::tan(kPi / kWallSegments);
		const qm::Vector3 segmentSize(segmentWidth, kWallThickness, kDrumDepth + 2.0f * kWallThickness);

		for (int i = 0; i < kWallSegments; i++)
			addBox(segmentSize, RadialPose(2.0f * kPi * i / kWallSegments, wallRadius), kDrumWallColor, true);

		// The ends: square plates across the whole drum. The front one isn't drawn, so the inside can be seen.
		const float capSize = 2.0f * (kDrumRadius + kWallThickness);
		const qm::Vector3 capBox(capSize, capSize, kWallThickness);
		const float capZ = 0.5f * (kDrumDepth + kWallThickness);
		addBox(capBox, qm::Pose(qm::Vector3(0.0f, 0.0f, -capZ), qm::Quaternion::Identity()), kBackColor, true);
		addBox(capBox, qm::Pose(qm::Vector3(0.0f, 0.0f, capZ), qm::Quaternion::Identity()), kBackColor, false);

		// The lifters: ribs standing in from the wall, evenly spaced.
		for (int i = 0; i < kLifterCount; i++)
		{
			const float angle = 0.5f * kPi + 2.0f * kPi * i / kLifterCount;
			addBox(kLifterSize, RadialPose(angle, kDrumRadius - 0.5f * kLifterSize.y), kLifterColor, true);
		}

		// The hinge: about the drum's axis (the frame's x axis turned onto z), to the world.
		const qm::Pose worldFrame(kDrumCenter, qm::Quaternion::Euler(0.0f, -90.0f, 0.0f));
		const qm::Pose drumFrame = physicsWorld.GetReference(drum).GetPose().WorldToLocal(worldFrame);

		HingeJointDescription hinge(drum, drumFrame, RigidbodyHandle(-1), worldFrame);
		drumHinge = physicsWorld.Add(hinge);

		ApplyMotor();
	}

	void SoftbodyTumbler::ApplyMotor()
	{
		const Quanta::HingeJointRef hinge = physicsWorld.GetJointReference<Quanta::HingeJointRef>(drumHinge);

		if (motorOn)
			hinge.SetMotorVelocity(drumSpeed, motorMaxTorque);
		else
			hinge.DisableMotor();
	}

	void SoftbodyTumbler::LoadType(int typeIndex)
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

	void SoftbodyTumbler::Step(const float dt)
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

	int SoftbodyTumbler::SpawnSoftbodies(int count)
	{
		const Quanta::BoxDescription spot = Quanta::BoxDescription(kSpotSize);
		std::vector<Quanta::ColliderHandle> overlapping;
		int spawned = 0;

		// The spots are fixed in the world (not turning with the drum): they're inside the lifters' reach, so the drum's angle doesn't matter.
		for (int i = 0; i < kSpotCount && spawned < count && (int)instances.size() < kMaxSoftbodies; i++)
		{
			const float x = (i % 2 == 0) ? -kSpotX : kSpotX;
			const float z = (i / 2 == 0) ? -kSpotZ : kSpotZ;
			const qm::Vector3 center = kDrumCenter + qm::Vector3(x, kSpotY, z);

			// Skip a spot something is still in (only softbodies can be).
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

	void SoftbodyTumbler::SpawnSoftbody(int typeIndex, const qm::Vector3& center)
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
			instance.shape = autoContactRadius
				? physicsWorld.Add(SoftbodyParticlesShapeDescription(instance.body))
				: physicsWorld.Add(SoftbodyParticlesShapeDescription(instance.body, contactRadius));
		}
		else if (collisionType == 1)
		{
			auto bodyRef = physicsWorld.GetReference(instance.body);
			std::vector<uint32_t> shapeTris;
			bodyRef.ComputeSurfaceTriangles(shapeTris);

			std::vector<uint32_t> shapePart;
			bodyRef.ComputeTriangleParticles(shapeTris, shapePart);

			instance.shape = autoContactRadius
				? physicsWorld.Add(SoftbodyParticlesShapeDescription(instance.body, shapePart))
				: physicsWorld.Add(SoftbodyParticlesShapeDescription(instance.body, shapePart, contactRadius));
		}
		else
		{
			instance.shape = autoContactRadius
				? physicsWorld.Add(SoftbodyTrianglesShapeDescription(instance.body))
				: physicsWorld.Add(SoftbodyTrianglesShapeDescription(instance.body, contactRadius));
		}

		physicsWorld.Add(ColliderDescription(instance.body, instance.shape));

		// Its own copy of the surface mesh, welded like the one the embedding was bound to.
		// The vertices are overwritten from the particles every frame, so they aren't scaled here.
		instance.model = LoadModel(info.surfaceMeshPath);
		for (int m = 0; m < instance.model.meshCount; m++)
			WeldMeshVertices(instance.model.meshes[m]);

		instances.push_back(instance);
	}

	void SoftbodyTumbler::RemoveSoftbodies()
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

	void SoftbodyTumbler::Submit(RenderList& list)
	{
		SubmitColliderShape(list, floor, GRAY);

		for (const DrumPart& part : drumParts)
			SubmitColliderShape(list, part.collider, part.color);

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

	void SoftbodyTumbler::DrawDebug()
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

	void SoftbodyTumbler::DrawHelpGUI()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("The ragdoll tumbler's washing-machine drum, filled with softbodies: jellies, tori and balls. "
			"The drum is one dynamic body made of box colliders, hinged to the world about its axis and spun by the hinge's velocity motor. "
			"The orange lifters carry the softbodies up until they tumble back down. The front of the drum is a collider too, but isn't drawn.");
		ImGui::TextWrapped("A benchmark: the softbodies keep moving, so a run measures many configurations rather than one settled pile. "
			"Choose the type, the collision type and how many, then press Spawn: they're fed in at the top of the drum a few at a time.");

		ImGui::TextWrapped("Click a body to inspect it in the Inspector.");

		PhysicsDemo::DrawHelpGUI();
	}

	void SoftbodyTumbler::DrawGUI()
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
		ImGui::SetItemTooltip("How many Spawn fills the drum up to. They're fed in a few at a time, at the top of the drum.");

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
			ImGui::Text("%d in the drum", (int)instances.size());

		ImGui::SeparatorText("Benchmark");
		int particles = 0;
		for (const Instance& instance : instances)
			particles += physicsWorld.GetReference(instance.body).ParticleCount();
		ImGui::Text("%d softbodies, %d particles, %d substeps", (int)instances.size(), particles, physicsWorld.options.solverSubsteps);
		ImGui::Text("Step: %.2f ms", stepMilliseconds);
		ImGui::SetItemTooltip("The physics step alone, smoothed over the last ~20 steps. Holds its last value while paused.");

		ImGui::SeparatorText("Drum");

		bool motorChanged = ImGui::Checkbox("Motor", &motorOn);
		ImGui::SetItemTooltip("Off: the drum turns freely, and the softbodies' weight rocks it to a stop.");

		ImGui::BeginDisabled(!motorOn);
		motorChanged |= ImGui::SliderFloat("Speed", &drumSpeed, -4.0f, 4.0f, "%.2f rad/s");
		motorChanged |= ImGui::SliderFloat("Max torque", &motorMaxTorque, 100.0f, 200000.0f, "%.0f N m", ImGuiSliderFlags_Logarithmic);
		ImGui::SetItemTooltip("A weak motor stalls when the softbodies' weight is lifted.");
		ImGui::EndDisabled();

		if (motorChanged)
			ApplyMotor();

		const Quanta::HingeJointRef hinge = physicsWorld.GetJointReference<Quanta::HingeJointRef>(drumHinge);
		ImGui::Text("Drum speed: %.2f rad/s (%.0f rpm)", hinge.GetAngularVelocity(), hinge.GetAngularVelocity() * 60.0f / (2.0f * kPi));

		ImGui::SeparatorText("Visualization Options");
		ImGui::Checkbox("Show Render Mesh", &showRenderMesh);
		ImGui::Checkbox("Show Simulation Mesh", &showSimulationMesh);
	}
}
