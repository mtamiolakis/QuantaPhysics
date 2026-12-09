#include "Fluids.h"

namespace QuantaRenderer::Demos
{
	namespace qm = Quanta::Math;

	namespace
	{
		constexpr float kFloorSize = 30.0f;

		// The softbody files are z-up: stood up so z points up the world's y.
		const qm::Quaternion kStandUp = qm::Quaternion::FromEulerDegrees(-90.0f, 0.0f, 0.0f);
	}

	Fluids::Fluids()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		Quanta::PhysicsWorldOptions options = physicsWorld.GetWorldOptions();
		options.solverSubsteps = 6;
		physicsWorld.SetWorldOptions(options);

		Application::context.cameraView.position = { 0.0f, 7.0f, 20.0f };
		Application::context.cameraView.target = { 0.0f, 1.5f, 0.0f };

		staticColliders.push_back(Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), kFloorSize, kFloorSize));

		SpawnTunnel();
		SpawnPool();

		// Every collider inside feels the flow's drag and lift, by its shape.
		windField = physicsWorld.GetForceFieldRef(physicsWorld.AddForceField(Quanta::ForceFieldDescription(tunnel, Quanta::FieldEffect::Fluid(wind, false))));
		waterField = physicsWorld.GetForceFieldRef(physicsWorld.AddForceField(Quanta::ForceFieldDescription(pool, Quanta::FieldEffect::Fluid(water, waterBuoyancy))));
	}

	Fluids::~Fluids()
	{
		for (Utilities::SkinnedSoftbody& softbody : softbodies)
			UnloadModel(softbody.model);

		UnloadModel(flag.model);
	}

	void Fluids::SpawnTunnel()
	{
		// Light bodies of the same mass, so the wind shows their different drag and lift.
		rigidbodies.push_back(Utilities::SpawnCube(&physicsWorld, qm::Pose(qm::Vector3(-9.0f, 0.1f, -1.2f), qm::Quaternion::Identity()), qm::Vector3(0.6f, 0.02f, 0.4f)));
		rigidbodies.push_back(Utilities::SpawnSphere(&physicsWorld, qm::Pose(qm::Vector3(-9.0f, 0.2f, -0.4f), qm::Quaternion::Identity()), 0.2f));
		rigidbodies.push_back(Utilities::SpawnCube(&physicsWorld, qm::Pose(qm::Vector3(-9.0f, 0.15f, 0.4f), qm::Quaternion::Identity()), qm::Vector3(0.3f, 0.3f, 0.3f)));
		rigidbodies.push_back(Utilities::SpawnConvexHull(&physicsWorld, "./resources/Rock.glb", qm::Pose(qm::Vector3(-9.0f, 0.3f, 1.2f), qm::Quaternion::Identity()), 0.25f));

		for (const Quanta::RigidbodyHandle body : rigidbodies)
			physicsWorld.GetRigidbodyRef(body).SetMass(0.1f);

		// A flag at the tunnel's end, its edge pinned beside the pole.
		const qm::Vector3 poleBase(-4.5f, 0.0f, 0.0f);
		const Quanta::ShapeHandle poleShape = physicsWorld.AddCapsuleShape(Quanta::CapsuleDescription(.08f, 3.6f));
		staticColliders.push_back(physicsWorld.AddCollider(Quanta::ColliderDescription(poleShape, qm::Pose(poleBase + qm::Vector3(0.0f, 1.8f, 0.0f), qm::Quaternion::Identity()), 0, 0, false)));

		const qm::Pose flagPose(poleBase + qm::Vector3(1.0f, 2.6f, 0.0f), kStandUp);
		Utilities::SkinnedClothOptions flagOptions;
		flagOptions.pinDirection = qm::Vector3(-1.0f, 0.0f, 0.0f);
		Utilities::SpawnSkinnedCloth(physicsWorld, "./resources/ClothLow.glb", "./resources/Cloth.glb", 0.3f, flagPose, RED, flag, flagOptions);
	}

	void Fluids::SpawnPool()
	{
		// A basin around the water region.
		const qm::Vector3 center = pool.GetPose().position;
		const qm::Vector3 extents = pool.GetExtents();
		const float thickness = 0.2f;

		const Quanta::ShapeHandle sideX = physicsWorld.AddBoxShape(Quanta::BoxDescription(qm::Vector3(thickness, extents.y + .1f, extents.z + 2.0f * thickness)));
		const Quanta::ShapeHandle sideZ = physicsWorld.AddBoxShape(Quanta::BoxDescription(qm::Vector3(extents.x, extents.y + .1f, thickness)));

		const float x = 0.5f * extents.x + 0.5f * thickness;
		const float z = 0.5f * extents.z + 0.5f * thickness;
		staticColliders.push_back(physicsWorld.AddCollider(Quanta::ColliderDescription(sideX, qm::Pose(center + qm::Vector3(x, 0.0f, 0.0f), qm::Quaternion::Identity()), 0, 0, false)));
		staticColliders.push_back(physicsWorld.AddCollider(Quanta::ColliderDescription(sideX, qm::Pose(center + qm::Vector3(-x, 0.0f, 0.0f), qm::Quaternion::Identity()), 0, 0, false)));
		staticColliders.push_back(physicsWorld.AddCollider(Quanta::ColliderDescription(sideZ, qm::Pose(center + qm::Vector3(0.0f, 0.0f, z), qm::Quaternion::Identity()), 0, 0, false)));
		staticColliders.push_back(physicsWorld.AddCollider(Quanta::ColliderDescription(sideZ, qm::Pose(center + qm::Vector3(0.0f, 0.0f, -z), qm::Quaternion::Identity()), 0, 0, false)));

		// Crates and softbodies dropped into the water.
		for (int i = 0; i < 3; i++)
		{
			auto rbHandle = Utilities::SpawnCube(&physicsWorld, qm::Pose(center + qm::Vector3(-1.0f + i, 3.0f + i, 1.0f + i * -1.0f), qm::Quaternion::Identity()), qm::Vector3(0.4f, 0.4f, 0.4f));

			Quanta::RigidbodyRef rbRef = physicsWorld.GetRigidbodyRef(rbHandle);
			rbRef.SetMass((i+1) * 25.0f);

			rigidbodies.push_back(rbHandle);

		}

		softbodies.resize(3);
		Utilities::SpawnSkinnedSoftbody(physicsWorld, "./resources/Ball.msh", "./resources/Ball.glb", 0.35f, 20.0f, qm::Pose(center + qm::Vector3(-0.8f, 3.0f, -0.8f), kStandUp), ORANGE, softbodies[0]);
		Utilities::SpawnSkinnedSoftbody(physicsWorld, "./resources/Torus.msh", "./resources/Torus.glb", 0.25f, 40.0f, qm::Pose(center + qm::Vector3(0.8f, 3.0f, 0.8f), kStandUp), Color{ 80, 190, 180, 255 }, softbodies[1]);
		Utilities::SpawnSkinnedSoftbody(physicsWorld, "./resources/Jelly_low.msh", "./resources/Jelly.glb", 0.2f, 150.0f, qm::Pose(center + qm::Vector3(0.0f, 3.0f, 0.0f), kStandUp), Color{ 230, 90, 140, 255 }, softbodies[2]);
	
		// Adjust damping so that rotation feels natural in the water
		for (int i = 0; i < 3; i++)
		{
			physicsWorld.GetSoftbodyRef(softbodies[i].body).SetDamping(0.5f);
		}
	}

	void Fluids::Submit(RenderList& list)
	{
		bool first = true;
		for (const auto col : staticColliders)
		{
			SubmitColliderShape(list, col, first ? GRAY : DARKGRAY);

			first = false;
		}

		for (const auto rb : rigidbodies)
			SubmitRigidbodyColliderShapes(list, rb, ORANGE);

		for (Utilities::SkinnedSoftbody& softbody : softbodies)
			Utilities::SubmitSkinned(softbody, physicsWorld, list);

		Utilities::SubmitSkinned(flag, physicsWorld, list, true);

		SubmitLabel(list, qm::Vector3(tunnel.GetPose().position.x, 5.0f, 0.0f), "Wind field", WHITE);
		SubmitLabel(list, qm::Vector3(pool.GetPose().position.x, 5.0f, 0.0f), "Water field", WHITE);
	}

	void Fluids::DrawDemoDebug()
	{
		for (const Quanta::FieldRegion* region : { &tunnel, &pool })
		{
			const qm::Vector3& c = region->GetPose().position;
			const qm::Vector3 size = region->GetExtents();
			DrawCubeWires({ c.x, c.y, c.z }, size.x, size.y, size.z, region == &tunnel ? SKYBLUE : BLUE);
		}

		// The water: drawn after the lit scene, so what's inside shows through it and it casts no shadow.
		const qm::Vector3& c = pool.GetPose().position;
		const qm::Vector3 size = pool.GetExtents();
		DrawCube({ c.x, c.y, c.z }, size.x, size.y, size.z, Color{ 40, 120, 220, 80 });
	}

	void Fluids::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("A wind tunnel and a pool, each a fluid field. Bodies of the same mass drift differently in the wind, the flag streams from its pole, "
			"and whatever falls into the pool is slowed by the water and carried along the bottom by its current.");
	}

	void Fluids::DrawDemoGUI()
	{
		ImGui::SeparatorText("Wind");
		if (ImGui::SliderFloat("Speed (m/s)", &wind.velocity.x, 0.0f, 20.0f))
			windField.SetEffect(Quanta::FieldEffect::Fluid(wind, false));

		ImGui::SeparatorText("Water");
		bool changed = ImGui::SliderFloat("Current (m/s)", &water.velocity.x, -3.0f, 3.0f);
		changed |= ImGui::Checkbox("Buoyancy", &waterBuoyancy);
		if (changed)
			waterField.SetEffect(Quanta::FieldEffect::Fluid(water, waterBuoyancy));
	}
}
