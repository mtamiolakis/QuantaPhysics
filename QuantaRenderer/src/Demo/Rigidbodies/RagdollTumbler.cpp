#include "RagdollTumbler.h"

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

		// ---- The drum: its axis along z, through its centre ----
		const qm::Vector3 kDrumCenter(0.0f, 10.0f, 0.0f);
		constexpr float kDrumRadius = 5.0f;          // inside
		constexpr float kDrumDepth = 6.0f;           // inside, along the axis
		constexpr float kWallThickness = 0.3f;
		constexpr int kWallSegments = 24;
		constexpr float kDrumMass = 1000.0f;         // kg: heavy next to the ragdolls, so they don't swing it about

		// Lifters: ribs on the inside wall that carry the ragdolls up.
		constexpr int kLifterCount = 3;
		const qm::Vector3 kLifterSize(0.4f, 0.6f, kDrumDepth);   // x across, y inward from the wall

		// ---- The ragdolls: spawned lying along x in two rows along the axis, in the upper half of the drum ----
		// The spots stay within 2.4 m of the axis, inside the lifters' tips (2.5 m) and clear of the end plates,
		// so the only thing that can be in a spot is another ragdoll.
		constexpr int kMaxRagdolls = 1500;
		constexpr int kMaxBatch = 26;                 // the spots: 13 levels x 2 rows
		constexpr int kInitialRagdolls = 150;
		constexpr float kSpawnInterval = 0.5f;        // s of simulation between tries, so each batch falls clear of the spots
		constexpr float kRagdollMass = 70.0f;
		constexpr float kRagdollCenterHeight = 0.9f;  // standing, its middle above its feet
		constexpr float kRowZ = 0.65f;                // the two rows either side of the drum's middle
		constexpr float kTopLevel = 4.0f;             // above the drum's centre; the levels go down from here
		constexpr float kLevelSpacing = 0.5f;
		const qm::Vector3 kSpotSize(1.9f, 0.4f, 0.7f); // a lying ragdoll's bounds: length, thickness, width

		const Color kWallColor = { 170, 175, 185, 255 };
		const Color kBackColor = { 110, 115, 125, 255 };
		const Color kLifterColor = { 230, 150, 60, 255 };
		const Color kRagdollColors[] =
		{
			{ 230, 190, 150, 255 }, { 120, 170, 220, 255 }, { 220, 120, 120, 255 }, { 140, 200, 120, 255 }, { 220, 200, 100, 255 },
			{ 180, 140, 220, 255 }, { 120, 210, 200, 255 }, { 240, 160, 200, 255 },
		};

		// A box whose local y points away from the drum's axis at 'angle' (radians from +x, about z), centred 'radius' out.
		qm::Pose RadialPose(float angle, float radius)
		{
			const float degrees = angle * 180.0f / kPi;
			return qm::Pose(qm::Vector3(radius * std::cos(angle), radius * std::sin(angle), 0.0f), qm::Quaternion::Euler(0.0f, 0.0f, degrees - 90.0f));
		}
	}

	RagdollTumbler::RagdollTumbler()
		: PhysicsDemo(Quanta::PhysicsWorldMemoryAllocationOptions::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		Application::context.cameraView.position = { 0.0f, 15.0f, 20.0f };
		Application::context.cameraView.target = { 0.0f, 8.0f, 0.0f };

		physicsWorld.options.solverSubsteps = 12;   // ragdolls in a pile need a few substeps to stay stable

		floor = Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), kFloorSize, kFloorSize);

		SpawnDrum();
		SpawnRagdolls(kInitialRagdolls);
		spawnTarget = kInitialRagdolls;

		simulate = true;
	}

	void RagdollTumbler::SpawnDrum()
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
			addBox(segmentSize, RadialPose(2.0f * kPi * i / kWallSegments, wallRadius), kWallColor, true);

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

	void RagdollTumbler::ApplyMotor()
	{
		const Quanta::HingeJointRef hinge = physicsWorld.GetJointReference<Quanta::HingeJointRef>(drumHinge);

		if (motorOn)
			hinge.SetMotorVelocity(drumSpeed, motorMaxTorque);
		else
			hinge.DisableMotor();
	}

	void RagdollTumbler::RemoveRagdolls()
	{
		// Removing a body also removes its joints and colliders.
		for (const Utilities::Ragdoll& ragdoll : ragdolls)
			for (const Quanta::RigidbodyHandle part : ragdoll.parts)
				physicsWorld.Remove(part);

		ragdolls.clear();
		spawnTarget = 0;
	}

	void RagdollTumbler::Step(const float dt)
	{
		// Feed ragdolls in while below the target: a batch into whichever spots are free, then wait for it to fall clear.
		if (spawnTarget > 0)
		{
			spawnTimer -= dt;
			if (spawnTimer <= 0.0f)
			{
				SpawnRagdolls(spawnTarget - (int)ragdolls.size());
				spawnTimer = kSpawnInterval;
			}

			if ((int)ragdolls.size() >= spawnTarget)
				spawnTarget = 0;
		}

		// Time the physics step alone (not the spawning), smoothed over about the last 20 steps.
		const auto start = std::chrono::steady_clock::now();
		PhysicsDemo::Step(dt);
		const float milliseconds = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - start).count();

		stepMilliseconds = stepMilliseconds > 0.0f ? stepMilliseconds + 0.05f * (milliseconds - stepMilliseconds) : milliseconds;
	}

	int RagdollTumbler::SpawnRagdolls(int count)
	{
		const Quanta::BoxDescription spot = Quanta::BoxDescription(kSpotSize);
		std::vector<Quanta::ColliderHandle> overlapping;
		int spawned = 0;

		// Top down, alternating between the two rows. The spots are fixed in the world (not turning with the drum):
		// they're inside the lifters' reach, so the drum's angle doesn't matter.
		for (int i = 0; i < kMaxBatch && spawned < count && (int)ragdolls.size() < kMaxRagdolls; i++)
		{
			const float y = kTopLevel - kLevelSpacing * (i / 2);
			const float z = (i % 2 == 0) ? -kRowZ : kRowZ;
			const qm::Vector3 center = kDrumCenter + qm::Vector3(0.0f, y, z);

			// Skip a spot something is in (only ragdolls can be).
			overlapping.clear();
			if (physicsWorld.OverlapBox(spot, qm::Pose(center, qm::Quaternion::Identity()), Quanta::LayerMask::All(), false, overlapping) > 0)
				continue;

			// Lying on its back along x (stood up along y, tipped back, turned side on), heads alternating left and right.
			const float yaw = ((i / 2) % 2 == 0) ? 90.0f : -90.0f;
			const qm::Quaternion rotation = qm::Quaternion::Euler(0.0f, yaw, 0.0f) * qm::Quaternion::Euler(-90.0f, 0.0f, 0.0f);
			const qm::Pose root(center - rotation.Rotate(qm::Vector3(0.0f, kRagdollCenterHeight, 0.0f)), rotation);

			ragdolls.push_back(Utilities::SpawnRagdoll(&physicsWorld, root, 1.0f, kRagdollMass, 0, 0));
			spawned++;
		}

		return spawned;
	}

	// ---- Drawing ----

	void RagdollTumbler::Submit(RenderList& list)
	{
		SubmitColliderShape(list, floor, GRAY);

		for (const DrumPart& part : drumParts)
			SubmitColliderShape(list, part.collider, part.color);

		for (size_t i = 0; i < ragdolls.size(); i++)
		{
			const Color color = kRagdollColors[i % IM_ARRAYSIZE(kRagdollColors)];
			for (const Quanta::RigidbodyHandle part : ragdolls[i].parts)
				SubmitRigidbodyColliderShapes(list, part, color);
		}
	}

	void RagdollTumbler::DrawHelpGUI()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("A washing-machine drum full of ragdolls. The drum is one dynamic body made of box colliders, "
			"hinged to the world about its axis and spun by the hinge's velocity motor. "
			"The orange lifters carry the ragdolls up until they tumble back down. The front of the drum is a collider too, but isn't drawn.");
		ImGui::TextWrapped("A benchmark: choose how many ragdolls, press Spawn, and they're fed in at the top of the drum a few at a time "
			"until there are that many. The step time is shown under Benchmark.");

		ImGui::TextWrapped("Click a body to inspect it in the Inspector.");

		PhysicsDemo::DrawHelpGUI();
	}

	void RagdollTumbler::DrawGUI()
	{
		PhysicsDemo::DrawGUI();

		ImGui::SeparatorText("Ragdolls");

		ImGui::SliderInt("Ragdolls", &targetCount, 1, kMaxRagdolls);
		ImGui::SetItemTooltip("How many Spawn fills the drum up to. They're fed in a few at a time, at the top of the drum.");

		ImGui::BeginDisabled((int)ragdolls.size() >= targetCount);
		if (ImGui::Button("Spawn"))
		{
			spawnTarget = targetCount;
			spawnTimer = 0.0f;   // the first batch straight away
		}
		ImGui::EndDisabled();

		ImGui::SameLine();
		if (ImGui::Button("Remove all"))
			RemoveRagdolls();

		if (spawnTarget > 0)
			ImGui::Text("Spawning: %d / %d%s", (int)ragdolls.size(), spawnTarget, simulate ? "" : " (paused)");
		else
			ImGui::Text("%d in the drum", (int)ragdolls.size());

		ImGui::SeparatorText("Benchmark");
		const int bodies = (int)ragdolls.size() * Utilities::Ragdoll::PartCount + 1;
		const int joints = (int)ragdolls.size() * Utilities::Ragdoll::JointCount + 1;
		ImGui::Text("%d bodies, %d joints, %d substeps", bodies, joints, physicsWorld.options.solverSubsteps);
		ImGui::Text("Step: %.2f ms", stepMilliseconds);
		ImGui::SetItemTooltip("The physics step alone, smoothed over the last ~20 steps. Holds its last value while paused.");

		ImGui::SeparatorText("Drum");

		bool motorChanged = ImGui::Checkbox("Motor", &motorOn);
		ImGui::SetItemTooltip("Off: the drum turns freely, and the ragdolls' weight rocks it to a stop.");

		ImGui::BeginDisabled(!motorOn);
		motorChanged |= ImGui::SliderFloat("Speed", &drumSpeed, -4.0f, 4.0f, "%.2f rad/s");
		motorChanged |= ImGui::SliderFloat("Max torque", &motorMaxTorque, 100.0f, 2000000.0f, "%.0f N m", ImGuiSliderFlags_Logarithmic);
		ImGui::SetItemTooltip("A weak motor stalls when the ragdolls' weight is lifted.");
		ImGui::EndDisabled();

		if (motorChanged)
			ApplyMotor();

		const Quanta::HingeJointRef hinge = physicsWorld.GetJointReference<Quanta::HingeJointRef>(drumHinge);
		ImGui::Text("Drum speed: %.2f rad/s (%.0f rpm)", hinge.GetAngularVelocity(), hinge.GetAngularVelocity() * 60.0f / (2.0f * kPi));
	}
}
