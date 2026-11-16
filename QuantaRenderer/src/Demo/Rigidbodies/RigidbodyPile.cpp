#include "RigidbodyPile.h"

#include <Demo/Common/DemoUtilities.h>

#if defined(QT_PROFILE)
#include <Quanta/Profiler/Profiler.h>
#endif

#include <imgui.h>
#include <raylib.h>

#include <chrono>
#include <random>

namespace QuantaRenderer::Demos
{
	namespace
	{
		namespace qm = Quanta::Math;

		constexpr float kFloorSize = 60.0f;

		// ---- The arena: four static walls around a square ----
		constexpr float kArenaSize = 24.0f;          // inside, wall to wall
		constexpr float kWallHeight = 8.0f;
		constexpr float kWallThickness = 0.5f;

		// ---- The pegs: a grid of static spheres the bodies fall through ----
		constexpr int kMaxPegGridSize = 32;
		constexpr float kPegRadius = 0.25f;
		constexpr float kPegHeight = 5.0f;

		// ---- The bodies: a lattice of layers above the pegs ----
		constexpr int kMaxBodies = 40000;
		constexpr int kLayerSide = 20;               // bodies per side of a layer
		constexpr float kBodySpacing = 1.1f;
		constexpr float kFirstLayerHeight = 9.0f;
		constexpr float kBoxSize = 0.6f;
		constexpr float kSphereRadius = 0.3f;
		constexpr float kCapsuleRadius = 0.2f;
		constexpr float kCapsuleHeight = 0.6f;
		constexpr float kBodyMass = 1.0f;
		constexpr unsigned kSeed = 12345;

		// ---- Benchmark ----
		constexpr int kRunSteps = 600;

		const Color kWallColor = { 170, 175, 185, 120 };
		const Color kPegColor = { 90, 95, 110, 255 };
		const Color kBodyColors[3] = { ORANGE, { 80, 190, 180, 255 }, { 230, 90, 140, 255 } };

		// The time of a profiler scope in the last step (ms), or a negative value without the profiler.
		double LastStepTime(const char* scope)
		{
#if defined(QT_PROFILE)
			Quanta::Profiler& profiler = Quanta::GetProfiler();
			std::lock_guard<std::mutex> lock(profiler.mutex);

			const auto it = profiler.stepTimers.find(scope);
			return it != profiler.stepTimers.end() ? it->second.currTime : 0.0;
#else
			(void)scope;
			return -1.0;
#endif
		}
	}

	RigidbodyPile::RigidbodyPile()
		: PhysicsDemo(Quanta::PhysicsWorldMemoryAllocationOptions::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		using namespace Quanta;

		Application::context.cameraView.position = { 0.0f, 26.0f, 38.0f };
		Application::context.cameraView.target = { 0.0f, 4.0f, 0.0f };

		floor = Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), kFloorSize, kFloorSize);

		bodyShapes[0] = physicsWorld.Add(BoxDescription(qm::Vector3(kBoxSize, kBoxSize, kBoxSize)));
		bodyShapes[1] = physicsWorld.Add(SphereDescription(kSphereRadius));
		bodyShapes[2] = physicsWorld.Add(CapsuleDescription(kCapsuleRadius, kCapsuleHeight));
		pegShape = physicsWorld.Add(SphereDescription(kPegRadius));

		SpawnArena();
		Respawn();

		simulate = true;
	}

	void RigidbodyPile::SpawnArena()
	{
		using namespace Quanta;

		const float half = 0.5f * kArenaSize;
		const float offset = half + 0.5f * kWallThickness;
		const float length = kArenaSize + 2.0f * kWallThickness;

		const ShapeHandle wallX = physicsWorld.Add(BoxDescription(qm::Vector3(kWallThickness, kWallHeight, length)));
		const ShapeHandle wallZ = physicsWorld.Add(BoxDescription(qm::Vector3(length, kWallHeight, kWallThickness)));

		for (int side = -1; side <= 1; side += 2)
		{
			walls.push_back(physicsWorld.Add(ColliderDescription(wallX, qm::Pose(qm::Vector3(side * offset, 0.5f * kWallHeight, 0.0f), qm::Quaternion::Identity()))));
			walls.push_back(physicsWorld.Add(ColliderDescription(wallZ, qm::Pose(qm::Vector3(0.0f, 0.5f * kWallHeight, side * offset), qm::Quaternion::Identity()))));
		}
	}

	void RigidbodyPile::Respawn()
	{
		RemoveBodiesAndPegs();

		SpawnPegs(pegGridSize);
		SpawnBodies(bodyCount);

		run = {};
		measuring = true;
		stepMilliseconds = 0.0f;
		broadPhaseMilliseconds = 0.0f;
	}

	void RigidbodyPile::SpawnPegs(int gridSize)
	{
		using namespace Quanta;

		if (gridSize <= 0)
			return;

		const float spacing = kArenaSize / gridSize;

		for (int i = 0; i < gridSize; i++)
		{
			for (int j = 0; j < gridSize; j++)
			{
				const qm::Vector3 position(
					-0.5f * kArenaSize + (i + 0.5f) * spacing,
					kPegHeight,
					-0.5f * kArenaSize + (j + 0.5f) * spacing);

				pegs.push_back(physicsWorld.Add(ColliderDescription(pegShape, qm::Pose(position, qm::Quaternion::Identity()))));
			}
		}
	}

	void RigidbodyPile::SpawnBodies(int count)
	{
		using namespace Quanta;

		// A new generator each time: every spawn of the same count is the same scene.
		std::mt19937 random(kSeed);
		std::uniform_real_distribution<float> jitter(-0.1f, 0.1f);
		std::uniform_real_distribution<float> degrees(0.0f, 360.0f);

		const int perLayer = kLayerSide * kLayerSide;
		const float layerOffset = 0.5f * (kLayerSide - 1) * kBodySpacing;

		for (int i = 0; i < count; i++)
		{
			const int layer = i / perLayer;
			const int cell = i % perLayer;

			const qm::Vector3 position(
				(cell % kLayerSide) * kBodySpacing - layerOffset + jitter(random),
				kFirstLayerHeight + layer * kBodySpacing,
				(cell / kLayerSide) * kBodySpacing - layerOffset + jitter(random));

			const qm::Quaternion rotation = qm::Quaternion::Euler(degrees(random), degrees(random), degrees(random));

			RigidbodyDescription desc = {};
			desc.SetMass(kBodyMass);

			const RigidbodyHandle body = physicsWorld.Add(desc, qm::Pose(position, rotation));
			physicsWorld.Add(ColliderDescription(body, bodyShapes[i % 3], qm::Pose::Identity()));

			bodies.push_back(body);
		}
	}

	void RigidbodyPile::RemoveBodiesAndPegs()
	{
		// Removing a body also removes its collider. The shapes are shared, and stay.
		for (const Quanta::RigidbodyHandle body : bodies)
			physicsWorld.Remove(body);

		for (const Quanta::ColliderHandle peg : pegs)
			physicsWorld.Remove(peg);

		bodies.clear();
		pegs.clear();
		measuring = false;
	}

	void RigidbodyPile::Step(const float dt)
	{
		const auto start = std::chrono::steady_clock::now();
		PhysicsDemo::Step(dt);
		const double milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();

		const double broadPhase = LastStepTime("Broad Phase");
		const double updateColliders = LastStepTime("Update Colliders");

		stepMilliseconds = stepMilliseconds > 0.0f ? stepMilliseconds + 0.05f * ((float)milliseconds - stepMilliseconds) : (float)milliseconds;
		broadPhaseMilliseconds = broadPhaseMilliseconds > 0.0f ? broadPhaseMilliseconds + 0.05f * ((float)broadPhase - broadPhaseMilliseconds) : (float)broadPhase;

		if (!measuring)
			return;

		run.steps++;
		run.stepMilliseconds += milliseconds;
		run.broadPhaseMilliseconds += broadPhase;
		run.updateCollidersMilliseconds += updateColliders;
		run.pairs += (double)physicsWorld.broadPhase.GetRigidPairs().size();

		if (run.steps == kRunSteps)
		{
			lastRun = run;
			lastRun.stepMilliseconds /= kRunSteps;
			lastRun.broadPhaseMilliseconds /= kRunSteps;
			lastRun.updateCollidersMilliseconds /= kRunSteps;
			lastRun.pairs /= kRunSteps;

			lastRunBodies = (int)bodies.size();
			lastRunPegs = (int)pegs.size();
			hasLastRun = true;
			measuring = false;
		}
	}

	// ---- Drawing ----

	void RigidbodyPile::Submit(RenderList& list)
	{
		SubmitColliderShape(list, floor, GRAY);

		for (const Quanta::ColliderHandle wall : walls)
			SubmitColliderShape(list, wall, kWallColor);

		for (const Quanta::ColliderHandle peg : pegs)
			SubmitColliderShape(list, peg, kPegColor);

		if (!drawBodies)
			return;

		for (size_t i = 0; i < bodies.size(); i++)
			SubmitRigidbodyColliderShapes(list, bodies[i], kBodyColors[i % 3]);
	}

	void RigidbodyPile::DrawHelpGUI()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("Boxes, spheres and capsules dropped through a grid of static pegs into a walled arena.");
		ImGui::TextWrapped("A broad phase benchmark: every body stays active, and the pegs add many static colliders. "
			"Spawn builds the same scene every time (fixed seed) and averages the timings over the next %d steps, "
			"so runs before and after a change can be compared.", kRunSteps);
		ImGui::TextWrapped("Per-phase times (broad phase, collider updates) need the Profile configuration.");

		PhysicsDemo::DrawHelpGUI();
	}

	void RigidbodyPile::DrawGUI()
	{
		PhysicsDemo::DrawGUI();

		ImGui::SeparatorText("Scene");

		ImGui::SliderInt("Bodies", &bodyCount, 100, kMaxBodies);
		ImGui::SetItemTooltip("Dropped in layers of %d, above the pegs.", kLayerSide * kLayerSide);

		ImGui::SliderInt("Peg grid", &pegGridSize, 0, kMaxPegGridSize);
		ImGui::SetItemTooltip("Pegs per side: %d static colliders.", pegGridSize * pegGridSize);

		if (ImGui::Button("Spawn"))
			Respawn();
		ImGui::SetItemTooltip("Removes the bodies and pegs, spawns them again and starts a benchmark run.");

		ImGui::SameLine();
		if (ImGui::Button("Remove all"))
			RemoveBodiesAndPegs();

		ImGui::Checkbox("Draw bodies", &drawBodies);

		ImGui::SeparatorText("Benchmark");

		const int statics = (int)pegs.size() + (int)walls.size() + 1;
		ImGui::Text("%d bodies, %d static colliders, %d substeps", (int)bodies.size(), statics, physicsWorld.options.solverSubsteps);
		ImGui::Text("Pairs: %d", (int)physicsWorld.broadPhase.GetRigidPairs().size());
		ImGui::Text("Step: %.2f ms", stepMilliseconds);
		ImGui::SetItemTooltip("The physics step alone, smoothed over the last ~20 steps.");

		if (broadPhaseMilliseconds >= 0.0f)
			ImGui::Text("Broad phase: %.3f ms", broadPhaseMilliseconds);
		else
			ImGui::TextDisabled("Broad phase: needs the Profile configuration");

		if (measuring)
			ImGui::Text("Measuring: %d / %d steps%s", run.steps, kRunSteps, simulate ? "" : " (paused)");

		if (hasLastRun)
		{
			ImGui::SeparatorText("Last run");
			ImGui::Text("%d bodies, %d pegs, average over %d steps", lastRunBodies, lastRunPegs, kRunSteps);
			ImGui::Text("Step: %.2f ms", lastRun.stepMilliseconds);

			if (lastRun.broadPhaseMilliseconds >= 0.0)
			{
				ImGui::Text("Broad phase: %.3f ms", lastRun.broadPhaseMilliseconds);
				ImGui::Text("Update colliders: %.3f ms", lastRun.updateCollidersMilliseconds);
			}

			ImGui::Text("Pairs: %.0f", lastRun.pairs);
		}
	}
}
