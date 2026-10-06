#include "BenchmarkScene.h"
#include <stdio.h>

#include <raylib.h>
#include <raygui.h>

#include "GUIUtilities.h"

#include <Quanta.h>

namespace Quanta::Sandbox
{
	BenchmarkScene::BenchmarkScene()
		: SceneBase()
	{}

	BenchmarkScene::~BenchmarkScene()
	{
		if (isLoaded)
		{
			Unload();
		}
	}
	std::string BenchmarkScene::GetSceneName()
	{
		return "Benchmark";
	}

	void BenchmarkScene::Load()
	{
		printf("[%s] Loading Scene...\n", GetSceneName().c_str());

		SceneBase::Load();

		// Setup camera object
		this->camera = {};
		this->camera.position = { 0.0f, 2.0f, 5.0f };
		this->camera.up = { 0.0f, 1.0f, 0.0f };
		this->camera.target = { 0.0f, 0.0f, 0.0f };
		this->camera.fovy = 45.0f;
		this->camera.projection = CAMERA_PERSPECTIVE;

		// reset variables
		spawnedBodies = {};
		timeStepTimeAccumulator = 0;
		currAvgTimeStep = 0;
		currTimestepSamples = 0;

		// Load physics
		paused = true;
		physicsWorld = new PhysicsWorld();
		physicsWorld->options.gravity = Math::Vector3(0.0f, -9.81f, 0.0f);
		physicsWorld->options.worldBounds.min = Math::Vector3(-20.0f, 0.0f, -20.0f);
		physicsWorld->options.worldBounds.max = Math::Vector3(20.0f, 20.0f, 20.0f);

		// Load and add all bodies
		
		Quanta::Utilities::MshImportOptions importOptions = {}; // Import options 
		Quanta::Utilities::SoftbodyConversionOptions convertOptions // Convert options
		{
			std::vector<float>{1.0f},
			Quanta::Utilities::SoftbodyConversionOptions::MassDistribution::Uniform,
			Quanta::Utilities::SoftbodyConversionOptions::SubMeshConnection::Weld
		};

		physicsWorld->options.solverSubsteps = 28;
		Math::Vector3 spawnPosition = Math::Vector3(-5.0f, 2.0f, 1.0f);
		for (int i = 0; i < 5; i++)
		{
			LoadAndAddModel("./resources/Torus.msh", importOptions, convertOptions, Math::Pose(spawnPosition, Math::Quaternion::Identity()));
			spawnPosition.x += 3.0f;
		}
	}

	bool BenchmarkScene::LoadAndAddModel(const std::string& modelPath, const Quanta::Utilities::MshImportOptions& importOptions, Quanta::Utilities::SoftbodyConversionOptions softbodyOptions, Math::Pose spawnPose)
	{
		// Load Model from file
		printf("[%s] Importing Model: %s\n", GetSceneName().c_str(), modelPath.c_str());
		Quanta::Utilities::TetrahedralMesh tetMesh = {};

		if (Quanta::Utilities::ImportTetrahedralMeshFromMshFile(modelPath, importOptions, tetMesh, nullptr))
		{
			printf("[%s] Model import successful {Vertices, Tetrahedra}{%d, %d}\n", GetSceneName().c_str(), tetMesh.VertexCount(), tetMesh.TetrahedraCount());

			// Convert tet mesh to softbody description
			printf("[%s] Converting Model to Softbody...\n", GetSceneName().c_str());
			SoftbodyDescription desc = {};
			

			if (Quanta::Utilities::ConvertTetrahedralMeshToSoftbody(tetMesh, desc, softbodyOptions))
			{
				printf("[%s] Conversion successful {Particles, DistanceConstraints, VolumeConstraints}{%d, %d, %d}\n", GetSceneName().c_str(), desc.particles.size(), desc.distanceConstraints.size(), desc.volumeConstraints.size());

				// Add body to physics world
				printf("[%s] Adding Softbody to physics world...\n", GetSceneName().c_str());
				physicsMat = desc.physicsMaterials[0];
				SoftbodyHandle handle = physicsWorld->softbodies.Add(desc, spawnPose);
				spawnedBodies.push_back(physicsWorld->softbodies.GetSoftbodyReference(handle));
			
				return true;
			}
		}

		return false;
	}

	void BenchmarkScene::Unload()
	{
		printf("[%s] Unloading Scene...\n", GetSceneName().c_str());

		if (physicsWorld != nullptr)
		{
			delete physicsWorld;
			physicsWorld = nullptr;
		}
	}

	void BenchmarkScene::Start()
	{
		printf("[%s] Scene Start\n", GetSceneName().c_str());

	}

	void BenchmarkScene::FixedUpdate(float fixedDt)
	{
		if (!paused)
		{
			const double start = GetTime();
			physicsWorld->TimeStep(fixedDt);
			timeStepTimeAccumulator += (GetTime() - start) * 1000.0;
			currTimestepSamples++;


			if (currTimestepSamples >= kTimestepSamples)
			{
				currAvgTimeStep = timeStepTimeAccumulator / currTimestepSamples;
				currTimestepSamples = 0;
				timeStepTimeAccumulator = 0;
			}
		}
	}

	void BenchmarkScene::Update(float dt)
	{
		if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT))
		{
			Vector2 mouseDelta = GetMouseDelta();
			alpha -= mouseDelta.x * sensitivity;
			beta += mouseDelta.y * sensitivity;

			// Restrict beta so the camera doesn't flip upside down
			if (beta > 1.5f) beta = 1.5f;
			if (beta < 0.1f) beta = 0.1f;
		}

		// Zoom camera with Mouse Wheel
		radius -= GetMouseWheelMove() * zoomSpeed;
		if (radius < 2.0f) radius = 2.0f; // Minimum zoom

		// Calculate new camera position using spherical coordinates
		camera.position.x = camera.target.x + radius * cosf(beta) * sinf(alpha);
		camera.position.y = camera.target.y + radius * sinf(beta);
		camera.position.z = camera.target.z + radius * cosf(beta) * cosf(alpha);
	}

	void BenchmarkScene::Render(float dt)
	{
		ClearBackground(RAYWHITE);

		BeginMode3D(camera);

		// Draw softbodies.
		for (int i = 0; i < spawnedBodies.size(); i++)
		{
			if (spawnedBodies[i].IsValid())
			{
				SceneBase::DrawSoftbodyWireframe(spawnedBodies[i]);
			}
		}

		DrawGrid(200, 1.0f);

		EndMode3D();

	}

	void BenchmarkScene::RenderGUI(float dt)
	{
		Quanta::Sandbox::GUIUtilities::VerticalLayout layout = Quanta::Sandbox::GUIUtilities::VerticalLayout(10, 50, { 5.0f, 5.0f, 5.0f, 5.0f }, 360, 5, 100);
		layout.rowHeight = 20.0f;

		GUIUtilities::GUIElements::GuiVector3(layout, "World Min Bounds", reinterpret_cast<::Vector3*>(&physicsWorld->options.worldBounds.min));
		GUIUtilities::GUIElements::GuiVector3(layout, "World Max Bounds", reinterpret_cast<::Vector3*>(&physicsWorld->options.worldBounds.max));

		GUIUtilities::GUIElements::GuiSliderBarInt(layout, "Substeps", &physicsWorld->options.solverSubsteps, 0, 32);
		GUIUtilities::GUIElements::GuiSliderBarFloat(layout, "Max Velocity", &physicsWorld->options.maxVelocity, 0.0f, 10.0f);
		GUIUtilities::GUIElements::GuiSliderBarFloat(layout, "Sleep Threshold", &physicsWorld->options.sleepVelocityThreshold, 0.0f, 2.0f);

		GUIUtilities::GUIElements::GuiVector3(layout, "Gravity", reinterpret_cast<::Vector3*>(&physicsWorld->options.gravity));

		layout.Space(10.0f);

		if (GUIUtilities::GUIElements::GuiSliderBarFloat(layout, "Dist Compliance", &physicsMat.distanceConstraintCompliance, 0.0f, .5f))
		{
			printf("[%s] Applying material changes...\n", GetSceneName().c_str());
			
			for (int i = 0; i < spawnedBodies.size(); i++)
			{
				spawnedBodies[i].SetMaterial(0, physicsMat);
			}
		}

		if (GUIUtilities::GUIElements::GuiSliderBarFloat(layout, "Vol Compliance", &physicsMat.volumeConstraintCompliance, 0.0f, .5f))
		{
			printf("[%s] Applying material changes...\n", GetSceneName().c_str());
			for (int i = 0; i < spawnedBodies.size(); i++)
			{
				spawnedBodies[i].SetMaterial(0, physicsMat);
			}
		}

		if (GUIUtilities::GUIElements::GuiButton(layout, paused ? "Simulate" : "Pause"))
		{
			this->paused = !this->paused;
		}

		layout.Space(10.0f);

		if (GUIUtilities::GUIElements::GuiButton(layout, "Reset"))
		{
			this->paused = true;
			this->Unload();
			this->Load();
		}

		DrawRectangle(GetScreenWidth() - 190, 5, 200, 50, BLACK);
		SceneBase::DrawSolverTimeStep(currAvgTimeStep, 16.67); // 20 ms optimal

		// Outline box
		GuiGroupBox(layout.GetLayoutRect(), "Solver Properties");
	}
}