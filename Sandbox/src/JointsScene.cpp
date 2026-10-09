#include "JointsScene.h"
#include <stdio.h>

#include <raylib.h>
#include <raygui.h>

#include "GUIUtilities.h"

#include <Quanta.h>

namespace Quanta::Sandbox
{
	namespace
	{
		// Number of torus links in the chain.
		constexpr int kLinkCount = 2;

		// Length of the joint between two links, and between the first link and the world anchor.
		constexpr float kJointLength = 0.3f;

		// Height of the world anchor the chain hangs from.
		constexpr float kAnchorHeight = 9.0f;

		::Vector3 ToRaylib(const Math::Vector3& v)
		{
			return { v.x, v.y, v.z };
		}
	}

	JointsScene::JointsScene()
		: SceneBase()
	{}

	JointsScene::~JointsScene()
	{
		if (isLoaded)
		{
			Unload();
		}
	}

	std::string JointsScene::GetSceneName() const
	{
		return "Joints";
	}

	void JointsScene::Load()
	{
		printf("[%s] Loading Scene...\n", GetSceneName().c_str());

		SceneBase::Load();

		// Setup camera object
		this->camera = {};
		this->camera.position = { 0.0f, 6.0f, 14.0f };
		this->camera.up = { 0.0f, 1.0f, 0.0f };
		this->camera.target = { 0.0f, 5.0f, 0.0f };
		this->camera.fovy = 45.0f;
		this->camera.projection = CAMERA_PERSPECTIVE;

		// reset variables
		spawnedBodies = {};
		paused = true;

		// Load physics
		physicsWorld = new PhysicsWorld();
		physicsWorld->options.gravity = Math::Vector3(0.0f, -9.81f, 0.0f);
		physicsWorld->options.worldBounds.min = Math::Vector3(-20.0f, 0.0f, -20.0f);
		physicsWorld->options.worldBounds.max = Math::Vector3(20.0f, 20.0f, 20.0f);

		// Every link of the chain uses the same torus model.
		const Quanta::Utilities::MshImportOptions importOptions = {};
		const Quanta::Utilities::TetrahedralMesh mesh = SceneBase::ImportTetMesh("./resources/Torus.msh", importOptions);

		// Invalid mesh, nothing to add.
		if (mesh.VertexCount() <= 0)
			return;

		const Quanta::Utilities::SoftbodyConversionOptions convertOptions
		{
			std::vector<float>{1.0f},
			Quanta::Utilities::SoftbodyConversionOptions::MassDistribution::Uniform,
			Quanta::Utilities::SoftbodyConversionOptions::SubMeshConnection::Weld
		};

		const SoftbodyDescription desc = SceneBase::ConvertToSoftbody(mesh, convertOptions);

		// Invalid description, nothing to add.
		if (desc.particles.size() <= 0)
			return;

		// A torus hangs from its highest particle, and the next torus hangs from its lowest one.
		topParticleIndex = 0;
		bottomParticleIndex = 0;
		for (int i = 1; i < desc.particles.size(); i++)
		{
			if (desc.particles[i].position.y > desc.particles[topParticleIndex].position.y)
				topParticleIndex = i;
			if (desc.particles[i].position.y < desc.particles[bottomParticleIndex].position.y)
				bottomParticleIndex = i;
		}

		const Math::Bounds bounds = desc.ComputeBounds();

		// World-space height where the top of the next torus goes.
		float nextTopHeight = kAnchorHeight - kJointLength;

		SoftbodyHandle previousHandle = SoftbodyHandle(0);
		Math::Vector3 previousBottom;

		for (int i = 0; i < kLinkCount; i++)
		{
			// Every other link is turned by 90 degrees, like the links of a chain.
			const Math::Quaternion rotation = Math::Quaternion::Euler(0.0f, (i % 2 == 0) ? 0.0f : 90.0f, 0.0f);
			const Math::Pose spawnPose = Math::Pose(Math::Vector3(0.0f, nextTopHeight - bounds.max.y, 0.0f), rotation);

			const SoftbodyHandle handle = physicsWorld->Add(desc, spawnPose);
			spawnedBodies.push_back(physicsWorld->GetReference(handle));

			const Math::Vector3 top = spawnPose.TransformPoint(desc.particles[topParticleIndex].position);
			const Math::Vector3 bottom = spawnPose.TransformPoint(desc.particles[bottomParticleIndex].position);

			if (i == 0)
			{
				// The topmost torus hangs from a world anchor right above it.
				worldAnchor = top + Math::Vector3(0.0f, kJointLength, 0.0f);

				physicsWorld->Add(LinkJointDescription(handle, topParticleIndex, worldAnchor, kJointLength));
			}
			else
			{
				// Every other torus hangs from the torus above it.
				const float length = Math::Vector3::Distance(previousBottom, top);

				physicsWorld->Add(LinkJointDescription(previousHandle, bottomParticleIndex, handle, topParticleIndex, length));
			}

			previousHandle = handle;
			previousBottom = bottom;

			nextTopHeight = bottom.y - kJointLength;
		}

		printf("[%s] Created a chain of %d links\n", GetSceneName().c_str(), kLinkCount);
	}

	void JointsScene::Unload()
	{
		printf("[%s] Unloading Scene...\n", GetSceneName().c_str());

		SceneBase::Unload();

		// The references point into the world that is about to be deleted.
		spawnedBodies = {};

		if (physicsWorld != nullptr)
		{
			delete physicsWorld;
			physicsWorld = nullptr;
		}
	}

	void JointsScene::Start()
	{
		printf("[%s] Scene Start\n", GetSceneName().c_str());
	}

	void JointsScene::FixedUpdate(float fixedDt)
	{
		if (!paused)
		{
			physicsWorld->TimeStep(fixedDt);
		}
	}

	void JointsScene::Update(float dt)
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

	void JointsScene::Render(float dt)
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

		// Draw joints: world anchor -> first torus, then each torus -> the torus below it.
		if (!spawnedBodies.empty() && spawnedBodies[0].IsValid())
		{
			DrawSphere(ToRaylib(worldAnchor), 0.08f, BLUE);
			DrawLine3D(ToRaylib(worldAnchor), ToRaylib(spawnedBodies[0].GetInternalParticlePositions()[topParticleIndex]), BLUE);
		}

		for (int i = 1; i < spawnedBodies.size(); i++)
		{
			if (spawnedBodies[i - 1].IsValid() && spawnedBodies[i].IsValid())
			{
				DrawLine3D(
					ToRaylib(spawnedBodies[i - 1].GetInternalParticlePositions()[bottomParticleIndex]),
					ToRaylib(spawnedBodies[i].GetInternalParticlePositions()[topParticleIndex]),
					BLUE);
			}
		}

		DrawGrid(200, 1.0f);

		EndMode3D();
	}

	void JointsScene::RenderGUI(float dt)
	{
		Quanta::Sandbox::GUIUtilities::VerticalLayout layout = Quanta::Sandbox::GUIUtilities::VerticalLayout(10, 50, { 5.0f, 5.0f, 5.0f, 5.0f }, 360, 5, 100);
		layout.rowHeight = 20.0f;

		GUIUtilities::GUIElements::GuiSliderBarInt(layout, "Substeps", &physicsWorld->options.solverSubsteps, 0, 32);

		GUIUtilities::GUIElements::GuiVector3(layout, "Gravity", reinterpret_cast<::Vector3*>(&physicsWorld->options.gravity));

		layout.Space(10.0f);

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

		// Outline box
		GuiGroupBox(layout.GetLayoutRect(), "Solver Properties");
	}
}
