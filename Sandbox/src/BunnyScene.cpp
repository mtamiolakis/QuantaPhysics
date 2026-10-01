#include "BunnyScene.h"
#include <stdio.h>

#include <raylib.h>
#include <raygui.h>

#include "GUIUtilities.h"

namespace Quanta::Sandbox
{
	BunnyScene::BunnyScene()
		: SceneBase()
	{}

	BunnyScene::~BunnyScene()
	{
		if (isLoaded)
		{
			Unload();
		}
	}
	std::string BunnyScene::GetSceneName()
	{
		return "Bunny";
	}

	void BunnyScene::Load()
	{
		printf("Loading Scene: %s\n", GetSceneName().c_str());

		SceneBase::Load();

		// Setup camera object
		this->camera = {};
		this->camera.position = { 0.0f, 4.0f, 12.0f };
		this->camera.target = { 0.0f, 2.0f, 0.0f };
		this->camera.up = { 0.0f, 1.0f, 0.0f };
		this->camera.fovy = 45.0f;
		this->camera.projection = CAMERA_PERSPECTIVE;

		// Load Model from file
		
		
		// Load physics
		physicsWorld = new PhysicsWorld();

	}

	void BunnyScene::Unload()
	{
		printf("Unloading Scene: %s\n", GetSceneName().c_str());

		delete physicsWorld;
	}

	void BunnyScene::Start()
	{
		printf("Start Scene: %s\n", GetSceneName().c_str());

	}

	void BunnyScene::Update(float dt)
	{
		UpdateCamera(&this->camera, CAMERA_FREE);

		physicsWorld->TimeStep(dt);
	}

	void BunnyScene::Render(float dt)
	{
		ClearBackground(RAYWHITE);

		BeginMode3D(camera);

		// Render particles
		SoftbodySet& activeSet = physicsWorld->softbodies.GetActiveSet();
		for (int i = 0; i < activeSet.Size(); i++)
		{
			Softbody& body = activeSet.bodies[i];

			for (int j = 0; j < body.pos.size(); j++)
			{
				Vector3* pos = reinterpret_cast<::Vector3*>(& body.pos[i]);
				DrawSphere(*pos, 0.1f, RED);
			}
		}

		DrawGrid(200, 1.0f);

		EndMode3D();

	}

	void BunnyScene::RenderGUI(float dt)
	{
		Quanta::Sandbox::GUIUtilities::VerticalLayout layout = Quanta::Sandbox::GUIUtilities::VerticalLayout(10, 50, { 5.0f, 5.0f, 5.0f, 5.0f }, 360, 5, 100);
		layout.rowHeight = 20.0f;

		GUIUtilities::GUIElements::GuiVector3(layout, "World Min Bounds", reinterpret_cast<::Vector3*>(&physicsWorld->options.worldBounds.min));
		GUIUtilities::GUIElements::GuiVector3(layout, "World Max Bounds", reinterpret_cast<::Vector3*>(&physicsWorld->options.worldBounds.max));

		GUIUtilities::GUIElements::GuiSliderBarInt(layout, "Substeps", &physicsWorld->options.solverSubsteps, 0, 32);
		GUIUtilities::GUIElements::GuiSliderBarFloat(layout, "Max Velocity", &physicsWorld->options.maxVelocity, 0.0f, 10.0f);
		

		GUIUtilities::GUIElements::GuiButton(layout, "Reset");

		// Outline box
		GuiGroupBox(layout.GetLayoutRect(), "Solver Properties");
	}
}