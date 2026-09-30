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

		test = 0;
	}

	void BunnyScene::Update(float dt)
	{
	}

	void BunnyScene::Render(float dt)
	{
		ClearBackground(RAYWHITE);
	}

	void BunnyScene::RenderGUI(float dt)
	{
		GuiGroupBox({ 10, 50, 360, 260 }, "Solver Properties");

		Utilities::GUIUtilities::GuiSliderBarInt(10, 70, "Solver Iterations", nullptr, &test, 0, 10);
		GuiButton({ 10, 90, 180, 30 }, "Reset");
	}
}