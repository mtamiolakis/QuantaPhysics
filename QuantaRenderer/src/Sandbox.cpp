#include "SceneBase.h"
#include "BunnyScene.h"
#include "BenchmarkScene.h"
#include "JointsScene.h"
#include "RigidbodiesScene.h"
#include "CollisionsScene.h"
#include "PlaygroundScene.h"
#include "StackingScene.h"
#include "SoftContactsScene.h"

#include <raylib.h>
#define RAYGUI_IMPLEMENTATION
#include <raygui.h>

#include <stdlib.h>
#include <algorithm>
#include <vector>

#include <string>
#include <sstream>
#include <iostream>


int main()
{
    // Scenes data
    std::vector<std::shared_ptr<Quanta::Sandbox::SceneBase>> scenes{};
    
    // All scenes added here:
    scenes.push_back(std::shared_ptr<Quanta::Sandbox::SoftContactsScene>(new Quanta::Sandbox::SoftContactsScene()));
    scenes.push_back(std::shared_ptr<Quanta::Sandbox::StackingScene>(new Quanta::Sandbox::StackingScene()));
    scenes.push_back(std::shared_ptr<Quanta::Sandbox::PlaygroundScene>(new Quanta::Sandbox::PlaygroundScene()));
    scenes.push_back(std::shared_ptr<Quanta::Sandbox::BenchmarkScene>(new Quanta::Sandbox::BenchmarkScene()));
    scenes.push_back(std::shared_ptr<Quanta::Sandbox::BunnyScene>(new Quanta::Sandbox::BunnyScene()));
    scenes.push_back(std::shared_ptr<Quanta::Sandbox::JointsScene>(new Quanta::Sandbox::JointsScene()));
    scenes.push_back(std::shared_ptr<Quanta::Sandbox::RigidbodiesScene>(new Quanta::Sandbox::RigidbodiesScene()));
    scenes.push_back(std::shared_ptr<Quanta::Sandbox::CollisionsScene>(new Quanta::Sandbox::CollisionsScene()));

    if (scenes.size() < 1)
    {
        return EXIT_FAILURE;
    }

    int prevSceneIndex = -1;
    int  sceneIndex = 0;
    std::stringstream sceneNames{};
    sceneNames << scenes[0]->GetSceneName();
    for (int i = 1; i<scenes.size(); i++)
    {
        sceneNames << ";" << scenes[i]->GetSceneName();
    }

    // UI data
    bool dropdownOpen = false;
    float stiffness = 0;

    SetConfigFlags(FLAG_WINDOW_RESIZABLE);
	InitWindow(1920, 1080, "Quanta Sandbox");
    MaximizeWindow();

    // Fixed time step: physics runs at a constant rate, independent of the frame rate
    const float fixedDt = 0.02f;
    // Longest frame time fed to the simulation, so a slow frame can't trigger an ever-growing number of catch-up steps
    const float maxFrameTime = 0.25f;
    float accumulator = 0.0f;

    while (!WindowShouldClose())
    {
        float dt = std::min(GetFrameTime(), maxFrameTime);

        // Check for scene change
        if (prevSceneIndex != sceneIndex)
        {
            // Unload previous scene.
            if (prevSceneIndex != -1)
            {
                scenes[prevSceneIndex]->Unload();
            }

            // Load new scene
            scenes[sceneIndex]->Load();

            // Call start on new scene
            scenes[sceneIndex]->Start();

            prevSceneIndex = sceneIndex;

            // Don't carry leftover time (or the load time) into the new scene
            accumulator = 0.0f;
        }

        scenes[sceneIndex]->Update(dt);

        // Run as many fixed steps as needed to catch up with real time
        accumulator += dt;
        while (accumulator >= fixedDt)
        {
            scenes[sceneIndex]->FixedUpdate(fixedDt);
            accumulator -= fixedDt;
        }

        BeginDrawing();

        scenes[sceneIndex]->Render(dt);

        if (dropdownOpen)
        {
            GuiLock();
        }

        scenes[sceneIndex]->RenderGUI(dt);

        GuiUnlock();

        // Dropdown for scene selection, drawn last to appear above all ui
        if (GuiDropdownBox({ 10, 10, 200, 20 }, sceneNames.str().c_str(),
            &sceneIndex, dropdownOpen))
        {
            dropdownOpen = !dropdownOpen;
        }

        DrawFPS(GetScreenWidth() - 180, 10);

        EndDrawing();
    }

    CloseWindow();

    return 0;
}
