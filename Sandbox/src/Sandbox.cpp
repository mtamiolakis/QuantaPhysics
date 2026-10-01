#include "SceneBase.h"
#include "BunnyScene.h"

#include <raylib.h>
#define RAYGUI_IMPLEMENTATION
#include <raygui.h>

#include <Quanta.h>
#include <stdlib.h>
#include <vector>

#include <string>
#include <sstream>
#include <iostream>


int main()
{
    // Scenes data
    std::vector<std::shared_ptr<Quanta::Sandbox::SceneBase>> scenes{};
    
    // All scenes added here:
    scenes.push_back(std::shared_ptr<Quanta::Sandbox::BunnyScene>(new Quanta::Sandbox::BunnyScene()));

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

    SetTargetFPS(60);
    
    while (!WindowShouldClose())
    {
        float dt = GetFrameTime();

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
        }

        scenes[sceneIndex]->Update(dt);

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

        DrawFPS(GetScreenWidth() - 100, 10);

        EndDrawing();
    }

    CloseWindow();

    return 0;
}
