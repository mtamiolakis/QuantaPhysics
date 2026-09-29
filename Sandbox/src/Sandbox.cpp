#include <raylib.h>
#define RAYGUI_IMPLEMENTATION
#include <raygui.h>
#include <Quanta.h>
#include <stdlib.h>
#include <vector>

#include <string>
#include <sstream>
#include <iostream>

#include "SceneBase.h"
#include "SimpleSoftbodyScene.h"

int main()
{
    // Scenes data
    std::vector<std::shared_ptr<Quanta::Rendering::SceneBase>> scenes{};
    
    // All scenes added here:
    scenes.push_back(std::shared_ptr<Quanta::Rendering::SimpleSoftbodyScene>(new Quanta::Rendering::SimpleSoftbodyScene()));

    if (scenes.size() < 1)
    {
        return EXIT_FAILURE;
    }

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

	InitWindow(800, 400, "Quanta Sandbox");

    Camera3D camera{};
    camera.position = {0.0f, 4.0f, 12.0f};
    camera.target = { 0.0f, 2.0f, 0.0f };
    camera.up = { 0.0f, 1.0f, 0.0f };
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;


    while (!WindowShouldClose())
    {
        float dt = GetFrameTime();

        UpdateCamera(&camera, CAMERA_FREE);

        BeginDrawing();
        ClearBackground(RAYWHITE);

        if (dropdownOpen)
        {
            GuiLock();
        }

        // Other buttons
        GuiSliderBar({ 10, 50, 180, 20 }, nullptr, "Stiffness", &stiffness, 0.0f, 1.0f);
        GuiButton({ 10, 80, 180, 30 }, "Reset");

        GuiUnlock();

        // Dropdown for scene selection, drawn last to appear above all ui
        if (GuiDropdownBox({ 10, 10, 180, 30 }, sceneNames.str().c_str(),
            &sceneIndex, dropdownOpen))
            dropdownOpen = !dropdownOpen;


        DrawText(sceneNames.str().c_str(), 10, 10, 20, DARKGRAY);

        EndDrawing();
    }

    CloseWindow();

    return 0;
}
