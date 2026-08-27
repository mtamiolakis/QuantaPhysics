#include <raylib.h>

static void DrawOpenScene()
{
    // TODO: Draw the scene here, change scene if necessary.
    DrawSphere({ 0, .2f, 0 }, 0.05f, DARKBLUE);
}

int main()
{
    const int screenW = 1280, screenH = 720;
    InitWindow(screenW, screenH, "Demo");
    SetTargetFPS(60);

    Camera3D camera{};
    camera.position = { 0.0f, 4.0f, 12.0f };
    camera.target = { 0.0f, 2.0f, 0.0f };
    camera.up = { 0.0f, 1.0f, 0.0f };
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    while (!WindowShouldClose()) {
        float dt = GetFrameTime();

        // Maybe change to custom later on?
        UpdateCamera(&camera, CAMERA_FREE);

        BeginDrawing();
        ClearBackground(RAYWHITE);
        BeginMode3D(camera);
        DrawGrid(20, 1.0f);

        DrawOpenScene();

        EndMode3D();
        DrawFPS(10, 10);
        EndDrawing();
    }

    CloseWindow();
    return 0;
}