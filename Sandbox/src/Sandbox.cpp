#include <raylib.h>
#include <Quanta.h>

int main()
{
	Quanta::XPBDSolver* solver = new Quanta::XPBDSolver();

	solver->Step(0.0f);

	InitWindow(800, 400, "Test");

    float x = 100;

    while (!WindowShouldClose())
    {
        x += 2.0f;

        if (x > 800)
            x = 0;

        BeginDrawing();

        ClearBackground(RAYWHITE);
        DrawCircle((int)x, 225, 30, RED);
        DrawText("Hello, raylib!", 10, 10, 20, DARKGRAY);

        EndDrawing();
    }

    CloseWindow();

    return 0;
}