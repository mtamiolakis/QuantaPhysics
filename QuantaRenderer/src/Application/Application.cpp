#include "Application.h"

namespace QuantaRenderer
{
	int Application::Run()
	{
		SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT);
		InitWindow(1920, 1080, "Quanta Renderer");
		MaximizeWindow();

		while (!WindowShouldClose())
		{
			const float dt = std::min(GetFrameTime(), maxFrameTime);

			// Run as many fixed steps as needed to catch up with real time.
			accumulator += dt;
			while (accumulator >= fixedDt)
			{
				// demo->FixedUpdate(fixedDt);
				accumulator -= fixedDt;
			}

			BeginDrawing();
			ClearBackground({ 30, 32, 36, 255 });
			DrawFPS(10, 10);
			EndDrawing();
		}

		CloseWindow();
		return 0;
	}
}