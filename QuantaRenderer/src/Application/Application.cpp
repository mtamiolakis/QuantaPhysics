#include "Application.h"

#include <Demo/DemoRegistry.h>
#include <UI/Panels/DemoPanel.h>
#include <UI/Panels/InspectorPanel.h>
#include <UI/Panels/PhysicsWorldPanel.h>
#include <UI/Panels/ProfilerPanel.h>   // empty unless QT_PROFILE is defined
#include <UI/Panels/ViewPanel.h>

#include <raylib.h>
#include <imgui.h>
#include <imgui_internal.h>   // DockBuilder and settings handlers
#include <rlImGui.h>

#include <algorithm>
#include <cstdio>
#include <cstring>

namespace QuantaRenderer
{
	ApplicationContext Application::context;

	int Application::Run()
	{
		SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT);
		InitWindow(1920, 1080, "Quanta Renderer");
		SetExitKey(KEY_NULL);
		MaximizeWindow();

		renderer.Load();

		rlImGuiSetup(true);

		ImGuiIO& io = ImGui::GetIO();
		io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
		io.ConfigWindowsMoveFromTitleBarOnly = true;   // dragging inside a panel won't move it

		// Both before the first frame: imgui.ini is read at the first NewFrame,
		// and it needs the panels to exist to restore their open state.
		CreatePanels();
		RegisterPanelSettings();

		input.SetHandlers({ &uiInput, &context.camera });

		while (!WindowShouldClose())
		{
			const float dt = std::min(GetFrameTime(), maxFrameTime);

			// Switch demos between frames, never while the old one is being used.
			if (context.restartDemoRequested)
			{
				pendingDemoIndex = currentDemoIndex;
				context.restartDemoRequested = false;
			}

			if (pendingDemoIndex != -1)
				LoadDemo(pendingDemoIndex);

			context.dt = dt;

			// Input: UI first, then the camera, then the demo.
			input.Poll();
			context.camera.Update(dt);

			if (demo)
				demo->Update();

			const float fixedDt = std::max(context.fixedDt, 0.001f);

			accumulator += dt;
			while (accumulator >= fixedDt)
			{
				if (demo)
					demo->FixedUpdate();
				accumulator -= fixedDt;
			}

			renderList.Clear();
			if (demo)
				demo->Submit(renderList);

			// The shadow map is its own render target: drawn before the frame starts.
			renderer.RenderShadows(renderList, viewSettings);

			BeginDrawing();
			ClearBackground(viewSettings.background);

			BeginMode3D(context.camera.Get());
			if (!demo)
				DrawGrid(40, 0.5f);

			renderer.Render(renderList, context.camera.Get(), viewSettings);

			if (demo)
				demo->DrawDebug();

			if (viewSettings.showBroadPhaseBounds)
				DrawBroadPhaseBounds();

			DrawSelection();
			EndMode3D();

			// Render lables, before rendering im gui
			renderer.RenderLabels(renderList, context.camera.Get());

			rlImGuiBegin();
			DrawDockSpace();
			DrawMainMenuBar();

			for (auto& panel : panels)
				panel->Draw(context);

			if (showImGuiDemo)
				ImGui::ShowDemoWindow(&showImGuiDemo);
			rlImGuiEnd();

			EndDrawing();
		}

		// Before the window closes: a demo may own GPU resources.
		input.ReleaseCaptures(demo.get());
		demo.reset();
		context.demo = nullptr;

		rlImGuiShutdown();
		renderer.Unload();
		CloseWindow();
		return 0;
	}

	void Application::DrawSelection() const
	{
		const Quanta::PhysicsWorld* world = context.physicsWorld;
		if (world == nullptr || !context.hasSelection)
			return;

		// The selected collider's broad phase bounds. Query passes each proxy's bounds to the test and then
		// its collider to the visit, so the test keeps the bounds and the visit checks whose they were.
		Quanta::Math::Bounds current;
		bool found = false;

		auto keep = [&](const Quanta::Math::Bounds& b) { current = b; return true; };
		auto match = [&](Quanta::ColliderHandle c) { found = (c == context.selectedCollider); return !found; };

		world->broadPhase.Query(keep, match);

		if (found)
			DrawBoundingBox({ { current.min.x, current.min.y, current.min.z }, { current.max.x, current.max.y, current.max.z } }, YELLOW);
	}

	void Application::DrawBroadPhaseBounds() const
	{
		const Quanta::PhysicsWorld* world = context.physicsWorld;
		if (world == nullptr)
			return;

		// Query hands each proxy's bounds to the test: draw them there, and return false so nothing is visited.
		auto draw = [](Color color)
		{
			return [color](const Quanta::Math::Bounds& b)
			{
				DrawBoundingBox({ { b.min.x, b.min.y, b.min.z }, { b.max.x, b.max.y, b.max.z } }, color);
				return false;
			};
		};
		auto none = [](Quanta::ColliderHandle) { return true; };

		world->broadPhase.QueryActive(draw(LIME), none);
		world->broadPhase.QueryStatic(draw(Fade(LIGHTGRAY, 0.6f)), none);
	}

	void Application::LoadDemo(int index)
	{
		int count = 0;
		const Demos::DemoInfo* demos = Demos::GetDemos(count);

		pendingDemoIndex = -1;
		if (index < 0 || index >= count)
			return;

		// Restarting the same demo keeps the camera where it is.
		const bool restart = (index == currentDemoIndex);

		// The old demo first -> only one world in memory at a time, and its captures must go with it.
		input.ReleaseCaptures(demo.get());
		context.demo = nullptr;
		demo.reset();

		// The default view, unless the demo's constructor sets its own.
		context.cameraView = {};

		demo = demos[index].create();
		currentDemoIndex = index;

		context.demo = demo.get();
		context.demoName = demos[index].name;

		if (!restart)
			context.camera.SetView(context.cameraView);

		input.SetHandlers({ &uiInput, &context.camera, demo.get() });

		// Don't carry leftover time (or the load time) into the new demo.
		accumulator = 0.0f;
	}

	void Application::CreatePanels()
	{
		panels.push_back(std::make_unique<UI::DemoPanel>());
		panels.push_back(std::make_unique<UI::InspectorPanel>());
		panels.push_back(std::make_unique<UI::PhysicsWorldPanel>());
		panels.push_back(std::make_unique<UI::ViewPanel>(viewSettings));

#if defined(QT_PROFILE)
		// Only with the engine's profiler (the Profile configuration).
		panels.push_back(std::make_unique<UI::ProfilerPanel>());
#endif
	}

	// Saves which panels are open in imgui.ini, next to ImGui's own layout data:
	//   [QuantaPanels][Open]
	//   View=1
	void Application::RegisterPanelSettings()
	{
		ImGuiSettingsHandler handler;
		handler.TypeName = "QuantaPanels";
		handler.TypeHash = ImHashStr("QuantaPanels");
		handler.UserData = this;

		handler.ReadOpenFn = [](ImGuiContext*, ImGuiSettingsHandler*, const char*) -> void*
			{
				return (void*)1;   // one section; any non-null value means "read its lines"
			};

		handler.ReadLineFn = [](ImGuiContext*, ImGuiSettingsHandler* h, void*, const char* line)
			{
				Application* app = static_cast<Application*>(h->UserData);

				char name[64];
				int open = 0;
				if (sscanf_s(line, "%63[^=]=%d", name, &open) != 2)
					return;

				for (auto& panel : app->panels)
				{
					if (strcmp(panel->GetName(), name) == 0)
						panel->SetOpen(open != 0);
				}
			};

		handler.WriteAllFn = [](ImGuiContext*, ImGuiSettingsHandler* h, ImGuiTextBuffer* out)
			{
				const Application* app = static_cast<const Application*>(h->UserData);

				out->append("[QuantaPanels][Open]\n");
				for (const auto& panel : app->panels)
					out->appendf("%s=%d\n", panel->GetName(), panel->IsOpen() ? 1 : 0);
				out->append("\n");
			};

		ImGui::AddSettingsHandler(&handler);
	}

	void Application::DrawDockSpace()
	{
		const ImGuiID dockId = ImHashStr("QuantaDockSpace");

		// No saved layout (first run, or imgui.ini deleted): build the default one.
		if (ImGui::DockBuilderGetNode(dockId) == nullptr)
			BuildDefaultLayout(dockId);

		// Passthrough: the centre stays empty and shows the 3D scene behind it.
		ImGui::DockSpaceOverViewport(dockId, ImGui::GetMainViewport(), ImGuiDockNodeFlags_PassthruCentralNode);
	}

	// Default layout: all panels as tabs in a column on the right.
	void Application::BuildDefaultLayout(unsigned int dockId)
	{
		const ImGuiViewport* viewport = ImGui::GetMainViewport();

		ImGui::DockBuilderRemoveNode(dockId);
		ImGui::DockBuilderAddNode(dockId, ImGuiDockNodeFlags_DockSpace | ImGuiDockNodeFlags_PassthruCentralNode);
		ImGui::DockBuilderSetNodePos(dockId, viewport->WorkPos);
		ImGui::DockBuilderSetNodeSize(dockId, viewport->WorkSize);

		ImGuiID center = dockId;
		const ImGuiID right = ImGui::DockBuilderSplitNode(center, ImGuiDir_Right, 0.22f, nullptr, &center);

		for (const auto& panel : panels)
			ImGui::DockBuilderDockWindow(panel->GetName(), right);

		ImGui::DockBuilderFinish(dockId);
	}

	void Application::DrawMainMenuBar()
	{
		if (!ImGui::BeginMainMenuBar())
			return;

		if (ImGui::BeginMenu("Demos"))
		{
			int count = 0;
			const Demos::DemoInfo* demos = Demos::GetDemos(count);

			// One submenu per category, in the order categories first appear in the registry.
			for (int i = 0; i < count; i++)
			{
				bool seen = false;
				for (int j = 0; j < i && !seen; j++)
					seen = strcmp(demos[j].category, demos[i].category) == 0;
				if (seen)
					continue;

				if (ImGui::BeginMenu(demos[i].category))
				{
					for (int k = i; k < count; k++)
					{
						if (strcmp(demos[k].category, demos[i].category) != 0)
							continue;

						// Applied at the start of the next frame, not while this demo is being drawn.
						if (ImGui::MenuItem(demos[k].name, nullptr, k == currentDemoIndex))
							pendingDemoIndex = k;
					}
					ImGui::EndMenu();
				}
			}

			ImGui::EndMenu();
		}

		if (ImGui::BeginMenu("Panels"))
		{
			for (auto& panel : panels)
				ImGui::MenuItem(panel->GetName(), nullptr, panel->OpenFlag());

			ImGui::Separator();
			ImGui::MenuItem("ImGui demo window", nullptr, &showImGuiDemo);
			ImGui::EndMenu();
		}

		const char* stats = TextFormat("%d FPS  %.2f ms", GetFPS(), 1000.0f * GetFrameTime());
		ImGui::SameLine(ImGui::GetWindowWidth() - ImGui::CalcTextSize(stats).x - 16.0f);
		ImGui::TextUnformatted(stats);

		ImGui::EndMainMenuBar();
	}
}