#include "Application.h"

#include <Demo/DemoRegistry.h>
#include <UI/Panels/DemoPanel.h>
#include <UI/Panels/InspectorPanel.h>
#include <UI/Panels/PhysicsWorldPanel.h>
#include <UI/Panels/ProfilerPanel.h>   // empty unless QT_PROFILE is defined
#include <UI/Panels/TimelinePanel.h>   // empty unless QT_PROFILE is defined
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
	namespace
	{
		void DrawBounds(const Quanta::Math::Bounds& b, Color color)
		{
			DrawBoundingBox({ { b.min.x, b.min.y, b.min.z }, { b.max.x, b.max.y, b.max.z } }, color);
		}
	}

	ApplicationContext Application::context;

	int Application::Run()
	{
		SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT);
		InitWindow(1920, 1080, "Quanta Samples");

		Image icon = LoadImage("./resources/icon.png");
		ImageFormat(&icon, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8);
		SetWindowIcon(icon);
		UnloadImage(icon);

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
				// Not during a benchmark run: it decides which scene is loaded, and when.
				if (!benchmark.IsRunning())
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

			if (benchmark.IsRunning())
			{
				// Exactly one timed step per frame, whatever the frame rate: every run does the same work.
				UpdateBenchmark();
			}
			else
			{
				const float fixedDt = std::max(context.fixedDt, 0.001f);

				accumulator += dt;
				if (accumulator >= fixedDt)
				{
					if (demo)
						demo->FixedUpdate();
					accumulator = std::min(accumulator - fixedDt, fixedDt);
				}
			}

			// The run just ended or was cancelled: back to the demo that was open before it.
			const int restore = benchmark.TakeDemoToRestore();
			if (restore >= 0)
				pendingDemoIndex = restore;

			const bool drawScene = !(viewSettings.debugView && viewSettings.hideScene);

			renderList.Clear();
			if (demo && drawScene)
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

			if (viewSettings.debugView && context.physicsWorld)
			{
				// Joints sit inside the bodies: draw them on top.
				debugRenderer.SetLinesOnTop(viewSettings.debugDraw.view == Quanta::DebugView::Joints);
				context.physicsWorld->DebugDraw(debugRenderer, viewSettings.debugDraw);
				debugRenderer.FlushLinesOnTop();
			}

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
		Quanta::PhysicsWorld* world = context.physicsWorld;
		if (world == nullptr || !context.hasSelection || !world->ColliderExists(context.selectedCollider))
			return;

		// The selected collider's broad phase bounds.
		DrawBounds(world->GetColliderRef(context.selectedCollider).GetBounds(), YELLOW);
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

	void Application::UpdateBenchmark()
	{
		const int load = benchmark.TakeDemoToLoad();
		if (load >= 0)
		{
			LoadDemo(load);
			if (demo)
				benchmark.OnDemoLoaded(*demo, context.physicsWorld);
			return;
		}

		if (demo)
			benchmark.Step(*demo, context.physicsWorld);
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
		panels.push_back(std::make_unique<UI::TimelinePanel>());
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
				if (sscanf(line, "%63[^=]=%d", name, &open) != 2)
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

		// Passthrough: the center stays empty and shows the 3D scene behind it.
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

		// No switching demos while a benchmark run owns them.
		if (ImGui::BeginMenu("Demos", !benchmark.IsRunning()))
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

		if (ImGui::BeginMenu("Benchmark"))
		{
			if (benchmark.IsRunning())
			{
				if (ImGui::MenuItem("Cancel run"))
					benchmark.Cancel();
			}
			else
			{
				ImGui::SetNextItemWidth(200.0f);
				ImGui::InputTextWithHint("##BenchmarkLabel", "Label, e.g. before refactor", benchmarkLabel, sizeof(benchmarkLabel));

				if (ImGui::MenuItem("Run all benchmark scenes"))
					benchmark.Start(benchmarkLabel, currentDemoIndex, context.fixedDt);

				ImGui::SetItemTooltip("Runs every demo of the Benchmark category, one step per frame: %.0f s of simulated time to settle,\n"
					"then %.0f s measured, and writes the step times to a CSV file in the Benchmarks folder.",
					BenchmarkRunner::kSettleSeconds, BenchmarkRunner::kSimulatedSeconds);
			}

			if (!benchmark.GetLastResult().empty())
			{
				ImGui::Separator();
				ImGui::TextDisabled("Last run:");
				ImGui::TextUnformatted(benchmark.GetLastResult().c_str());
			}

			ImGui::EndMenu();
		}

		// While a run is going, its progress in the menu bar.
		if (benchmark.IsRunning())
		{
			const std::string status = benchmark.GetStatus();
			ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.30f, 1.0f), "%s", status.c_str());
		}

		// The physics step next to the FPS. Only PhysicsWorld::TimeStep is timed, not the demo's own work or rendering.
		const char* stats = context.physicsWorld != nullptr
			? TextFormat("Step %.2f ms   %d FPS", context.stepMilliseconds, GetFPS())
			: TextFormat("%d FPS", GetFPS());
		ImGui::SameLine(ImGui::GetWindowWidth() - ImGui::CalcTextSize(stats).x - 16.0f);
		ImGui::TextUnformatted(stats);
		if (context.physicsWorld != nullptr)
			ImGui::SetItemTooltip("Step: PhysicsWorld::TimeStep alone, smoothed over the last ~20 steps. Holds its last value while paused.");

		ImGui::EndMainMenuBar();
	}
}