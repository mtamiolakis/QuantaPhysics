#include "Application.h"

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

		rlImGuiSetup(true);

		ImGuiIO& io = ImGui::GetIO();
		io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
		io.ConfigWindowsMoveFromTitleBarOnly = true;   // dragging inside a panel won't move it

		// Both before the first frame: imgui.ini is read at the first NewFrame,
		// and it needs the panels to exist to restore their open state.
		CreatePanels();
		RegisterPanelSettings();

		while (!WindowShouldClose())
		{
			const float dt = std::min(GetFrameTime(), maxFrameTime);

			accumulator += dt;
			while (accumulator >= fixedDt)
			{
				// demo->FixedUpdate(fixedDt);
				accumulator -= fixedDt;
			}

			BeginDrawing();
			ClearBackground(viewSettings.background);

			// 3D scene goes here.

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

		rlImGuiShutdown();
		CloseWindow();
		return 0;
	}

	void Application::CreatePanels()
	{
		panels.push_back(std::make_unique<UI::ViewPanel>(viewSettings));
		// later: PhysicsWorldPanel, DemoPanel, ProfilerPanel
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
			ImGui::TextDisabled("No demos yet");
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