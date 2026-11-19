#pragma once

#include <Application/ApplicationContext.h>
#include <Application/CameraController.h>
#include <Application/ViewSettings.h>
#include <Benchmark/BenchmarkRunner.h>
#include <Demo/Demo.h>
#include <Input/InputDispatcher.h>
#include <Rendering/Renderer.h>
#include <Rendering/RenderList.h>
#include <UI/ImGuiInputLayer.h>
#include <UI/Panels/Panel.h>

#include <memory>
#include <vector>

namespace QuantaRenderer
{
	class Application
	{
	public:
		static ApplicationContext context;
		int Run();

	private:
		void CreatePanels();
		void RegisterPanelSettings();
		void DrawDockSpace();
		void BuildDefaultLayout(unsigned int dockId);
		void DrawMainMenuBar();

		// Debug view: the bounds of every broad phase proxy in the current world. Call inside BeginMode3D.
		void DrawBroadPhaseBounds() const;

		// The selected collider's bounds, in yellow. Call inside BeginMode3D.
		void DrawSelection() const;

		// Destroys the current demo and creates the one at this index of the registry.
		void LoadDemo(int index);

		const float maxFrameTime = 0.25f;
		float accumulator = 0.0f;

		ViewSettings viewSettings;

		UI::ImGuiInputLayer uiInput;
		InputDispatcher input;

		Renderer renderer;
		RenderList renderList;

		std::vector<std::unique_ptr<UI::Panel>> panels;

		// Declared last: destroyed first, before anything it may point to.
		std::unique_ptr<Demos::Demo> demo;
		int currentDemoIndex = -1;
		int pendingDemoIndex = 0;		// Loaded at the start of the next frame; -1 for none

		bool showImGuiDemo = false;

		// Runs the "Benchmark" demos one after the other and writes their step times to a CSV file.
		BenchmarkRunner benchmark;
		char benchmarkLabel[64] = "";

		// One frame of a benchmark run: loads its next scene, or runs and times one step.
		void UpdateBenchmark();
	};
}
