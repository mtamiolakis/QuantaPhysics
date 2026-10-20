#pragma once

#include <Application/ApplicationContext.h>
#include <Application/ViewSettings.h>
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

		const float fixedDt = 0.02f;
		const float maxFrameTime = 0.25f;
		float accumulator = 0.0f;

		ViewSettings viewSettings;
		std::vector<std::unique_ptr<UI::Panel>> panels;

		bool showImGuiDemo = false;
	};
}