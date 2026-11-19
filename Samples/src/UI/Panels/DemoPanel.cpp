#include "DemoPanel.h"

#include <Application/ApplicationContext.h>
#include <Demo/Demo.h>

#include <imgui.h>

namespace QuantaRenderer::UI
{
	void DemoPanel::DrawContent(ApplicationContext& context)
	{
		if (context.demo == nullptr)
		{
			ImGui::TextDisabled("No demo loaded.");
			return;
		}

		ImGui::TextUnformatted(context.demoName);
		ImGui::SameLine();
		if (ImGui::Button("Restart"))
			context.restartDemoRequested = true;

		ImGui::Separator();
		context.demo->DrawGUI();
	}
}
