#include "ViewPanel.h"

#include <imgui.h>

namespace QuantaRenderer::UI
{
	void ViewPanel::DrawContent(ApplicationContext& context)
	{
		float background[3] =
		{
			settings.background.r / 255.0f,
			settings.background.g / 255.0f,
			settings.background.b / 255.0f
		};

		if (ImGui::ColorEdit3("Background", background))
		{
			settings.background.r = (unsigned char)(background[0] * 255.0f);
			settings.background.g = (unsigned char)(background[1] * 255.0f);
			settings.background.b = (unsigned char)(background[2] * 255.0f);
		}

		ImGui::SeparatorText("Lighting");

		ImGui::SliderFloat("Light yaw", &settings.lightYaw, -180.0f, 180.0f, "%.0f deg");
		ImGui::SliderFloat("Light elevation", &settings.lightElevation, 5.0f, 90.0f, "%.0f deg", ImGuiSliderFlags_AlwaysClamp);

		ImGui::Checkbox("Shadows", &settings.shadows);

		ImGui::BeginDisabled(!settings.shadows);
		ImGui::SliderFloat("Shadow area", &settings.shadowArea, 5.0f, 100.0f, "%.0f m", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SetItemTooltip("Width of the square around the origin that gets shadows. Smaller is sharper.");

		ImGui::SliderFloat("Softness", &settings.shadowSoftness, 0.0f, 0.3f, "%.3f", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SetItemTooltip("How fast shadows blur with distance from the object casting them (the sun's size). 0 = hard shadows.");
		ImGui::EndDisabled();

		ImGui::SeparatorText("Debug");

		ImGui::Checkbox("Broad phase bounds", &settings.showBroadPhaseBounds);

		ImGui::BeginDisabled(!settings.showBroadPhaseBounds);
		ImGui::Checkbox("Broad phase tree", &settings.showBroadPhaseTree);
		ImGui::EndDisabled();
	}
}
