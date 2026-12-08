#include "ViewPanel.h"

#include <imgui.h>

namespace QuantaRenderer::UI
{
	namespace
	{
		void EditColor(const char* label, Quanta::Color& color)
		{
			float v[4] = { color.r / 255.0f, color.g / 255.0f, color.b / 255.0f, color.a / 255.0f };
			if (ImGui::ColorEdit4(label, v, ImGuiColorEditFlags_NoInputs | ImGuiColorEditFlags_AlphaBar))
				color = Quanta::Color::FromFloats(v[0], v[1], v[2], v[3]);
		}

		const char* const kViewNames[] = { "Colliders", "Activity", "Velocity", "Mass", "Bounds", "Material", "Softbody material", "Layer", "Body", "Joints" };
	}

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

		ImGui::Checkbox("Debug view", &settings.debugView);
		if (!settings.debugView)
			return;

		ImGui::Checkbox("Hide scene", &settings.hideScene);
		ImGui::SetItemTooltip("Draw only the debug view, without the demo's meshes and shadows.");

		Quanta::DebugDrawSettings& s = settings.debugDraw;

		int view = (int)s.view;
		if (ImGui::Combo("View", &view, kViewNames, IM_ARRAYSIZE(kViewNames)))
			s.view = (Quanta::DebugView)view;

		if (s.view == Quanta::DebugView::Velocity)
			ImGui::SliderFloat("Max speed", &s.maxSpeed, 0.1f, 100.0f, "%.1f m/s", ImGuiSliderFlags_Logarithmic);
		if (s.view == Quanta::DebugView::Mass)
			ImGui::SliderFloat("Max mass", &s.maxMass, 0.1f, 1000.0f, "%.1f kg", ImGuiSliderFlags_Logarithmic);
		if (s.view == Quanta::DebugView::Joints)
			ImGui::SliderFloat("Joint size", &s.jointSize, 0.05f, 2.0f, "%.2f m", ImGuiSliderFlags_Logarithmic);

		if (ImGui::TreeNode("Colors"))
		{
			Quanta::DebugColors& c = s.colors;

			EditColor("Dynamic", c.dynamicBody);
			EditColor("Static", c.staticBody);
			EditColor("Kinematic", c.kinematicBody);
			EditColor("Trigger", c.trigger);
			EditColor("Softbody", c.softbody);
			EditColor("Bounds", c.bounds);
			EditColor("Awake", c.awake);
			EditColor("Sleep candidate", c.sleepCandidate);
			EditColor("Sleeping", c.sleeping);
			EditColor("Cold", c.cold);
			EditColor("Hot", c.hot);
			EditColor("Neutral", c.neutral);
			EditColor("Joint link", c.jointLink);
			EditColor("Joint axis", c.jointAxis);
			EditColor("Joint limit", c.jointLimit);
			EditColor("Joint current", c.jointCurrent);
			EditColor("Joint motor", c.jointMotor);

			if (ImGui::Button("Reset colors"))
				c = Quanta::DebugColors();

			ImGui::TreePop();
		}
	}
}
