#include "PhysicsWorldPanel.h"

#include <Application/ApplicationContext.h>

#include <imgui.h>

namespace QuantaRenderer::UI
{
	namespace
	{
		// Range of the fixed time step: 1 ms (1000 Hz) to 100 ms (10 Hz).
		constexpr float kMinFixedDtMs = 1.0f;
		constexpr float kMaxFixedDtMs = 100.0f;
	}

	void PhysicsWorldPanel::DrawContent(ApplicationContext& context)
	{
		// The fixed time step belongs to the application, so it's editable even without a world.
		ImGui::SeparatorText("Time step");

		float fixedDtMs = 1000.0f * context.fixedDt;
		if (ImGui::SliderFloat("Fixed time step", &fixedDtMs, kMinFixedDtMs, kMaxFixedDtMs, "%.2f ms", ImGuiSliderFlags_AlwaysClamp))
			context.fixedDt = 0.001f * fixedDtMs;
		ImGui::SetItemTooltip("Simulated time per FixedUpdate. Smaller steps are more accurate and cost more per second.");

		ImGui::TextDisabled("%.1f steps per second", 1.0f / context.fixedDt);

		Quanta::PhysicsWorld* world = context.physicsWorld;
		if (world == nullptr)
		{
			ImGui::Spacing();
			ImGui::TextDisabled("The current demo has no physics world.");
			return;
		}

		Quanta::PhysicsWorldOptions& options = world->options;

		ImGui::SliderInt("Substeps", &options.solverSubsteps, 1, 64, "%d", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SetItemTooltip("Solver substeps per fixed step. More substeps make stiffer, more stable contacts and constraints.");

		ImGui::TextDisabled("Substep: %.3f ms", 1000.0f * context.fixedDt / options.solverSubsteps);

		ImGui::SeparatorText("Forces");

		ImGui::DragFloat3("Gravity", &options.gravity.x, 0.05f, -100.0f, 100.0f, "%.2f");

		ImGui::SeparatorText("Limits");

		ImGui::DragFloat("Max velocity", &options.maxVelocity, 0.1f, 0.0f, 1000.0f, "%.1f m/s", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SetItemTooltip("Speeds above this are clamped, for bodies and particles.");

		ImGui::DragFloat("Sleep threshold", &options.sleepVelocityThreshold, 0.01f, 0.0f, 10.0f, "%.2f m/s", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SetItemTooltip("Speed below which bodies may sleep. Not used yet: sleeping isn't implemented.");

		ImGui::SeparatorText("Collisions");

		ImGui::DragFloat("Contact offset", &options.contactOffset, 0.001f, 0.0f, 0.5f, "%.3f m", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SetItemTooltip("Contacts are created this far before shapes touch.");

		ImGui::SeparatorText("World bounds");

		ImGui::DragFloat3("Min", &options.worldBounds.min.x, 0.1f, -10000.0f, 10000.0f, "%.1f");
		ImGui::DragFloat3("Max", &options.worldBounds.max.x, 0.1f, -10000.0f, 10000.0f, "%.1f");

		ImGui::Spacing();
		if (ImGui::Button("Reset to engine defaults"))
			options = Quanta::PhysicsWorldOptions::Default();
		ImGui::SetItemTooltip("Resets the world options above. The fixed time step is kept.");
	}
}
