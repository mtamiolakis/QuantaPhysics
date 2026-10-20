#include "Panel.h"

#include <imgui.h>

#include <Application/ApplicationContext.h>

namespace QuantaRenderer::UI
{
	void Panel::Draw(QuantaRenderer::ApplicationContext& context)
	{
		if (!open)
			return;

		if (ImGui::Begin(name, &open))
			DrawContent(context);

		// Always paired with Begin, even when Begin returns false (collapsed, or a hidden tab).
		ImGui::End();
	}
}