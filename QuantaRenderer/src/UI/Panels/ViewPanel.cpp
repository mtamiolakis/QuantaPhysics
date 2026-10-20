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
	}
}