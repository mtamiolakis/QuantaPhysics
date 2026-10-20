#pragma once

#include "Panel.h"
#include <Application/ViewSettings.h>

namespace QuantaRenderer::UI
{
	class ViewPanel : public Panel
	{
	public:
		explicit ViewPanel(ViewSettings& settings)
			: Panel("View", true), settings(settings)
		{}

	protected:
		void DrawContent(ApplicationContext& context) override;

	private:
		ViewSettings& settings;
	};
}