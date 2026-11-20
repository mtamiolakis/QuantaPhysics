#pragma once

#include "Panel.h"

namespace QuantaRenderer::UI
{
	// The current demo's name, a restart button, and the demo's own controls.
	// One window for every demo, so it keeps its place when switching.
	class DemoPanel : public Panel
	{
	public:
		DemoPanel()
			: Panel("Demo", true)
		{}

	protected:
		void DrawContent(ApplicationContext& context) override;
	};
}
