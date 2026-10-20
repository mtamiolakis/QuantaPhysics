#pragma once

#include <Input/InputEvent.h>
#include <imgui.h>

namespace QuantaRenderer::UI
{
	// ImGui reads raylib's input by itself.
	// This only marks the event as handled if imgui already handles it.
	class ImGuiInputLayer : public InputHandler
	{
	public:
		bool OnInputEvent(const InputEvent& event) override
		{
			const ImGuiIO& io = ImGui::GetIO();
			return event.IsMouse() ? io.WantCaptureMouse : io.WantCaptureKeyboard;
		}
	};
}