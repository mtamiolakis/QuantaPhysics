#pragma once
#pragma once

#include <raylib.h>

namespace QuantaRenderer
{
	enum class InputEventType
	{
		KeyPressed,
		KeyReleased,
		MouseButtonPressed,
		MouseButtonReleased,
		MouseMoved,
		MouseWheel
	};

	struct InputEvent
	{
		InputEventType type;
		int key = 0;                  // KEY_* for key events
		int button = 0;               // MOUSE_BUTTON_* for button events
		Vector2 position = {};        // cursor position, for mouse events
		Vector2 delta = {};           // cursor movement, for MouseMoved
		float wheel = 0.0f;           // for MouseWheel

		bool IsMouse() const { return type >= InputEventType::MouseButtonPressed; }
	};

	class InputHandler
	{
	public:
		virtual ~InputHandler() = default;

		// Return true to stop the event here. Handling a press also captures that key or
		// button: its moves and release then come to this handler only.
		virtual bool OnInputEvent(const InputEvent& event) { return false; }
	};
}