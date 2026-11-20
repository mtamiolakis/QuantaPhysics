#include "InputDispatcher.h"

namespace QuantaRenderer
{
	void InputDispatcher::SetHandlers(std::vector<InputHandler*> newHandlers)
	{
		handlers = std::move(newHandlers);
	}

	void InputDispatcher::ReleaseCaptures(const InputHandler* handler)
	{
		for (auto& [button, owner] : buttonOwners)
			if (owner == handler) owner = nullptr;
		for (auto& [key, owner] : keyOwners)
			if (owner == handler) owner = nullptr;
	}

	// Down the chain until someone handles it. Returns who did (or null).
	InputHandler* InputDispatcher::Dispatch(const InputEvent& event)
	{
		for (InputHandler* handler : handlers)
		{
			if (handler != nullptr && handler->OnInputEvent(event))
				return handler;
		}
		return nullptr;
	}

	void InputDispatcher::Poll()
	{
		const Vector2 mouse = GetMousePosition();

		// Mouse buttons.
		for (int button = MOUSE_BUTTON_LEFT; button <= MOUSE_BUTTON_BACK; button++)
		{
			if (IsMouseButtonPressed(button))
			{
				InputEvent e{ InputEventType::MouseButtonPressed };
				e.button = button;
				e.position = mouse;
				buttonOwners[button] = Dispatch(e);      // the handler captures the button
			}
			else if (IsMouseButtonReleased(button))
			{
				InputEvent e{ InputEventType::MouseButtonReleased };
				e.button = button;
				e.position = mouse;

				// The release goes to whoever took the press, so nobody is left "held".
				auto it = buttonOwners.find(button);
				if (it != buttonOwners.end() && it->second != nullptr)
					it->second->OnInputEvent(e);
				else
					Dispatch(e);

				buttonOwners.erase(button);
			}
		}

		// Mouse movement: during a drag, only to the handler that captured the button.
		const Vector2 delta = GetMouseDelta();
		if (delta.x != 0.0f || delta.y != 0.0f)
		{
			InputEvent e{ InputEventType::MouseMoved };
			e.position = mouse;
			e.delta = delta;

			InputHandler* capturer = nullptr;
			for (const auto& [button, owner] : buttonOwners)
				if (owner != nullptr) { capturer = owner; break; }

			if (capturer != nullptr)
				capturer->OnInputEvent(e);
			else
				Dispatch(e);
		}

		// Wheel.
		const float wheel = GetMouseWheelMove();
		if (wheel != 0.0f)
		{
			InputEvent e{ InputEventType::MouseWheel };
			e.position = mouse;
			e.wheel = wheel;
			Dispatch(e);
		}

		// Keys: GetKeyPressed is a queue of this frame's presses; rlImGui doesn't use it.
		// (Don't read GetCharPressed here: that queue is ImGui's text input.)
		for (int key = GetKeyPressed(); key != 0; key = GetKeyPressed())
		{
			InputEvent e{ InputEventType::KeyPressed };
			e.key = key;
			keyOwners[key] = Dispatch(e);
		}

		for (auto it = keyOwners.begin(); it != keyOwners.end(); )
		{
			if (!IsKeyReleased(it->first))
			{
				++it;
				continue;
			}

			InputEvent e{ InputEventType::KeyReleased };
			e.key = it->first;

			if (it->second != nullptr)
				it->second->OnInputEvent(e);
			else
				Dispatch(e);

			it = keyOwners.erase(it);
		}
	}
}