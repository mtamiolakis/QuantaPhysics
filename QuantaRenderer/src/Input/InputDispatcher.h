#pragma once

#include "InputEvent.h"

#include <unordered_map>
#include <vector>

namespace QuantaRenderer
{
	class InputDispatcher
	{
	public:
		// Highest priority first: UI, camera, demo.
		void SetHandlers(std::vector<InputHandler*> handlers);

		// Forget a handler that is about to be destroyed (the demo, on a switch).
		void ReleaseCaptures(const InputHandler* handler);

		// Reads raylib's input for this frame and dispatches it.
		void Poll();

	private:
		InputHandler* Dispatch(const InputEvent& event);

		std::vector<InputHandler*> handlers;

		// Who handled each held button or key (null: nobody did).
		std::unordered_map<int, InputHandler*> buttonOwners;
		std::unordered_map<int, InputHandler*> keyOwners;
	};
}