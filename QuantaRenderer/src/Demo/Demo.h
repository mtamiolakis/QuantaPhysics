#pragma once

#include <raylib.h>
#include <Application/CameraController.h>
#include <Input/InputEvent.h>

namespace QuantaRenderer { struct RenderList; struct ApplicationContext; }

namespace QuantaRenderer::Demos
{
	class Demo : public InputHandler
	{
	public:
		explicit Demo() = default;
		virtual ~Demo() = default;

		Demo(const Demo&) = delete;
		Demo& operator=(const Demo&) = delete;

		// Physics: zero or more times per frame, with a constant time step.
		virtual void FixedUpdate() {}
		
		// Once per frame.
		virtual void Update() {}

		// Build draw lists: shapes, softbodies, particles.
		virtual void Submit(RenderList& list) const {}

		// Overlays drawn after the lit scene, inside BeginMode3D: bounds, contacts, pairs, labels.
		virtual void DrawDebug() const {}
		
		// Panels and controls.
		virtual void DrawGUI() {}

		// Event handling. Return true if event was consumed.
		virtual bool OnInputEvent(const InputEvent& event) { return false; };
	};
}