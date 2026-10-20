#pragma once

namespace QuantaRenderer { struct RenderList; }

#include <raylib.h>
#include <Application/CameraController.h>

namespace QuantaRenderer::Demos
{
	struct DemoContext
	{
		CameraController& camera;

		// Add anything else a demo needs from the application.
	};

	class Demo
	{
	protected:
		DemoContext& context;

	public:
		explicit Demo(DemoContext& context);
		virtual ~Demo() = default;

		Demo(const Demo&) = delete;
		Demo& operator=(const Demo&) = delete;

		// Physics: zero or more times per frame, with a constant time step.
		virtual void FixedUpdate(float fixedDt) {}
		
		// Once per frame: input, camera.
		virtual void Update(float dt) {}

		// What to draw lit and shadowed: shapes, softbodies, particles.
		virtual void Submit(RenderList& list) const {}

		// Overlays drawn after the lit scene, inside BeginMode3D: bounds, contacts, pairs, labels.
		virtual void DrawDebug() const {}
		
		// Panels and controls.
		virtual void DrawGUI() {}
	};
}