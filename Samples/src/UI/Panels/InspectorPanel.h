#pragma once

#include "Panel.h"

namespace Quanta
{
	class PhysicsWorld;
	struct ColliderHandle;
}

namespace QuantaRenderer::UI
{
	// The selected collider (left click on a body) and the body it belongs to: what they are, and the
	// properties that can be edited while the simulation runs.
	class InspectorPanel : public Panel
	{
	public:
		InspectorPanel()
			: Panel("Inspector", true)
		{}

	protected:
		void DrawContent(ApplicationContext& context) override;

	private:
		void DrawCollider(Quanta::PhysicsWorld& world, const Quanta::ColliderHandle& handle);
		void DrawSurfaceMaterial(Quanta::PhysicsWorld& world, const Quanta::ColliderHandle& handle);
		void DrawRigidbody(Quanta::PhysicsWorld& world, int bodyHandle);
		void DrawSoftbody(Quanta::PhysicsWorld& world, int bodyHandle);
	};
}
