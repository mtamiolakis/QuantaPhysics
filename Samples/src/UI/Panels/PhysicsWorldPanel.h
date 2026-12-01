#pragma once

#include "Panel.h"

namespace Quanta { struct CollisionMatrix; }

namespace QuantaRenderer::UI
{
	// The fixed time step and the current world's PhysicsWorldOptions.
	// Works with any demo that puts its world in the application context.
	class PhysicsWorldPanel : public Panel
	{
	public:
		PhysicsWorldPanel()
			: Panel("Physics World", true)
		{}

	protected:
		void DrawContent(ApplicationContext& context) override;

	private:
		// A triangle of checkboxes, one per pair of layers, like Unity's layer collision matrix.
		// Returns true if matrix was changed
		bool DrawCollisionMatrix(Quanta::CollisionMatrix& matrix, const ApplicationContext& context);

		bool showAllLayers = false;
	};
}
